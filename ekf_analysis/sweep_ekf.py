"""Replay one bag through the EKF with several configurations and rank them against the mocap.

  make ekf_sweep BAG=mocap_bags/test_... MARKER_MM=60
  (in the container: python3 ekf_analysis/sweep_ekf.py BAG --marker-size 0.06 [--configs "a=1 b=2" "c=3" ...])

Writes ekf_analysis/results/<bag>/sweep.md and sweep.png. Same frame logic as analyze_ekf.py (plate_up for an upright plate).
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_ekf import WS, best_lag, run_ekf, shortest_arc  # noqa: E402
from magis_mocap_udp.common import body_to_drone, load_extrinsics, marker_observations, mocap_series, pick_marker_size, read_bag  # noqa: E402
from magis_mocap_udp.compare import ekf_config  # noqa: E402
from magis_mocap_udp.se3 import interp_poses, log_so3  # noqa: E402

DEFAULT_CONFIGS = [
    "",                                                     # make aruco as it runs (ekf.yaml + adaptive_q, r_px_x 1.5)
    "adaptive_q=false",
    "z_q_scale=1.0",
    "adaptive_q=false z_q_scale=1.0",
    "r_px_x=1.0",
    "adaptive_q=false z_q_scale=1.0 r_px_x=1.0",
    "adaptive_q=false z_q_scale=1.0 sigma_acc=6.0",
    "adaptive_q=false z_q_scale=1.0 r_px_x=1.0 sigma_acc=6.0",
]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--extrinsics", default=os.path.join(WS, "calibration/output/cameras_mocap.yaml"))
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--marker-size", type=float, default=0.05)
    ap.add_argument("--marker-sizes", default="")
    ap.add_argument("--frame", default="auto", choices=["auto", "mocap", "plate_up"])
    ap.add_argument("--configs", nargs="*", default=DEFAULT_CONFIGS)
    a = ap.parse_args(argv)

    bag = os.path.abspath(a.bag.rstrip("/"))
    out = os.path.join(WS, "ekf_analysis", "results", os.path.basename(bag))
    os.makedirs(out, exist_ok=True)
    size = pick_marker_size(a.marker_size, a.marker_sizes, a.drone)
    ex = load_extrinsics(a.extrinsics)
    dt = ex["dt"]
    data, _ = read_bag(bag, ["/mocap/plate/pose", "/cam1/markers"])
    if not data.get("/cam1/markers"):
        from detect_offline import load_or_detect
        data["/cam1/markers"] = load_or_detect(bag)
    tm, pm, qm = mocap_series(data["/mocap/plate/pose"])
    mk = data["/cam1/markers"]
    t_c, _, _, _ = marker_observations(mk, a.drone, size)

    def truth(t):
        pB, RB, ok = interp_poses(tm, pm, qm, np.asarray(t) + dt, 0.05)
        Rd, pd = body_to_drone(RB, pB, ex["R_BM"], ex["t_BM"])
        return pd, Rd, ok

    _, RB, okB = interp_poses(tm, pm, qm, t_c + dt, 0.05)
    normals = (RB[okB] @ ex["R_BM"])[:, :, 2]
    tilt = np.degrees(np.arccos(np.clip(normals[:, 2], -1, 1)))
    frame = a.frame if a.frame != "auto" else ("plate_up" if np.median(tilt) > 45 else "mocap")
    n = normals.mean(0); n /= np.linalg.norm(n)
    A = shortest_arc(n) if frame == "plate_up" else np.eye(3)

    rows = []
    curves = []
    for c in a.configs:
        ov = c.split()
        cfg = ekf_config(size, ov)
        rec, _ = run_ekf(mk, a.drone, cfg, A @ ex["R_WC"], A @ ex["t_WC"])
        tr = rec["tr"]
        t, p, R = rec["t"][tr], rec["p"][tr] @ A, np.transpose(A)[None] @ rec["R"][tr]
        pt, Rt, ok = truth(t)
        e = (p - pt)[ok]
        ray = pt[ok] - ex["t_WC"]; ray /= np.linalg.norm(ray, axis=1)[:, None]
        ed = np.einsum("ni,ni->n", e, ray)
        el = np.linalg.norm(e - ed[:, None] * ray, axis=1)
        att = np.degrees(np.linalg.norm(log_so3(np.transpose(Rt[ok], (0, 2, 1)) @ R[ok]), axis=1))
        nis = rec["nis"][np.isfinite(rec["nis"])]
        lag = best_lag(t, p, truth)[0]
        rows.append(dict(cfg=c or "(make aruco default)", track=100 * tr[rec["det"]].mean(), rmse=1e3 * np.sqrt(np.mean(np.sum(e ** 2, 1))),
                         med=1e3 * np.median(np.linalg.norm(e, axis=1)), depth=1e3 * np.sqrt(np.mean(ed ** 2)), dbias=1e3 * ed.mean(),
                         lat=1e3 * np.sqrt(np.mean(el ** 2)), att=np.median(att), nis=np.median(nis), lag=1e3 * lag))
        curves.append((rows[-1]["cfg"], t[ok], np.linalg.norm(e, axis=1)))
        print("%-60s track %5.1f%%  3D RMSE %6.1f mm  depth %6.1f (bias %+6.1f)  lateral %5.1f  att %5.2f deg  NIS %5.1f  lag %+4.0f ms" % (
            rows[-1]["cfg"], rows[-1]["track"], rows[-1]["rmse"], rows[-1]["depth"], rows[-1]["dbias"], rows[-1]["lat"],
            rows[-1]["att"], rows[-1]["nis"], rows[-1]["lag"]))

    # raw PnP reference
    from magis_mocap_udp.compare import pnp_series
    _, _, sols, _ = marker_observations(mk, a.drone, size)
    tr_, pr_, Rr_ = pnp_series(t_c, sols, ex["R_WC"], ex["t_WC"])
    pt, Rt, ok = truth(tr_)
    e = (pr_ - pt)[ok]
    ray = pt[ok] - ex["t_WC"]; ray /= np.linalg.norm(ray, axis=1)[:, None]
    ed = np.einsum("ni,ni->n", e, ray)
    raw = dict(rmse=1e3 * np.sqrt(np.mean(np.sum(e ** 2, 1))), depth=1e3 * np.sqrt(np.mean(ed ** 2)), dbias=1e3 * ed.mean(),
               lat=1e3 * np.sqrt(np.mean(np.linalg.norm(e - ed[:, None] * ray, axis=1) ** 2)))

    best = min(rows, key=lambda r: r["rmse"])
    lines = ["# EKF configuration sweep: `%s`" % os.path.basename(bag), "",
             "Replayed on the recorded detections in the **%s** frame; marker %.0f mm. Lower is better except tracking." % (frame, 1e3 * size), "",
             "| configuration (overrides) | tracking % | **3D RMSE** mm | 3D median | depth RMSE | depth bias | lateral RMSE | attitude median deg | NIS median | lag ms |",
             "|---|---|---|---|---|---|---|---|---|---|",
             "| *raw PnP (reference)* | | %.1f | | %.1f | %+.1f | %.1f | | | |" % (raw["rmse"], raw["depth"], raw["dbias"], raw["lat"])]
    for r in rows:
        b = "**" if r is best else ""
        lines.append("| %s%s%s | %.1f | %s%.1f%s | %.1f | %.1f | %+.1f | %.1f | %.2f | %.1f | %+.0f |" % (
            b, r["cfg"], b, r["track"], b, r["rmse"], b, r["med"], r["depth"], r["dbias"], r["lat"], r["att"], r["nis"], r["lag"]))
    lines += ["", "Best: `%s` (3D RMSE %.1f mm; make aruco default %.1f mm, raw PnP %.1f mm)." % (
        best["cfg"], best["rmse"], rows[0]["rmse"], raw["rmse"]), "",
        "Use it live: `make aruco ... ARGS=\"...\"` is not wired for these; set them in `src/magis_aruco/config/ekf.yaml` "
        "(adaptive_q / r_px_x are set by the launch file for mode:=real: `aruco_detect.launch.py`), or try them offline first:",
        "`make ekf_analysis BAG=... EKF=\"%s\"`." % best["cfg"]]
    with open(os.path.join(out, "sweep.md"), "w") as f:
        f.write("\n".join(lines) + "\n")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(15, 5), constrained_layout=True)
    names = [r["cfg"] for r in rows]
    y = np.arange(len(rows))
    ax[0].barh(y - 0.2, [r["depth"] for r in rows], 0.4, label="depth RMSE")
    ax[0].barh(y + 0.2, [r["lat"] for r in rows], 0.4, label="lateral RMSE")
    ax[0].axvline(raw["depth"], color="C0", ls="--", lw=1, label="raw PnP depth"); ax[0].axvline(raw["lat"], color="C1", ls="--", lw=1, label="raw PnP lateral")
    ax[0].set_yticks(y); ax[0].set_yticklabels(names, fontsize=7); ax[0].invert_yaxis(); ax[0].set_xlabel("mm"); ax[0].legend(fontsize=7)
    ax[0].set_title("depth vs lateral error per configuration")
    for name, t, e3 in curves:
        s = np.sort(1e3 * e3); ax[1].plot(s, np.linspace(0, 1, len(s)), label=name)
    ax[1].set(title="CDF of 3D error", xlabel="mm", xlim=(0, 400)); ax[1].legend(fontsize=6); ax[1].grid(alpha=0.3)
    fig.savefig(os.path.join(out, "sweep.png"), dpi=110)
    print("\n".join(lines))


if __name__ == "__main__":
    main()
