"""How good is the ArUco EKF? Full analysis of one mocap_record bag against the mocap ground truth.

  make ekf_analysis BAG=mocap_bags/test_... MARKER_MM=60 [EKF="r_px_x=2.0 adaptive_q=false"] [FRAME=auto|mocap|plate_up]
  (in the container: python3 ekf_analysis/analyze_ekf.py BAG --marker-size 0.06 ...)

Sources compared with the truth (mocap plate body -> drone base_link with T_BM, at camera stamp + dt, all in the mocap frame):
  raw      single-frame PnP from /cam1/markers with the mocap extrinsics (what the EKF is fed)
  ekf      the EKF core (magis_aruco.ekf_core, make-aruco real-camera config) replayed on the same detections
  live_in / live_ekf   /drone1/odom_in and /drone1/odom_filtered as recorded live (if present)

FRAME: the EKF is a DRONE filter: it assumes a roughly level marker seen from above. When the plate was held upright
(median tilt > 45 deg) the replay runs in a virtual "plate_up" frame - the mocap frame rotated so the plate's mean normal is
+z - and the estimates are rotated back before comparison. Pure change of coordinates: same pixels, same geometry.

Writes ekf_analysis/results/<bag name>/: report.md, figXX_*.png, samples_*.csv.
"""
import argparse
import datetime
import os
import sys

import numpy as np

from magis_mocap_udp.common import (body_to_drone, camera_pose_from_cameras_file, load_extrinsics, marker_observations,
                                    mocap_series, pick_marker_size, read_bag, stamp)
from magis_mocap_udp.compare import ekf_config, pnp_series
from magis_mocap_udp.se3 import interp_poses, log_so3, rpy_from_R, wrap

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams.update({"figure.dpi": 100, "savefig.dpi": 120, "axes.grid": True, "grid.alpha": 0.3, "font.size": 9,
                     "axes.titlesize": 10, "figure.constrained_layout.use": True})
COL = dict(truth="#222222", raw="#d9822b", ekf="#1f6fb4", live_in="#9b59b6", live_ekf="#2a9d6f")
CHI2_999_8 = 26.12
WS = os.environ.get("MAGIS_WS", os.getcwd())


# ------------------------------------------------------------------------------------------------- data
def odom_series(msgs):
    from magis_mocap_udp.se3 import quat_to_R
    t = np.array([stamp(m.header) for _, m in msgs])
    p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for _, m in msgs])
    q = np.array([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
                   m.pose.pose.orientation.w] for _, m in msgs])
    ok = np.isfinite(p).all(1) & np.isfinite(q).all(1)
    return t[ok], p[ok], quat_to_R(q[ok])


def run_ekf(msgs, drone, cfg, R_WC, t_WC):
    """EKF core over every camera frame. Returns per-frame records (tracking, NIS, accepted, sigma, p, v, R)."""
    from magis_aruco.ekf_core import Ekf
    from magis_aruco.geometry import CameraModel
    f = None
    rec = dict(t=[], det=[], tr=[], nis=[], acc=[], p=[], v=[], R=[], sig=[], reinit=[])
    for _, m in sorted(msgs, key=lambda x: stamp(x[1].header)):
        if f is None:
            K = np.array([[m.k[0], 0, m.k[2]], [0, m.k[1], m.k[3]], [0, 0, 1.0]])
            f = Ekf(cfg, [CameraModel(K, R_WC, t_WC, "cam1")])
        t = stamp(m.header)
        if f.initialised() and t < f.t - 1e-6:
            continue
        uv = next((np.array(mk.corners, float).reshape(4, 2) for mk in m.markers if mk.id == drone), None)
        n_upd0 = f.n_upd
        f.step(t, 0, uv)
        tr = bool(f.initialised() and f.tracking())
        rec["t"].append(t); rec["det"].append(uv is not None); rec["tr"].append(tr)
        rec["nis"].append(f.last_nis if (uv is not None and f.last_nis is not None) else np.nan)
        rec["acc"].append(f.n_upd > n_upd0)
        rec["reinit"].append(f.n_reinit)
        if tr:
            o = f.output(f.t)
            rec["p"].append(o["p"]); rec["v"].append(o["v"]); rec["R"].append(o["R"])
            rec["sig"].append(np.sqrt(np.clip(np.diag(o["cov_p"]), 0, None)))
        else:
            rec["p"].append(np.full(3, np.nan)); rec["v"].append(np.full(3, np.nan)); rec["R"].append(np.full((3, 3), np.nan))
            rec["sig"].append(np.full(3, np.nan))
    return {k: np.array(v) for k, v in rec.items()}, f


def shortest_arc(n):
    """Rotation A with A n = +z."""
    z = np.array([0, 0, 1.0])
    v = np.cross(n, z)
    s, c = np.linalg.norm(v), float(n @ z)
    if s < 1e-9:
        return np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
    Vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + Vx + Vx @ Vx * ((1 - c) / s ** 2)


# ------------------------------------------------------------------------------------------------- metrics
def describe(e):
    e = np.asarray(e, float)
    e = e[np.isfinite(e)]
    if not len(e):
        return dict(n=0)
    return dict(n=len(e), mean=e.mean(), std=e.std(), rmse=np.sqrt(np.mean(e ** 2)), med=np.median(np.abs(e)),
                p95=np.percentile(np.abs(e), 95), max=np.abs(e).max())


def errors(src, truth_fn, A=None):
    """Position error (world), 3D norm, camera-frame decomposition, body-frame attitude error vector [deg]."""
    t, p, R = src
    p_true, R_true, ok = truth_fn(t)
    e = p - p_true
    att = np.degrees(log_so3(np.transpose(R_true, (0, 2, 1)) @ R))     # body frame: x, y = tilt, z = in-plane/yaw
    return dict(t=t, p=p, R=R, p_true=p_true, R_true=R_true, ok=ok & np.isfinite(e).all(1), e=e, e3=np.linalg.norm(e, axis=1),
                att=att, att_tot=np.linalg.norm(att, axis=1))


def best_lag(t, p, truth_fn, lo=-0.1, hi=0.3, step=0.0025):
    lags = np.arange(lo, hi + 1e-9, step)
    c = []
    for L in lags:
        pt, _, ok = truth_fn(t - L)
        ok &= np.isfinite(p).all(1)
        c.append(np.sqrt(np.mean(np.sum((p[ok] - pt[ok]) ** 2, 1))) if ok.sum() > 20 else np.inf)
    c = np.array(c)
    return lags[int(np.argmin(c))], lags, c


def binned(x, y, bins):
    idx = np.digitize(x, bins) - 1
    med, p90, n = [], [], []
    for b in range(len(bins) - 1):
        yy = y[(idx == b) & np.isfinite(y)]
        n.append(len(yy))
        med.append(np.median(yy) if len(yy) >= 10 else np.nan)
        p90.append(np.percentile(yy, 90) if len(yy) >= 10 else np.nan)
    return 0.5 * (bins[1:] + bins[:-1]), np.array(med), np.array(p90), np.array(n)


# ------------------------------------------------------------------------------------------------- main
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--extrinsics", default=os.path.join(WS, "calibration/output/cameras_mocap.yaml"))
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--marker-size", type=float, default=0.05)
    ap.add_argument("--marker-sizes", default="")
    ap.add_argument("--frame", default="auto", choices=["auto", "mocap", "plate_up"])
    ap.add_argument("--ekf", nargs="*", default=[], metavar="KEY=VALUE")
    ap.add_argument("--out", default="")
    a = ap.parse_args(argv)

    bag = os.path.abspath(a.bag.rstrip("/"))
    name = os.path.basename(bag)
    out = a.out or os.path.join(WS, "ekf_analysis", "results", name + ("_" + "_".join(a.ekf) if a.ekf else ""))
    os.makedirs(out, exist_ok=True)
    size = pick_marker_size(a.marker_size, a.marker_sizes, a.drone)
    ex = load_extrinsics(a.extrinsics)
    dt = ex["dt"]
    D = a.drone
    topics = ["/mocap/plate/pose", "/mocap/plate/velocity", "/cam1/markers", "/drone%d/odom_in" % D,
              "/drone%d/odom_filtered" % D, "/drone%d/aruco_ekf/diag" % D]
    print("reading %s ..." % bag)
    data, types = read_bag(bag, topics)
    if not data.get("/mocap/plate/pose"):
        sys.exit("no /mocap/plate/pose in the bag (topics: %s)" % ", ".join(sorted(types)))
    if not data.get("/cam1/markers"):
        if "/cam1/image_raw/compressed" not in types:
            sys.exit("no /cam1/markers (and no images) in the bag: was make aruco running?")
        print("no /cam1/markers in the bag: detecting the markers on the recorded images (cached in markers_offline.npz)")
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from detect_offline import load_or_detect
        data["/cam1/markers"] = load_or_detect(bag)
    tm, pm, qm = mocap_series(data["/mocap/plate/pose"])
    T0 = tm[0]

    def truth(t):
        pB, RB, ok = interp_poses(tm, pm, qm, np.asarray(t) + dt, 0.05)
        Rd, pd = body_to_drone(RB, pB, ex["R_BM"], ex["t_BM"])
        return pd, Rd, ok

    # mocap speed (for rest / motion segmentation and binning)
    vm = np.gradient(pm, tm, axis=0)
    k = 9
    vm = np.array([np.convolve(vm[:, i], np.ones(k) / k, mode="same") for i in range(3)]).T
    speed_at = lambda t: np.interp(np.asarray(t) + dt, tm, np.linalg.norm(vm, axis=1))

    # ---- sources
    mk = data["/cam1/markers"]
    t_c, uv, sols, K = marker_observations(mk, D, size)
    n_frames = len(mk)
    raw = pnp_series(t_c, sols, ex["R_WC"], ex["t_WC"])

    # plate tilt -> frame for the EKF
    pB, RB, okB = interp_poses(tm, pm, qm, t_c + dt, 0.05)
    normals = (RB[okB] @ ex["R_BM"])[:, :, 2]
    tilt = np.degrees(np.arccos(np.clip(normals[:, 2], -1, 1)))
    frame = a.frame if a.frame != "auto" else ("plate_up" if np.median(tilt) > 45 else "mocap")
    nmean = normals.mean(0); nmean /= np.linalg.norm(nmean)
    A = shortest_arc(nmean) if frame == "plate_up" else np.eye(3)
    cfg = ekf_config(size, a.ekf)
    print("EKF replay in the %s frame (plate tilt median %.0f deg) ..." % (frame, np.median(tilt)))
    rec, fobj = run_ekf(mk, D, cfg, A @ ex["R_WC"], A @ ex["t_WC"])
    trk = rec["tr"]
    ekf = (rec["t"][trk], rec["p"][trk] @ A, np.transpose(A)[None] @ rec["R"][trk])      # back to the mocap frame
    ekf_v = rec["v"][trk] @ A
    ekf_sig_virtual = rec["sig"][trk]
    # also: the EKF in the plain mocap frame (to show what the live node would do with this geometry)
    rec_m = None
    if frame == "plate_up":
        rec_m, _ = run_ekf(mk, D, cfg, ex["R_WC"], ex["t_WC"])

    sources = {"raw": raw, "ekf": ekf}
    live = {}
    if data.get("/drone%d/odom_in" % D):
        live["live_in"] = odom_series(data["/drone%d/odom_in" % D])
    if data.get("/drone%d/odom_filtered" % D):
        live["live_ekf"] = odom_series(data["/drone%d/odom_filtered" % D])
    # live data were published in the runtime cameras file's frame
    rt = os.path.join(bag, "cameras_runtime.yaml")
    if os.path.isfile(rt) and live:
        R_FC, c_F = camera_pose_from_cameras_file(rt, 1)
        R_WF = ex["R_WC"] @ R_FC.T
        t_WF = ex["t_WC"] - R_WF @ c_F
        live = {k: (t, p @ R_WF.T + t_WF, R_WF[None] @ R) for k, (t, p, R) in live.items()}
    sources.update(live)
    E = {k: errors(v, truth) for k, v in sources.items() if len(v[0])}

    # ---- camera-frame quantities for raw and ekf samples
    def cam_terms(p, R):
        ray = p - ex["t_WC"]
        dist = np.linalg.norm(ray, axis=1)
        ray_u = ray / dist[:, None]
        view = np.degrees(np.arccos(np.clip(-np.einsum("ni,ni->n", ray_u, R[:, :, 2]), -1, 1)))
        return dist, ray_u, view

    for k, e in E.items():
        dist, ray_u, view = cam_terms(e["p_true"], e["R_true"])
        e["dist"], e["view"] = dist, view
        e["e_depth"] = np.einsum("ni,ni->n", e["e"], ray_u)
        e["e_lat"] = np.linalg.norm(e["e"] - e["e_depth"][:, None] * ray_u, axis=1)
        e["speed"] = speed_at(e["t"])
        e["lag"], e["lag_grid"], e["lag_cost"] = best_lag(e["t"], e["p"], truth)

    # marker tilt relative to the EKF's "level" (its frame's z axis): the EKF models the marker as level
    for e in E.values():
        e["tilt"] = np.degrees(np.arccos(np.clip((A @ e["R_true"])[:, 2, 2], -1, 1)))
        e["dbias_rel"] = e["e_depth"] / e["dist"]

    # rest / motion
    for e in E.values():
        e["rest"] = e["ok"] & (e["speed"] < 0.03)
        e["move"] = e["ok"] & (e["speed"] > 0.10)

    # ---- tables
    def pos_table(keys):
        rows = ["| source | n | rate Hz | x RMSE | y RMSE | z RMSE | **3D RMSE** | 3D median | 3D p95 | 3D max | bias x / y / z | depth RMSE | lateral RMSE |",
                "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for k in keys:
            e = E[k]; o = e["ok"]
            dur = e["t"][-1] - e["t"][0]
            r = lambda x: 1e3 * np.sqrt(np.mean(x ** 2))
            rows.append("| %s | %d | %.1f | %.1f | %.1f | %.1f | **%.1f** | %.1f | %.1f | %.1f | %+.1f / %+.1f / %+.1f | %.1f | %.1f |" % (
                k, o.sum(), o.sum() / max(dur, 1e-9), r(e["e"][o, 0]), r(e["e"][o, 1]), r(e["e"][o, 2]), r(e["e3"][o]),
                1e3 * np.median(e["e3"][o]), 1e3 * np.percentile(e["e3"][o], 95), 1e3 * e["e3"][o].max(),
                *(1e3 * e["e"][o].mean(0)), r(e["e_depth"][o]), r(e["e_lat"][o])))
        return "\n".join(rows)

    def att_table(keys):
        rows = ["| source | tilt x RMSE | tilt y RMSE | in-plane (yaw) RMSE | total median | total p95 | in-plane bias |",
                "|---|---|---|---|---|---|---|"]
        for k in keys:
            e = E[k]; o = e["ok"]
            r = lambda x: np.sqrt(np.mean(x ** 2))
            rows.append("| %s | %.2f | %.2f | %.2f | %.2f | %.2f | %+.2f |" % (
                k, r(e["att"][o, 0]), r(e["att"][o, 1]), r(e["att"][o, 2]), np.median(e["att_tot"][o]),
                np.percentile(e["att_tot"][o], 95), e["att"][o, 2].mean()))
        return "\n".join(rows)

    def cond_table(keys):
        rows = ["| source | rest: std x / y / z (jitter) | rest 3D RMSE | moving (>0.1 m/s) 3D RMSE | lag vs mocap |",
                "|---|---|---|---|---|"]
        for k in keys:
            e = E[k]
            rs, mv = e["rest"], e["move"]
            # jitter: std of the error inside rest segments (removes the bias of each still pose)
            jit = []
            if rs.sum() > 20:
                seg = np.cumsum(np.r_[True, np.diff(rs.astype(int)) != 0])
                for s in np.unique(seg[rs]):
                    m = rs & (seg == s)
                    if m.sum() >= 10:
                        jit.append(e["e"][m] - e["e"][m].mean(0))
            jtxt = ("%.1f / %.1f / %.1f mm" % tuple(1e3 * np.concatenate(jit).std(axis=0))) if jit else \
                "n/a (never still >= 10 frames)"
            rtxt = ("%.1f mm (n=%d)" % (1e3 * np.sqrt(np.mean(e["e3"][rs] ** 2)), rs.sum())) if rs.sum() >= 10 else "n/a (n=%d)" % rs.sum()
            rows.append("| %s | %s | %s | %.1f mm (n=%d) | %+.0f ms |" % (
                k, jtxt, rtxt, 1e3 * np.sqrt(np.mean(e["e3"][mv] ** 2)) if mv.any() else np.nan, mv.sum(), 1e3 * e["lag"]))
        return "\n".join(rows)

    keys = [k for k in ("raw", "ekf", "live_in", "live_ekf") if k in E]
    det_rate = len(t_c) / max(n_frames, 1)
    avail = trk[rec["det"]].mean() if rec["det"].any() else 0
    nis = rec["nis"][np.isfinite(rec["nis"])]
    acc_rate = rec["acc"][rec["det"]].mean() if rec["det"].any() else 0
    eo = E["ekf"]["ok"] if "ekf" in E else None

    # NEES-like consistency: position error / predicted sigma (virtual frame sigma, rotate error into it)
    if "ekf" in E:
        e_virtual = E["ekf"]["e"] @ A.T
        z_score = e_virtual / ekf_sig_virtual
        frac1 = np.mean(np.abs(z_score[eo]) < 1, axis=0)
        frac2 = np.mean(np.abs(z_score[eo]) < 2, axis=0)

    # live diag summary
    diag_line = "no diagnostics recorded"
    if data.get("/drone%d/aruco_ekf/diag" % D):
        s = data["/drone%d/aruco_ekf/diag" % D][-1][1].status[0]
        kv = {x.key: x.value for x in s.values}
        diag_line = "live EKF at the end: %s - updates %s, rejected %s, re-inits %s, published %s, last NIS %s" % (
            s.message, kv.get("updates"), kv.get("rejected"), kv.get("reinits"), kv.get("published"), kv.get("nis_last"))

    # ------------------------------------------------------------------------------------------------- figures
    figs = []

    def save(fig, fname, caption):
        fig.savefig(os.path.join(out, fname)); plt.close(fig); figs.append((fname, caption))

    tt = lambda t: np.asarray(t) - T0
    # 1 overview: top view + side view
    fig, ax = plt.subplots(1, 2, figsize=(13, 5.5))
    for axi, (i, j, lab) in zip(ax, ((0, 1, "top view x-y"), (0, 2, "side view x-z"))):
        tp = truth(t_c)[0]
        axi.plot(tp[:, i], tp[:, j], "-", color=COL["truth"], lw=0.8, label="mocap (truth)")
        axi.plot(raw[1][:, i], raw[1][:, j], ".", ms=1.5, color=COL["raw"], alpha=0.5, label="raw PnP")
        if "ekf" in E:
            axi.plot(ekf[1][:, i], ekf[1][:, j], "-", lw=0.8, color=COL["ekf"], alpha=0.9, label="EKF")
        axi.plot(ex["t_WC"][i], ex["t_WC"][j], "r*", ms=14, label="camera")
        ax_c = ex["R_WC"][:, 2]
        axi.annotate("", xy=(ex["t_WC"][i] + 0.5 * ax_c[i], ex["t_WC"][j] + 0.5 * ax_c[j]), xytext=(ex["t_WC"][i], ex["t_WC"][j]),
                     arrowprops=dict(arrowstyle="->", color="r"))
        axi.set_aspect("equal"); axi.set_title(lab); axi.set_xlabel("xyz"[i] + " [m]"); axi.set_ylabel("xyz"[j] + " [m]")
    ax[0].legend(loc="best", fontsize=8)
    save(fig, "fig01_overview.png", "Trajectory in the mocap frame (top and side view), camera and its viewing direction.")

    # 2 position time series
    fig, ax = plt.subplots(3, 1, figsize=(14, 8), sharex=True)
    tgrid = np.arange(t_c[0], t_c[-1], 0.01)
    tp = truth(tgrid)[0]
    for i in range(3):
        ax[i].plot(tt(tgrid), tp[:, i], "-", color=COL["truth"], lw=1, label="mocap")
        ax[i].plot(tt(raw[0]), raw[1][:, i], ".", ms=1.5, color=COL["raw"], alpha=0.5, label="raw PnP")
        if "ekf" in E:
            ax[i].plot(tt(ekf[0]), ekf[1][:, i], ".", ms=1, color=COL["ekf"], label="EKF")
        ax[i].set_ylabel("xyz"[i] + " [m]")
    ax[0].legend(loc="upper right", ncol=3); ax[2].set_xlabel("time [s]")
    save(fig, "fig02_position_timeseries.png", "Position over time: mocap vs raw PnP vs EKF.")

    # 3 errors over time + speed + tracking
    fig, ax = plt.subplots(4, 1, figsize=(14, 10), sharex=True)
    for k in keys:
        e = E[k]; o = e["ok"]
        ax[0].plot(tt(e["t"][o]), 1e3 * e["e3"][o], ".", ms=1.2, color=COL[k], alpha=0.6, label=k)
        ax[1].plot(tt(e["t"][o]), 1e3 * e["e_depth"][o], ".", ms=1.2, color=COL[k], alpha=0.6)
        ax[2].plot(tt(e["t"][o]), e["att_tot"][o], ".", ms=1.2, color=COL[k], alpha=0.6)
    ax[0].set_ylabel("3D pos error [mm]"); ax[0].set_ylim(0, np.nanpercentile(1e3 * E["raw"]["e3"], 99) * 1.2); ax[0].legend(ncol=4)
    ax[1].set_ylabel("depth error [mm]\n(along camera ray)"); ax[1].axhline(0, color="k", lw=0.5)
    ax[2].set_ylabel("attitude error [deg]"); ax[2].set_ylim(0, np.nanpercentile(E["raw"]["att_tot"], 99) * 1.1)
    ax[3].plot(tt(tm), np.linalg.norm(vm, axis=1), "-", color="k", lw=0.8, label="plate speed (mocap)")
    ax[3].set_ylabel("speed [m/s]")
    det_t = rec["t"]
    ax3b = ax[3].twinx()
    ax3b.fill_between(tt(det_t), 0, rec["tr"].astype(float), step="post", color=COL["ekf"], alpha=0.15, label="EKF tracking")
    ax3b.fill_between(tt(det_t), 0, (~rec["det"]).astype(float) * 0.5, step="post", color="r", alpha=0.25, label="no detection")
    ax3b.set_ylim(0, 1.05); ax3b.set_yticks([])
    ax[3].legend(loc="upper left"); ax3b.legend(loc="upper right"); ax[3].set_xlabel("time [s]")
    save(fig, "fig03_errors_over_time.png", "Errors over time (3D, depth along the camera ray, attitude), with the plate's "
         "speed, EKF tracking (blue band) and frames without a detection (red).")

    # 4 distributions
    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    for i in range(3):
        lim = np.nanpercentile(np.abs(1e3 * E["raw"]["e"][:, i]), 99)
        bins = np.linspace(-lim, lim, 70)
        for k in keys:
            ax[0, i].hist(1e3 * E[k]["e"][E[k]["ok"], i], bins=bins, histtype="step", lw=1.4, color=COL[k], density=True, label=k)
        ax[0, i].set_title("%s error [mm]" % "xyz"[i])
    ax[0, 0].legend()
    for k in keys:
        o = E[k]["ok"]
        s = np.sort(1e3 * E[k]["e3"][o]); ax[1, 0].plot(s, np.linspace(0, 1, len(s)), color=COL[k], label=k)
        s = np.sort(E[k]["att_tot"][o]); ax[1, 1].plot(s, np.linspace(0, 1, len(s)), color=COL[k], label=k)
        ax[1, 2].hist(E[k]["att"][o, 2], bins=np.linspace(-15, 15, 61), histtype="step", lw=1.4, color=COL[k], density=True, label=k)
    ax[1, 0].set(title="CDF of 3D position error", xlabel="mm", ylabel="fraction"); ax[1, 0].set_xlim(0, np.nanpercentile(1e3 * E["raw"]["e3"], 99))
    ax[1, 1].set(title="CDF of attitude error (total)", xlabel="deg"); ax[1, 1].set_xlim(0, np.nanpercentile(E["raw"]["att_tot"], 99))
    ax[1, 2].set(title="in-plane (yaw) error", xlabel="deg"); ax[1, 2].legend()
    for a_ in ax[1, :2]:
        a_.axhline(0.5, color="gray", lw=0.5, ls="--"); a_.axhline(0.95, color="gray", lw=0.5, ls="--")
    save(fig, "fig04_error_distributions.png", "Error distributions: per-axis histograms, CDFs of 3D position and attitude "
         "error (dashed: median, 95 %), in-plane rotation error.")

    # 5 error vs conditions
    fig, ax = plt.subplots(2, 3, figsize=(15, 8))
    conds = [("dist", np.linspace(np.nanpercentile(E["raw"]["dist"], 1), np.nanpercentile(E["raw"]["dist"], 99), 10), "distance to camera [m]"),
             ("view", np.linspace(0, np.nanpercentile(E["raw"]["view"], 99), 10), "viewing angle off the marker normal [deg]"),
             ("speed", np.linspace(0, max(0.1, np.nanpercentile(E["raw"]["speed"], 99)), 10), "plate speed [m/s]")]
    for j, (c, bins, lab) in enumerate(conds):
        for k in keys:
            e = E[k]; o = e["ok"]
            x, med, p90, n = binned(e[c][o], 1e3 * e["e3"][o], bins)
            ax[0, j].plot(x, med, "o-", color=COL[k], label="%s median" % k)
            ax[0, j].plot(x, p90, "^--", color=COL[k], alpha=0.5, ms=4, label="%s p90" % k)
            x, med, _, _ = binned(e[c][o], e["att_tot"][o], bins)
            ax[1, j].plot(x, med, "o-", color=COL[k], label=k)
        ax[0, j].set(xlabel=lab, ylabel="3D position error [mm]"); ax[1, j].set(xlabel=lab, ylabel="median attitude error [deg]")
    ax[0, 0].legend(fontsize=7)
    save(fig, "fig05_error_vs_conditions.png", "What drives the error: binned median (and p90) error versus distance, viewing "
         "angle and speed.")

    # 6 camera-frame decomposition (depth vs lateral) and noise vs distance
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.8))
    for k in keys:
        e = E[k]; o = e["ok"]
        ax[0].hist(1e3 * e["e_depth"][o], bins=np.linspace(-200, 200, 81), histtype="step", lw=1.4, color=COL[k], density=True, label=k)
        ax[1].hist(1e3 * e["e_lat"][o], bins=np.linspace(0, 60, 61), histtype="step", lw=1.4, color=COL[k], density=True, label=k)
        x, med, _, _ = binned(e["dist"][o], 1e3 * np.abs(e["e_depth"][o]), conds[0][1])
        ax[2].plot(x, med, "o-", color=COL[k], label="%s |depth|" % k)
        x, med, _, _ = binned(e["dist"][o], 1e3 * e["e_lat"][o], conds[0][1])
        ax[2].plot(x, med, "s--", color=COL[k], alpha=0.6, label="%s lateral" % k)
    ax[0].set(title="error ALONG the camera ray (depth)", xlabel="mm"); ax[0].legend()
    ax[1].set(title="error ACROSS the ray (lateral)", xlabel="mm")
    ax[2].set(title="median error vs distance", xlabel="distance [m]", ylabel="mm"); ax[2].legend(fontsize=7)
    save(fig, "fig06_depth_vs_lateral.png", "Error in the camera frame: a single camera measures across the ray very well and "
         "depth (from the marker's apparent size) poorly; depth noise grows with distance squared.")

    # 7 lag and smoothing
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.8))
    for k in keys:
        ax[0].plot(1e3 * E[k]["lag_grid"], 1e3 * E[k]["lag_cost"], color=COL[k], label="%s (best %+.0f ms)" % (k, 1e3 * E[k]["lag"]))
    ax[0].set(title="position RMSE vs time shift (lag)", xlabel="shift [ms] (+ = estimate late)", ylabel="RMSE [mm]"); ax[0].legend()
    # a zoom on the most dynamic 6 s
    sp = np.linalg.norm(vm, axis=1)
    if len(tm) > 600:
        w = 600
        cs = np.convolve(sp, np.ones(w), mode="valid")
        i0 = int(np.argmax(cs)); z0, z1 = tm[i0], tm[min(i0 + w, len(tm) - 1)]
        ax_ = int(np.argmax(np.ptp(pm[i0:i0 + w], axis=0)))
        tz = np.arange(z0, z1, 0.005)
        ax[1].plot(tt(tz), truth(tz)[0][:, ax_], "-", color=COL["truth"], lw=1.2, label="mocap")
        for k in keys:
            m = (E[k]["t"] >= z0) & (E[k]["t"] <= z1)
            ax[1].plot(tt(E[k]["t"][m]), E[k]["p"][m, ax_], ".-" if k == "ekf" else ".", ms=3, lw=0.6, color=COL[k], label=k)
        ax[1].set(title="zoom: fastest 6 s (axis %s)" % "xyz"[ax_], xlabel="time [s]", ylabel="m"); ax[1].legend(fontsize=7)
    # jitter at rest
    if "ekf" in E:
        rs_raw, rs_ekf = E["raw"]["rest"], E["ekf"]["rest"]
        for k, rs in (("raw", rs_raw), ("ekf", rs_ekf)):
            if rs.sum() > 50:
                d = E[k]["e"][rs] - np.median(E[k]["e"][rs], 0)
                ax[2].hist(1e3 * np.linalg.norm(d, axis=1), bins=np.linspace(0, 80, 81), histtype="step", lw=1.4,
                           color=COL[k], density=True, label=k)
        ax[2].set(title="at rest (< 3 cm/s): spread around the median", xlabel="mm"); ax[2].legend()
    save(fig, "fig07_lag_and_smoothing.png", "Lag (time shift that minimises the error), a zoom on fast motion, and the "
         "jitter while the plate is still.")

    # 8 EKF health
    fig, ax = plt.subplots(2, 2, figsize=(15, 8))
    m = np.isfinite(rec["nis"])
    ax[0, 0].semilogy(tt(rec["t"][m]), rec["nis"][m], ".", ms=1.5, color=COL["ekf"], label="NIS (plate_up)" if frame == "plate_up" else "NIS")
    if rec_m is not None:
        mm = np.isfinite(rec_m["nis"])
        ax[0, 0].semilogy(tt(rec_m["t"][mm]), rec_m["nis"][mm], ".", ms=1.0, color="r", alpha=0.4, label="NIS, mocap frame (= live)")
    ax[0, 0].axhline(CHI2_999_8, color="k", ls="--", lw=1, label="gate (chi2 99.9 %, 8 dof)")
    ax[0, 0].axhline(8, color="gray", ls=":", lw=1, label="expected mean (8)")
    ax[0, 0].set(title="normalised innovation squared per update", xlabel="time [s]"); ax[0, 0].legend(fontsize=7)
    if len(nis):
        ax[0, 1].hist(np.clip(nis, 0, 100), bins=np.linspace(0, 100, 101), density=True, color=COL["ekf"], alpha=0.6, label="NIS")
        xx = np.linspace(0.01, 100, 400)
        from math import gamma
        ax[0, 1].plot(xx, xx ** 3 * np.exp(-xx / 2) / (2 ** 4 * gamma(4)), "k-", lw=1, label="chi2, 8 dof (consistent filter)")
        ax[0, 1].set(title="NIS distribution (median %.1f, mean %.1f)" % (np.median(nis), np.mean(nis)), xlabel="NIS"); ax[0, 1].legend()
    if "ekf" in E:
        for i, c in enumerate("xyz"):
            ax[1, 0].plot(tt(E["ekf"]["t"][eo]), 1e3 * np.abs(e_virtual[eo, i]), ".", ms=0.8, alpha=0.3, color="C%d" % i)
            ax[1, 0].plot(tt(E["ekf"]["t"][eo]), 1e3 * 2 * ekf_sig_virtual[eo, i], "-", lw=0.8, color="C%d" % i,
                          label="|err %s| and 2 sigma" % "xyz"[i])
        ax[1, 0].set(title="EKF error vs its own 2-sigma (%s frame)" % frame, xlabel="time [s]", ylabel="mm"); ax[1, 0].set_yscale("log")
        ax[1, 0].legend(fontsize=7)
        for i, c in enumerate("xyz"):
            ax[1, 1].hist(np.clip(z_score[eo, i], -6, 6), bins=np.linspace(-6, 6, 61), histtype="step", lw=1.3, density=True,
                          label="%s: %.0f%% within 1 sigma" % (c, 100 * frac1[i]))
        xx = np.linspace(-6, 6, 200); ax[1, 1].plot(xx, np.exp(-xx ** 2 / 2) / np.sqrt(2 * np.pi), "k-", lw=1, label="N(0,1)")
        ax[1, 1].set(title="error / predicted sigma (consistent: N(0,1), 68% within 1)", xlabel="z-score"); ax[1, 1].legend(fontsize=7)
    save(fig, "fig08_ekf_health.png", "EKF health: innovation test (NIS) against the gate, and whether the filter's own "
         "uncertainty matches its real error (consistency).")

    # 9 velocity
    if "ekf" in E:
        fig, ax = plt.subplots(1, 2, figsize=(15, 4.8))
        vt = np.array([np.interp(E["ekf"]["t"] + dt, tm, vm[:, i]) for i in range(3)]).T
        sp_t, sp_e = np.linalg.norm(vt, axis=1), np.linalg.norm(ekf_v, axis=1)
        ax[0].plot(tt(E["ekf"]["t"]), sp_t, "-", color=COL["truth"], lw=0.8, label="mocap speed")
        ax[0].plot(tt(E["ekf"]["t"]), sp_e, "-", color=COL["ekf"], lw=0.6, alpha=0.8, label="EKF speed")
        ax[0].set(title="speed", xlabel="time [s]", ylabel="m/s"); ax[0].legend()
        ve = ekf_v - vt
        ax[1].hist(np.linalg.norm(ve, axis=1), bins=np.linspace(0, np.percentile(np.linalg.norm(ve, axis=1), 99), 80), color=COL["ekf"])
        ax[1].set(title="EKF velocity error |v - v_mocap| (median %.3f, p95 %.3f m/s)" % (
            np.median(np.linalg.norm(ve, axis=1)), np.percentile(np.linalg.norm(ve, axis=1), 95)), xlabel="m/s")
        save(fig, "fig09_velocity.png", "EKF velocity against the mocap velocity (mocap differentiated, 90 ms smoothing).")
        vel_line = "EKF velocity error: median %.3f m/s, p95 %.3f m/s" % (np.median(np.linalg.norm(ve, axis=1)),
                                                                          np.percentile(np.linalg.norm(ve, axis=1), 95))
    else:
        vel_line = ""

    # 10 depth bias vs tilt from level (EKF level-marker model) and vs distance (scale)
    fig, ax = plt.subplots(1, 2, figsize=(15, 4.8))
    tb = np.array([0, 5, 10, 15, 20, 30, 60])
    tilt_rows = ["| tilt from level | n (ekf) | EKF depth bias % of distance | raw depth bias % of distance |", "|---|---|---|---|"]
    for k in keys:
        e = E[k]; o = e["ok"]
        x, med, _, n_ = binned(e["tilt"][o], 100 * e["dbias_rel"][o], tb)
        mean = [100 * np.mean(e["dbias_rel"][o][(e["tilt"][o] >= tb[i]) & (e["tilt"][o] < tb[i + 1])]) if n_[i] >= 20 else np.nan
                for i in range(len(tb) - 1)]
        ax[0].plot(x, mean, "o-", color=COL[k], label=k)
        x, med, _, _ = binned(e["dist"][o], 1e3 * e["e_depth"][o], conds[0][1])
        ax[1].plot(x, med, "o-", color=COL[k], label=k)
    for i in range(len(tb) - 1):
        cells = []
        for k in ("ekf", "raw"):
            if k not in E:
                cells.append("-"); continue
            e = E[k]; o = e["ok"]; m = o & (e["tilt"] >= tb[i]) & (e["tilt"] < tb[i + 1])
            cells.append("%+.1f %%" % (100 * e["dbias_rel"][m].mean()) if m.sum() >= 20 else "-")
        n_e = int((E["ekf"]["ok"] & (E["ekf"]["tilt"] >= tb[i]) & (E["ekf"]["tilt"] < tb[i + 1])).sum()) if "ekf" in E else 0
        tilt_rows.append("| %d-%d deg | %d | %s | %s |" % (tb[i], tb[i + 1], n_e, cells[0], cells[1]))
    ax[0].axhline(0, color="k", lw=0.5)
    ax[0].set(title="depth bias vs marker tilt from level (EKF assumes a level marker)", xlabel="tilt [deg]",
              ylabel="depth bias [% of distance]"); ax[0].legend()
    ax[1].axhline(0, color="k", lw=0.5)
    ax[1].set(title="signed depth error vs distance (grows with distance = scale, flat = offset)", xlabel="distance [m]", ylabel="median depth error [mm]")
    ax[1].legend()
    save(fig, "fig10_depth_bias_tilt_scale.png", "Depth bias versus the marker's tilt from level (the EKF's measurement model "
         "assumes a level marker) and versus distance (a bias proportional to distance is a scale error: marker size or focal length).")

    # ------------------------------------------------------------------------------------------------- csv
    for k in keys:
        e = E[k]
        rpy, rpy_t = np.degrees(rpy_from_R(e["R"])), np.degrees(rpy_from_R(e["R_true"]))
        np.savetxt(os.path.join(out, "samples_%s.csv" % k),
                   np.column_stack([e["t"] - T0, e["p"], rpy, e["p_true"], rpy_t, e["e"], e["e3"], e["e_depth"], e["e_lat"],
                                    e["att"], e["dist"], e["view"], e["speed"]]),
                   delimiter=",", fmt="%.6f", comments="",
                   header="t,x,y,z,roll,pitch,yaw,x_true,y_true,z_true,roll_true,pitch_true,yaw_true,err_x,err_y,err_z,err_3d,"
                          "err_depth,err_lateral,att_err_x_deg,att_err_y_deg,att_err_inplane_deg,dist_m,view_deg,speed_mps")

    # ------------------------------------------------------------------------------------------------- report
    r_raw = np.sqrt(np.mean(E["raw"]["e3"][E["raw"]["ok"]] ** 2))
    lines = ["# EKF evaluation: `%s`" % name, "",
             "_%s - analyze_ekf.py_" % datetime.datetime.now().strftime("%Y-%m-%d %H:%M"), "",
             "## Setup", "",
             "| | |", "|---|---|",
             "| bag | `%s` (%.0f s, %d camera frames, %d mocap poses at %.0f Hz) |" % (bag, tm[-1] - tm[0], n_frames, len(tm),
                                                                                 (len(tm) - 1) / (tm[-1] - tm[0])),
             "| extrinsics | `%s` (time offset %+.0f ms) |" % (a.extrinsics, 1e3 * dt),
             "| marker | id %d, %.0f mm |" % (D, 1e3 * size),
             "| camera | at (%.2f, %.2f, %.2f) m, optical axis (%.2f, %.2f, %.2f), %.1f deg from straight down |" % (
                 *ex["t_WC"], *ex["R_WC"][:, 2], np.degrees(np.arccos(np.clip(-ex["R_WC"][2, 2], -1, 1)))),
             "| plate | distance %.2f-%.2f m (median %.2f), viewing angle median %.0f deg, tilt from vertical median %.0f deg |" % (
                 np.percentile(E["raw"]["dist"], 5), np.percentile(E["raw"]["dist"], 95), np.median(E["raw"]["dist"]),
                 np.median(E["raw"]["view"]), np.median(tilt)),
             "| EKF replay | %s frame; config: %s |" % (frame, ", ".join("%s=%s" % (k_, getattr(cfg, k_)) for k_ in (
                 "adaptive_q", "r_px_x", "sigma_acc", "sigma_angacc", "estimate_corner_bias", "marker_size")) +
                 (" (overrides: %s)" % " ".join(a.ekf) if a.ekf else "")),
             "", "## Availability", "",
             "| | |", "|---|---|",
             "| marker detected | %.1f %% of camera frames (%d of %d) |" % (100 * det_rate, len(t_c), n_frames),
             "| EKF tracking (replay) | %.1f %% of detections; updates accepted %.1f %%; re-inits %d |" % (
                 100 * avail, 100 * acc_rate, rec["reinit"][-1] if len(rec["reinit"]) else 0),
             ]
    if rec_m is not None:
        lines.append("| EKF in the plain mocap frame | tracking %.1f %% of detections, accepted %.1f %% (this is what the live node does "
                     "with an upright plate) |" % (100 * rec_m["tr"][rec_m["det"]].mean(), 100 * rec_m["acc"][rec_m["det"]].mean()))
    lines += ["| live | %s |" % diag_line, "",
              "## Position accuracy (mm, mocap frame)", "", pos_table(keys), "",
              "_depth = error along the camera ray, lateral = across it._", "",
              "## Attitude accuracy (deg, marker/body frame)", "", att_table(keys), "",
              "_tilt x/y = rotation out of the marker plane (single-camera PnP is weak here); in-plane = rotation about the "
              "marker normal (= yaw for a drone)._", "",
              "## Noise, motion and lag", "", cond_table(keys), "", vel_line, "",
              "## Depth bias vs tilt (fig10)", "", "\n".join(tilt_rows), ""]
    if "ekf" in E:
        r_ekf = np.sqrt(np.mean(E["ekf"]["e3"][eo] ** 2))
        lines += ["## EKF consistency", "",
                  "| | |", "|---|---|",
                  "| NIS (8 dof) | median %.1f, mean %.1f (consistent: ~7.3 / 8); above the gate %.1f %% |" % (
                      np.median(nis), np.mean(nis), 100 * np.mean(nis > CHI2_999_8)),
                  "| error within 1 sigma (x, y, z of the EKF frame) | %s %% (consistent: 68 %%) |" % (
                      " / ".join("%.0f" % (100 * v) for v in frac1)),
                  "| error within 2 sigma | %s %% (consistent: 95 %%) |" % (" / ".join("%.0f" % (100 * v) for v in frac2)), "",
                  "## Verdict", ""]
        verdict = []
        verdict.append("- **Position:** the EKF's 3D RMSE is %.1f mm against %.1f mm for the raw per-frame PnP (%+.0f %%)." % (
            1e3 * r_ekf, 1e3 * r_raw, 100 * (r_ekf / r_raw - 1)))
        dl, dr = (np.sqrt(np.mean(E[k_]["e_depth"][E[k_]["ok"]] ** 2)) for k_ in ("ekf", "raw"))
        ll, lr = (np.sqrt(np.mean(E[k_]["e_lat"][E[k_]["ok"]] ** 2)) for k_ in ("ekf", "raw"))
        verdict.append("- **Where the error is:** depth (along the ray) RMSE raw %.1f -> EKF %.1f mm; lateral raw %.1f -> EKF %.1f mm. "
                       "A single camera gets depth only from the marker's size in pixels, so depth dominates and grows with "
                       "distance squared (fig06)." % (1e3 * dr, 1e3 * dl, 1e3 * lr, 1e3 * ll))
        verdict.append("- **Lag:** EKF %+.0f ms vs raw %+.0f ms (fig07). The live node also predicts forward to the publish time, "
                       "which this replay does not." % (1e3 * E["ekf"]["lag"], 1e3 * E["raw"]["lag"]))
        ro = E["raw"]["ok"]
        Areg = np.c_[np.ones(ro.sum()), E["raw"]["dist"][ro]]
        (off, scl), *_ = np.linalg.lstsq(Areg, E["raw"]["e_depth"][ro], rcond=None)
        span = np.percentile(E["raw"]["dist"][ro], 95) - np.percentile(E["raw"]["dist"][ro], 5)
        if abs(scl) * span > abs(off) and abs(scl) > 0.005:
            verdict.append("- **Raw depth bias = scale:** fitted %+.1f mm %+.1f %% x distance: the marker size (%.1f mm used) or "
                           "the focal length is about %.1f %% too %s. Measure the printed black square with calipers, check the "
                           "lens calibration (`make aruco_calib`)." % (1e3 * off, 100 * scl, 1e3 * size, abs(100 * scl),
                                                                       "large" if scl > 0 else "small"))
        else:
            verdict.append("- **Raw depth bias = constant offset:** fitted %+.1f mm %+.2f %% x distance (median %+.1f mm): the same at "
                           "every distance, so NOT the marker size or focal length (those scale with distance). It is an offset along "
                           "the viewing direction: the calibrated camera position along its optical axis and the marker's offset on "
                           "the rigid body along its normal look the same when the plate faces the camera, and the calibration "
                           "cannot separate them well. Fix: recalibrate with the plate seen from more varied angles (tilt it "
                           "+-40 deg, sweep the full depth range), or measure the rigid-body pivot to the marker centre and pass it "
                           "with `ARGS=\"--pivot x,y,z --pivot-sigma 0.003\"`." % (1e3 * off, 100 * scl,
                                                                                     1e3 * np.median(E["raw"]["e_depth"][ro])))
        lvl = E["ekf"]["ok"] & (E["ekf"]["tilt"] < 5)
        lvl_raw = E["raw"]["ok"] & (E["raw"]["tilt"] < 5)
        if lvl.sum() >= 20 and lvl_raw.sum() >= 20:
            if cfg.estimate_tilt:
                verdict.append("- **EKF tilt model:** roll / pitch are EKF states (estimate_tilt). Depth bias for a nearly level marker "
                               "(< 5 deg): EKF %+.1f %%, raw PnP %+.1f %% of the distance; per tilt: table above, fig10." % (
                                   100 * E["ekf"]["dbias_rel"][lvl].mean(), 100 * E["raw"]["dbias_rel"][lvl_raw].mean()))
            else:
                verdict.append("- **EKF level-marker model:** inside the EKF the marker is level (roll / pitch are not states; "
                               "estimate_tilt=true makes them states). Its depth bias is %+.1f %% of the distance for a nearly level "
                               "marker (< 5 deg) and grows with tilt (table above, fig10), while the raw PnP stays near %+.1f %%. A drone "
                               "tilting 10-15 deg in a manoeuvre would see this as an altitude error of a few %% of its distance to the "
                               "camera." % (100 * E["ekf"]["dbias_rel"][lvl].mean(), 100 * E["raw"]["dbias_rel"][lvl_raw].mean()))
        q = np.median(nis)
        zin = 100 * frac1[2]
        if zin < 40:
            verdict.append("- **Consistency:** the pixel innovations are small (median NIS %.1f, ideal ~7.3) while only %.0f %% of the "
                           "depth errors lie within the filter's 1 sigma (ideal 68 %%): the depth error is a MODEL BIAS (the "
                           "level-marker model and the scale above), not noise - it hardly shows in the pixels, so retuning the noise "
                           "parameters cannot remove it (`make ekf_sweep`)." % (q, zin))
        else:
            verdict.append("- **Consistency:** median NIS %.1f (ideal ~7.3): the filter is %s." % (
                q, "well tuned" if 4 < q < 12 else ("over-confident (assumes less noise than there is: raise r_px_x / sigma_acc)"
                                                      if q >= 12 else "under-confident (assumes more noise than there is: lower r_px_x)")))
        verdict.append("- **What the EKF does well:** lateral error %.1f mm vs %.1f mm raw, attitude median %.1f deg vs %.1f deg raw "
                       "(it removes the PnP tilt flips), smooth velocity (median error %.2f m/s)." % (
                           1e3 * ll, 1e3 * lr, np.median(E["ekf"]["att_tot"][eo]), np.median(E["raw"]["att_tot"][E["raw"]["ok"]]),
                           np.median(np.linalg.norm(ekf_v - np.array([np.interp(E["ekf"]["t"] + dt, tm, vm[:, i]) for i in range(3)]).T, axis=1))))
        if frame == "plate_up" and rec_m is not None and cfg.estimate_tilt:
            verdict.append("- **Upright plate:** median tilt %.0f deg from level. The replay ran in the plate_up frame; in the real mocap "
                           "frame (what the live node sees) the EKF tracks %.0f %% of detections and accepts %.0f %% of the updates "
                           "(roll / pitch are states, so the upright plate is fine)." % (
                               np.median(tilt), 100 * rec_m["tr"][rec_m["det"]].mean(), 100 * rec_m["acc"][rec_m["det"]].mean()))
        elif frame == "plate_up" and rec_m is not None:
            verdict.append("- **Geometry warning:** the plate was held upright (tilt %.0f deg). In the real mocap frame the EKF "
                           "tracks only %.0f %% of detections - this is why the live `odom_filtered` was empty. For the drone setup "
                           "(camera on the roof looking down, marker flat on the drone) this does not occur; for tests with this "
                           "side camera, hold the plate flat or mount the camera looking down." % (
                               np.median(tilt), 100 * rec_m["tr"][rec_m["det"]].mean()))
        lines += verdict + [""]
    lines += ["## Figures", ""] + ["### %s\n%s\n\n![](%s)\n" % (f, c, f) for f, c in figs]
    lines += ["## Files", "", "`samples_<source>.csv`: per-sample estimate, truth, errors (world, depth/lateral, attitude) and "
              "conditions (distance, viewing angle, speed)."]
    with open(os.path.join(out, "report.md"), "w") as fh:
        fh.write("\n".join(lines) + "\n")
    print("\n".join(lines[:lines.index("## Figures")]))
    print("\nwrote %s/ (report.md, %d figures, csv)" % (out, len(figs)))


if __name__ == "__main__":
    main()
