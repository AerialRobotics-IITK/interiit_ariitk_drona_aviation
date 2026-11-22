"""Is the simulated camera chain as good / as bad as the real one? Analysis of a recording of record_sim.py (open-loop run, ODOM=gazebo).

  python3 ekf_analysis/analyze_sim_run.py ekf_analysis/results/rec.npz [--out evaluations/realism/sim_run.md]

Needs the run's cameras files (~/.magis/sitl/cameras_truth.yaml = what Gazebo rendered, cameras_sim.yaml = what the detector / EKF were told).
Measures what was measured on the real recordings (evaluations/realism/real_reference.json):
  * detection probability against the marker's blur (image speed * 5 ms), per drone and camera frame
  * the EKF (replayed offline with the real-mode configuration, with or without the 2026-11 changes) against Gazebo truth: error by speed
  * the hover bias and noise on the ground and in the air
"""
import argparse
import dataclasses
import json
import math
import os
import sys

import numpy as np

WS = os.environ.get("MAGIS_WS", os.getcwd())
sys.path.insert(0, os.path.join(WS, "src", "magis_aruco"))
from magis_aruco.ekf_core import Ekf, EkfConfig   # noqa: E402
from magis_aruco.geometry import CameraModel, load_cameras   # noqa: E402

RUN = os.path.expanduser("~/.magis/sitl")


def cam(path):
    c = load_cameras(path)["cameras"][0]
    return CameraModel(c["K"], c["R_wc"], c["c"])


def interp(T, t):
    j = np.clip(np.searchsorted(T[:, 0], t), 1, len(T) - 1)
    a = ((t - T[j - 1, 0]) / np.maximum(T[j, 0] - T[j - 1, 0], 1e-9))[:, None]
    return T[j - 1, 2:8] * (1 - a) + T[j, 2:8] * a


def image_speed(truth, p, v):
    """px/s of a point at p moving with v in the true camera."""
    uv, z = truth.project(np.vstack([p, p + v * 1e-3]))
    return float(np.hypot(*((uv[1] - uv[0]) * 1e3))), float(z[0]), uv[0]


def detection_vs_blur(rec, truth, drones=(1, 2, 3, 4), blur_scale_t=0.005, dz=0.032):
    mk, tr = rec["mk"], rec["tr"]
    frames = np.unique(mk[:, 0])
    got = {d: set(np.round(mk[mk[:, 1] == d][:, 0], 4)) for d in drones}
    edges = [0, 0.25, 0.5, 1.0, 1.5, 2.5, 4.0, 99]
    cnt = np.zeros((len(edges) - 1, 2))
    for d in drones:
        T = tr[tr[:, 1] == d]
        S = interp(T, frames)
        for t, s in zip(frames, S):
            p = s[:3] + [0, 0, dz]
            sp, z, uv = image_speed(truth, p, s[3:6])
            if z < 0.5 or s[2] < 0.3 or not (40 < uv[0] < 1880 and 40 < uv[1] < 1040):
                continue                                                     # on the ground (static) / outside the picture: not part of the curve
            b = sp * blur_scale_t
            k = np.searchsorted(edges, b, side="right") - 1
            cnt[k, 0] += round(t, 4) in got[d]
            cnt[k, 1] += 1
    return [(edges[i], edges[i + 1], cnt[i, 0] / cnt[i, 1] if cnt[i, 1] else float("nan"), int(cnt[i, 1])) for i in range(len(cnt))]


def replay(rec, belief, kw, drones=(1, 2, 3, 4)):
    mk, tr = rec["mk"], rec["tr"]
    frames = np.unique(mk[:, 0])
    out = {}
    for d in drones:
        R = mk[mk[:, 1] == d]
        rows = {round(t, 4): r for t, r in zip(R[:, 0], R)}
        f = Ekf(EkfConfig(**dict(dict(marker_size=0.05, r_px_x=1.5, adaptive_q=True, estimate_tilt=True), **kw)), [belief])
        ts, P, V, trk = [], [], [], []
        for t in frames:
            r = rows.get(round(t, 4))
            f.step(float(t), 0, r[2:].reshape(4, 2) if r is not None else None)
            if f.initialised():
                o = f.output(f.t)
                ts.append(t); P.append(o["p"]); V.append(o["v"]); trk.append(f.tracking())
        ts, P, V, trk = map(np.array, (ts, P, V, trk))
        s = interp(tr[tr[:, 1] == d], ts)
        off = np.median((P - s[:, :3])[ts < ts[0] + 10], axis=0)              # the constant belief-vs-truth calibration offset (first 10 s, on the ground)
        out[d] = (ts, P - off, V, s[:, :3], s[:, 3:6], trk, off)
    return out


def ekf_table(out):
    rows = []
    for d, (ts, P, V, tp, tv, trk, off) in out.items():
        sp = np.hypot(tv[:, 0], tv[:, 1])
        e = np.linalg.norm(P - tp, axis=1)
        ev = np.linalg.norm(V[:, :2] - tv[:, :2], axis=1)
        fly = (tp[:, 2] > 0.3) & trk
        for name, m in (("ground", (tp[:, 2] < 0.1) & trk), ("hover (< 5 cm/s)", fly & (sp < 0.05)), ("slow (0.05-0.3 m/s)", fly & (sp >= 0.05) & (sp < 0.3)),
                        ("fast (> 0.3 m/s)", fly & (sp >= 0.3))):
            if m.sum() > 20:
                z = (P - tp)[m, 2]
                rows.append((name, d, int(m.sum()), 1e3 * np.median(e[m]), 1e3 * np.percentile(e[m], 95), 1e3 * np.sqrt((e[m] ** 2).mean()), 1e3 * np.median(z), np.sqrt((ev[m] ** 2).mean())))
    agg = {}
    for r in rows:
        agg.setdefault(r[0], []).append(r[2:])
    return {k: np.mean(v, axis=0) for k, v in agg.items()}, {k: sum(x[0] for x in v) for k, v in agg.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec")
    ap.add_argument("--truth-cameras", default=os.path.join(RUN, "cameras_truth.yaml"))
    ap.add_argument("--belief-cameras", default=os.path.join(RUN, "cameras_sim.yaml"))
    ap.add_argument("--reference", default=os.path.join(WS, "evaluations/realism/real_reference.json"))
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    rec = dict(np.load(a.rec))
    truth, belief = cam(a.truth_cameras), cam(a.belief_cameras)
    ref = json.load(open(a.reference)) if os.path.isfile(a.reference) else {}
    L = ["# Simulated camera chain vs the real camera", "", "recording `%s` (%d truth samples, %d camera frames)" % (os.path.basename(a.rec), len(rec["tr"]), len(np.unique(rec["mk"][:, 0]))), ""]
    L += ["## Detection probability against blur (blur px = image speed x 5 ms, the same definition as on the real recordings)", "",
          "| blur px | P(detected) sim (Gazebo chain) | n | P(detected) real (hand-moved marker, mocap) |", "|---|---|---|---|"]
    real_p = ref.get("detection_probability", {})
    for lo, hi, p, n in detection_vs_blur(rec, truth):
        rp = [v for k, v in real_p.items() if float(k.split("-")[0]) <= lo + 1e-9 and float(k.split("-")[1]) >= hi - 1e-9]
        L.append("| %g-%g | %.2f | %d | %s |" % (lo, hi, p, n, "%.2f" % rp[0] if rp else ""))
    cfgs = (("EKF as in the real run (tilt prior 8 deg, blur correction 1.5)", dict(tilt_prior_deg=8.0, blur_edge_gain=1.5)),
            ("EKF before these changes (free tilt, no blur correction)", {}))
    for title, kw in cfgs:
        t, n = ekf_table(replay(rec, belief, kw))
        L += ["", "## %s, against Gazebo truth (mm; velocity in m/s)" % title, "", "| phase | samples | 3D median | 3D p95 | 3D RMSE | z bias (median) | velocity RMSE |", "|---|---|---|---|---|---|---|"]
        for k, v in t.items():
            L.append("| %s | %d | %.1f | %.1f | %.1f | %+.1f | %.3f |" % (k, n[k], v[1], v[2], v[3], v[4], v[5]))
    if ref.get("ekf"):
        L += ["", "## Real camera (mocap truth, hand-moved marker; 270 s, 4.5k frames), same EKF configurations", "", "| configuration | 3D median | 3D p95 | 3D RMSE | depth bias |", "|---|---|---|---|---|"]
        for k, v in ref["ekf"].items():
            L.append("| %s | %.1f | %.1f | %.1f | %+.1f |" % (k, *v))
    text = "\n".join(L) + "\n"
    print(text)
    if a.out:
        open(a.out, "w").write(text)


if __name__ == "__main__":
    main()
