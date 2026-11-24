"""Accuracy of the camera tracking against the mocap, from one recorded bag.

  ros2 run magis_mocap_udp mocap_compare BAG [--extrinsics calibration/output/cameras_mocap.yaml] [--drone 1]
  (make mocap_compare BAG=...)

Truth = /mocap/plate/pose moved to the drone's base_link with T_BM (from mocap_extrinsics) at camera stamp + dt.
Compared, all in the mocap frame:
  pnp            single-frame PnP recomputed from /camK/markers with the mocap extrinsics (pure measurement accuracy)
  odom_in        /droneK/odom_in        as published (runtime cameras file -> mocap frame)
  odom_filtered  /droneK/odom_filtered  (EKF as it ran live; only meaningful if make aruco ran with the mocap cameras file)
  ekf_replay     the same EKF core re-run offline on the recorded /camK/markers, with the mocap extrinsics and the
                 make-aruco real-camera config (ekf.yaml + adaptive_q, r_px_x 1.5); `--ekf key=value ...` overrides
                 EkfConfig fields to tune it on the same data. Estimate at each frame's exposure time (no forward
                 prediction), so its "lag" is the filter's own smoothing lag.
The runtime cameras file is <bag>/cameras_runtime.yaml (saved by make mocap_record) or --runtime-cameras; if it is the mocap
extrinsics file itself, nothing is converted. WORLD_OFFSET / ATT_OFFSET must have been 0 during the recording.
Writes <bag>/compare/: report.txt, <source>.csv (t, aruco x y z roll pitch yaw, mocap ..., errors), plots.
"""
import argparse
import os
import sys

import numpy as np

from .common import (MARKER_DZ, R_BM_DRONE, body_to_drone, camera_pose_from_cameras_file, load_extrinsics,
                     marker_observations, mocap_series, pick_marker_size, read_bag, stamp)
from .se3 import interp_poses, log_so3, quat_to_R, rpy_from_R, wrap

WS = os.environ.get("MAGIS_WS", os.getcwd())


def odom_series(msgs):
    t = np.array([stamp(m.header) for _, m in msgs])
    p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z] for _, m in msgs])
    q = np.array([[m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
                   m.pose.pose.orientation.w] for _, m in msgs])
    ok = np.all(np.isfinite(p), axis=1) & np.all(np.isfinite(q), axis=1)
    return t[ok], p[ok], quat_to_R(q[ok])


def pnp_series(t, sols, R_WC, t_WC):
    """Drone base_link in the mocap frame from each detection; IPPE: the solution whose marker normal is closest to up."""
    P, R = [], []
    for s in sols:
        emin = min(x[2] for x in s)
        cand = [x for x in s if x[2] <= 3 * emin + 1.0]
        best = max(cand, key=lambda x: (R_WC @ x[0])[2, 2])
        R_WM = R_WC @ best[0]
        p_WM = R_WC @ best[1] + t_WC
        R.append(R_WM @ R_BM_DRONE.T)
        P.append(p_WM - MARKER_DZ * R_WM[:, 2])
    return np.asarray(t), np.array(P), np.array(R)


def ekf_config(size, overrides):
    """EkfConfig as make aruco runs it on the real camera: ekf.yaml, adaptive_q on, r_px_x 1.5, estimate_tilt on (8 deg level prior), blur_edge_gain 1.5, then `overrides`."""
    import dataclasses
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from magis_aruco.ekf_core import EkfConfig
    names = {f.name: f.type for f in dataclasses.fields(EkfConfig)}
    vals = {}
    with open(os.path.join(get_package_share_directory("magis_aruco"), "config", "ekf.yaml")) as f:
        doc = yaml.safe_load(f)
    for node in doc.values():
        vals.update({k: v for k, v in (node.get("ros__parameters") or {}).items() if k in names})
    # as aruco_detect.launch.py mode:=real; fields this magis_aruco's EkfConfig does not have (older versions) are skipped
    real = dict(adaptive_q=True, r_px_x=1.5, estimate_tilt=True, tilt_prior_deg=8.0, blur_edge_gain=1.5, marker_size=size)
    vals.update({k: v for k, v in real.items() if k in names})
    for kv in overrides or []:
        k, v = kv.split("=", 1)
        if k not in names:
            raise SystemExit("--ekf %s: not an EkfConfig field (%s)" % (k, ", ".join(sorted(names))))
        vals[k] = yaml.safe_load(v)
    base = EkfConfig()
    return EkfConfig(**{k: type(getattr(base, k))(v) for k, v in vals.items()})


def ekf_replay(msgs, drone, cfg, R_WC, t_WC):
    """Run the EKF core over the recorded detections (all frames, also those without the marker) -> t, p, R."""
    from magis_aruco.ekf_core import Ekf
    from magis_aruco.geometry import CameraModel
    f, cam = None, None
    T, P, R = [], [], []
    for _, m in sorted(msgs, key=lambda x: stamp(x[1].header)):
        if f is None:
            K = np.array([[m.k[0], 0, m.k[2]], [0, m.k[1], m.k[3]], [0, 0, 1.0]])
            cam = CameraModel(K, R_WC, t_WC, "cam1")
            f = Ekf(cfg, [cam])
        t = stamp(m.header)
        uv = next((np.array(mk.corners, float).reshape(4, 2) for mk in m.markers if mk.id == drone), None)
        if f.initialised() and t < f.t - 1e-6:
            continue
        f.step(t, 0, uv)
        if f.initialised() and f.tracking():
            o = f.output(f.t)
            if np.all(np.isfinite(o["p"])) and np.all(np.isfinite(o["R"])):
                T.append(f.t); P.append(np.asarray(o["p"], float)); R.append(np.asarray(o["R"], float))
    return np.array(T), np.array(P), np.array(R)


def stats(e):
    e = np.asarray(e, float)
    return dict(mean=e.mean(0), std=e.std(0), rmse=np.sqrt(np.mean(e ** 2, 0)), p95=np.percentile(np.abs(e), 95, 0),
                max=np.abs(e).max(0))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--extrinsics", default=os.path.join(WS, "calibration/output/cameras_mocap.yaml"))
    ap.add_argument("--runtime-cameras", default="", help="cameras file make aruco ran with (default: <bag>/cameras_runtime.yaml)")
    ap.add_argument("--drone", type=int, default=1)
    ap.add_argument("--camera", type=int, default=1)
    ap.add_argument("--marker-size", type=float, default=0.05)
    ap.add_argument("--marker-sizes", default="")
    ap.add_argument("--mocap-topic", default="/mocap/plate/pose")
    ap.add_argument("--time-offset", type=float, default=None, help="override dt from the extrinsics file [s]")
    ap.add_argument("--out", default="")
    ap.add_argument("--ekf", nargs="*", default=[], metavar="KEY=VALUE",
                    help="EkfConfig overrides for ekf_replay, e.g. --ekf r_px_x=2.0 adaptive_q=false")
    ap.add_argument("--no-replay", action="store_true", help="skip ekf_replay")
    a = ap.parse_args(argv)

    if not os.path.isfile(a.extrinsics):
        sys.exit("ERROR: no extrinsics file %s - run make mocap_extrinsics first" % a.extrinsics)
    ex = load_extrinsics(a.extrinsics)
    dt = ex["dt"] if a.time_offset is None else a.time_offset
    size = pick_marker_size(a.marker_size, a.marker_sizes, a.drone)
    bagdir = a.bag if os.path.isdir(a.bag) else os.path.dirname(a.bag)
    runtime = a.runtime_cameras or os.path.join(bagdir, "cameras_runtime.yaml")
    if not os.path.isfile(runtime):
        runtime = a.extrinsics
    out = a.out or os.path.join(bagdir, "compare")
    os.makedirs(out, exist_ok=True)

    # runtime frame F -> mocap frame W:  T_WF = T_WC(mocap) * T_FC^-1
    R_FC, c_F = camera_pose_from_cameras_file(runtime, a.camera)
    R_WF = ex["R_WC"] @ R_FC.T
    t_WF = ex["t_WC"] - R_WF @ c_F
    same = np.allclose(R_WF, np.eye(3), atol=1e-9) and np.allclose(t_WF, 0, atol=1e-9)

    d = a.drone
    topics = {"odom_in": "/drone%d/odom_in" % d, "odom_filtered": "/drone%d/odom_filtered" % d}
    mk_topic = "/cam%d/markers" % a.camera
    data, types = read_bag(a.bag, [a.mocap_topic, mk_topic] + list(topics.values()))
    if not data.get(a.mocap_topic):
        sys.exit("ERROR: no %s in the bag" % a.mocap_topic)
    t_m, p_m, q_m = mocap_series(data[a.mocap_topic])

    series = {}
    ekf_note = None
    if data.get(mk_topic):
        t_c, _, sols, _ = marker_observations(data[mk_topic], d, size)
        if len(t_c):
            series["pnp"] = pnp_series(t_c, sols, ex["R_WC"], ex["t_WC"])
            if not a.no_replay:
                cfg = ekf_config(size, a.ekf)
                rt = ekf_replay(data[mk_topic], d, cfg, ex["R_WC"], ex["t_WC"])
                if len(rt[0]):
                    series["ekf_replay"] = rt
                ekf_note = "ekf_replay config: %s" % ", ".join("%s=%s" % kv for kv in sorted(
                    {k: getattr(cfg, k) for k in ("adaptive_q", "r_px_x", "sigma_acc", "sigma_angacc", "marker_size",
                                                  "estimate_corner_bias")}.items()))
                if a.ekf:
                    ekf_note += "  (overrides: %s)" % " ".join(a.ekf)
        n_frames = len(data[mk_topic])
    else:
        n_frames = 0
    for name, tp in topics.items():
        if data.get(tp):
            t, p, R = odom_series(data[tp])
            series[name] = (t, p @ R_WF.T + t_WF, R_WF[None] @ R)

    meta_cf = ""
    meta_path = os.path.join(bagdir, "meta.yaml")
    if os.path.isfile(meta_path):
        import yaml
        meta_cf = (yaml.safe_load(open(meta_path)) or {}).get("cameras_file") or ""
    live_note = None
    if "odom_filtered" in series and meta_cf and os.path.basename(meta_cf) != os.path.basename(a.extrinsics):
        live_note = ("NOTE: make aruco ran with %s, not the mocap extrinsics: odom_filtered (live EKF) ran in that frame, so "
                     "its numbers are NOT meaningful if that frame is not z-up like the mocap. Use ekf_replay, or record "
                     "again with CAMERAS_FILE=%s" % (os.path.basename(meta_cf), a.extrinsics))
    lines = ["bag %s" % a.bag, "extrinsics %s (dt %+.1f ms)" % (a.extrinsics, dt * 1e3),
             "runtime cameras %s%s" % (runtime, " (= extrinsics, no conversion)" if same else " -> converted to the mocap frame"),
             "drone %d, marker %.1f mm; camera frames %d; mocap %d poses (%.0f Hz)"
             % (d, size * 1e3, n_frames, len(t_m), (len(t_m) - 1) / max(t_m[-1] - t_m[0], 1e-9))]
    lines += [x for x in (ekf_note, live_note) if x] + [""]
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        plt = None

    t0 = t_m[0]
    for name, (t, p, R) in series.items():
        pB, RB, ok = interp_poses(t_m, p_m, q_m, t + dt, 0.05)
        R_true, p_true = body_to_drone(RB, pB, ex["R_BM"], ex["t_BM"])
        if ok.sum() < 10:
            lines.append("%-14s no overlap with the mocap" % name)
            continue
        t, p, R, p_true, R_true = t[ok], p[ok], R[ok], p_true[ok], R_true[ok]
        rpy, rpy_true = np.degrees(rpy_from_R(R)), np.degrees(rpy_from_R(R_true))
        ep = p - p_true
        er = np.degrees(wrap(np.radians(rpy - rpy_true)))
        ang = np.degrees(np.linalg.norm(log_so3(np.transpose(R_true, (0, 2, 1)) @ R), axis=1))
        sp, sr = stats(ep), stats(er)
        e3 = np.linalg.norm(ep, axis=1)
        # extra lag of this source against the mocap (positive = aruco is late)
        lags = np.arange(-0.15, 0.30001, 0.0025)
        lag_c = []
        for L in lags:
            pb, rb, okl = interp_poses(t_m, p_m, q_m, t - L + dt, 0.05)
            pb = body_to_drone(rb, pb, ex["R_BM"], ex["t_BM"])[1]
            lag_c.append(np.sqrt(np.mean(np.sum((p[okl] - pb[okl]) ** 2, axis=1))) if okl.sum() > 10 else np.inf)
        lag = lags[int(np.argmin(lag_c))]
        dur = t[-1] - t[0]
        lines += ["== %s  (%d samples, %.1f Hz over %.1f s)" % (name, len(t), len(t) / max(dur, 1e-9), dur),
                  "   position [mm]        x       y       z      3D",
                  "     mean (bias)  %7.1f %7.1f %7.1f" % tuple(1e3 * sp["mean"]),
                  "     std          %7.1f %7.1f %7.1f" % tuple(1e3 * sp["std"]),
                  "     RMSE         %7.1f %7.1f %7.1f %7.1f" % (tuple(1e3 * sp["rmse"]) + (1e3 * np.sqrt(np.mean(e3 ** 2)),)),
                  "     p95 |e|      %7.1f %7.1f %7.1f %7.1f" % (tuple(1e3 * sp["p95"]) + (1e3 * np.percentile(e3, 95),)),
                  "     max |e|      %7.1f %7.1f %7.1f %7.1f" % (tuple(1e3 * sp["max"]) + (1e3 * e3.max(),)),
                  "   attitude [deg]    roll   pitch     yaw   total",
                  "     mean (bias)  %7.2f %7.2f %7.2f" % tuple(sr["mean"]),
                  "     std          %7.2f %7.2f %7.2f" % tuple(sr["std"]),
                  "     RMSE         %7.2f %7.2f %7.2f %7.2f" % (tuple(sr["rmse"]) + (np.sqrt(np.mean(ang ** 2)),)),
                  "     p95 |e|      %7.2f %7.2f %7.2f %7.2f" % (tuple(sr["p95"]) + (np.percentile(ang, 95),)),
                  "   lag vs mocap   %+.0f ms (position RMSE %.1f mm if removed)" % (lag * 1e3, 1e3 * np.min(lag_c)), ""]
        hdr = ("t,aruco_x,aruco_y,aruco_z,aruco_roll,aruco_pitch,aruco_yaw,mocap_x,mocap_y,mocap_z,mocap_roll,mocap_pitch,"
               "mocap_yaw,err_x,err_y,err_z,err_roll,err_pitch,err_yaw")
        np.savetxt(os.path.join(out, name + ".csv"), np.column_stack([t, p, rpy, p_true, rpy_true, ep, er]),
                   delimiter=",", header=hdr, comments="", fmt="%.6f")
        if plt is not None:
            tt = t - t0
            fig, ax = plt.subplots(3, 2, figsize=(13, 8), sharex=True, constrained_layout=True)
            for k, c in enumerate("xyz"):
                ax[k, 0].plot(tt, p_true[:, k], "k-", lw=1, label="mocap")
                ax[k, 0].plot(tt, p[:, k], ".", ms=2, label=name)
                ax[k, 0].set_ylabel(c + " [m]")
            for k, c in enumerate(("roll", "pitch", "yaw")):
                ax[k, 1].plot(tt, rpy_true[:, k], "k-", lw=1, label="mocap")
                ax[k, 1].plot(tt, rpy[:, k], ".", ms=2, label=name)
                ax[k, 1].set_ylabel(c + " [deg]")
            ax[0, 0].legend(); ax[2, 0].set_xlabel("s"); ax[2, 1].set_xlabel("s")
            fig.suptitle("%s vs mocap (mocap frame)" % name)
            fig.savefig(os.path.join(out, name + "_trajectory.png"), dpi=110); plt.close(fig)
            fig, ax = plt.subplots(1, 3, figsize=(14, 4), constrained_layout=True)
            for k, c in enumerate("xyz"):
                ax[0].hist(1e3 * ep[:, k], bins=60, alpha=0.5, label=c)
            ax[0].set(title="position error", xlabel="mm"); ax[0].legend()
            for k, c in enumerate(("roll", "pitch", "yaw")):
                ax[1].hist(er[:, k], bins=60, alpha=0.5, label=c)
            ax[1].set(title="attitude error", xlabel="deg"); ax[1].legend()
            sc = ax[2].scatter(p_true[:, 0], p_true[:, 1], c=1e3 * e3, s=4, vmax=np.percentile(1e3 * e3, 95))
            ax[2].plot(*ex["t_WC"][:2], "r*", ms=12); ax[2].set_aspect("equal")
            ax[2].set(title="3D error over the floor [mm]", xlabel="x [m]", ylabel="y [m]"); fig.colorbar(sc, ax=ax[2])
            fig.savefig(os.path.join(out, name + "_errors.png"), dpi=110); plt.close(fig)

    if not series:
        lines.append("nothing to compare: no %s and no /drone%d/odom_* in the bag" % (mk_topic, d))
    report = "\n".join(lines)
    print(report)
    with open(os.path.join(out, "report.txt"), "w") as f:
        f.write(report + "\n")
    print("wrote %s/ (report.txt, <source>.csv%s)" % (out, ", plots" if plt else ""))


if __name__ == "__main__":
    main()
