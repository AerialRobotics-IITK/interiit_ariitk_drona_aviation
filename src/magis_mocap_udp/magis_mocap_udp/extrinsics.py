"""Camera extrinsics in the mocap frame, from one bag in which an ArUco plate (with mocap balls) was moved under the camera.

  ros2 run magis_mocap_udp mocap_extrinsics BAG [--drone 1] [--marker-size 0.05] [--base-cameras FILE] [--out FILE]
  (make mocap_extrinsics BAG=...)

The bag needs /real/mocap/aruco_marker1/pose (mocap_udp_receiver) and /real/camera/markers (make aruco). Per camera frame that saw the marker:
PnP gives the marker in the camera, the mocap gives the rigid body in the world; solve
    T_WC * T_CM(i) = T_WB(i) * T_BM
for T_WC (camera in mocap) and T_BM (marker centre/axes on the rigid body), after finding the time offset between the
two streams. Writes a normal cameras file (magis_fusion with that cameras file then estimates in the mocap frame)
with an extra `mocap:` section (time offset, T_BM, residuals), plus a text report and a residual plot.
"""
import argparse
import datetime
import os
import sys

import numpy as np
import yaml

from .common import marker_observations, mocap_series, pick_marker_size, read_bag
from .se3 import R_to_quat, interp_poses, log_so3, refine_reprojection, rpy_from_R, solve_hand_eye, umeyama

WS = os.environ.get("MAGIS_WS", os.getcwd())


def default_base():
    for p in (os.path.join(WS, "calibration/output/cameras_calibrated.yaml"),
              os.path.join(WS, "src/magis_aruco/config/cameras_real.yaml")):
        if os.path.isfile(p):
            return p
    return ""


def best_time_offset(t_cam, pC, t_m, p_m, q_m, lo=-0.5, hi=0.5, max_gap=0.05):
    """Time offset dt (mocap stamp = camera stamp + dt) that makes the two trajectories most rigidly alike."""
    def cost(dt):
        pW, _, ok = interp_poses(t_m, p_m, q_m, t_cam + dt, max_gap)
        if ok.sum() < 30:
            return np.inf, 0
        R, t = umeyama(pC[ok], pW[ok])
        e = np.linalg.norm(pC[ok] @ R.T + t - pW[ok], axis=1)
        e = np.sort(e)[: max(int(0.9 * len(e)), 1)]           # trimmed: ignore the worst 10 %
        return float(np.sqrt(np.mean(e ** 2))), int(ok.sum())
    grid = np.arange(lo, hi + 1e-9, 0.005)
    costs = [cost(d)[0] for d in grid]
    d0 = grid[int(np.argmin(costs))]
    fine = np.arange(d0 - 0.006, d0 + 0.006 + 1e-9, 0.0005)
    fc = [cost(d)[0] for d in fine]
    return float(fine[int(np.argmin(fc))]), float(np.min(fc)), (grid, np.array(costs))


def calibrate(t_c, uv, sols, K, size, t_m, p_m, q_m, prior=(0, 0, 0), pivot_sigma=0.03, max_speed=0.6, dt=None, log=print):
    """The whole fit: time offset, hand-eye solve on PnP poses, IPPE flip resolution, dt refinement with the full model,
    then the final refinement on the corner reprojection error.
    Returns (res, dt, idx used, pW, RW, search curve or None); res has R_WC, t_WC, R_BM, t_BM, sigma, reproj_px, inliers,
    res_pos (N,3) and res_rot_deg (N,) (PnP pose vs mocap, for the report)."""
    prior = np.asarray(prior, float)
    curve = None
    if dt is None:
        pC0 = np.array([min(s, key=lambda x: x[2])[1] for s in sols])
        dt, rms_t, curve = best_time_offset(t_c, pC0, t_m, p_m, q_m)
        log("  time offset, coarse (position only): %+.1f ms  (%.1f mm)%s" % (
            dt * 1e3, rms_t * 1e3, "  WARNING: at the search edge - clocks not synchronised? (receiver stamp:=auto)"
            if abs(dt) > 0.49 else ""))
        refine = True
    else:
        refine = False

    def frames(dt):
        pW, RW, ok = interp_poses(t_m, p_m, q_m, t_c + dt, 0.05)
        pW2, _, ok2 = interp_poses(t_m, p_m, q_m, t_c + dt + 0.02, 0.05)
        speed = np.linalg.norm(pW2 - pW, axis=1) / 0.02
        use = ok & ok2 & (speed <= max_speed)
        return np.nonzero(use)[0], pW[use], RW[use], ok & ok2, speed

    idx, pW, RW, okm, speed = frames(dt)
    log("  frames used: %d of %d (no mocap: %d, faster than %.1f m/s: %d)"
        % (len(idx), len(t_c), (~okm).sum(), max_speed, (okm & (speed > max_speed)).sum()))
    if len(idx) < 50:
        raise RuntimeError("too few frames with both camera and mocap (%d)" % len(idx))

    def stack(choice, idx):
        return (np.array([sols[i][c][1] for c, i in zip(choice, idx)]), np.array([sols[i][c][0] for c, i in zip(choice, idx)]))

    def resolve(res, idx, RW):
        """IPPE ambiguity: per frame, the PnP solution whose rotation agrees with the current fit."""
        pred = res["R_WC"].T[None] @ RW @ res["R_BM"][None]
        return [int(np.argmin([np.linalg.norm(log_so3(pred[k].T @ s[0])) for s in sols[i]])) for k, i in enumerate(idx)]

    choice = [int(np.argmin([s[2] for s in sols[i]])) for i in idx]
    pC, RC = stack(choice, idx)
    res = solve_hand_eye(pC, RC, pW, RW, tX_prior=prior, tX_sigma=pivot_sigma)
    for rnd in range(3):
        if refine:
            # dt with the full model (the coarse search ignores where the marker sits on the body)
            def cost(d):
                ii, pw, rw, _, _ = frames(d)
                pc, _ = stack(resolve(res, ii, rw), ii)
                e = np.linalg.norm(pc @ res["R_WC"].T + res["t_WC"] - (pw + np.einsum("nij,j->ni", rw, res["t_BM"])), axis=1)
                return np.mean(np.sort(e)[: int(0.9 * len(e))] ** 2)
            grid = dt + np.arange(-0.008, 0.008 + 1e-9, 0.0005)
            dt = float(grid[int(np.argmin([cost(d) for d in grid]))])
            idx, pW, RW, _, _ = frames(dt)
        choice = resolve(res, idx, RW)
        pC, RC = stack(choice, idx)
        res = solve_hand_eye(pC, RC, pW, RW, tX_prior=prior, tX_sigma=pivot_sigma,
                             init=(res["R_WC"], res["t_WC"], res["R_BM"], res["t_BM"]))
    log("  time offset, final: dt = %+.1f ms" % (dt * 1e3))
    ref = refine_reprojection(uv[idx], K, size, pW, RW, (res["R_WC"], res["t_WC"], res["R_BM"], res["t_BM"]),
                              tX_prior=prior, tX_sigma=pivot_sigma)
    pC, RC = stack(resolve(ref, idx, RW), idx)
    ref["res_pos"] = pC @ ref["R_WC"].T + ref["t_WC"] - (pW + np.einsum("nij,j->ni", RW, ref["t_BM"]))
    ref["res_rot_deg"] = np.degrees(np.linalg.norm(
        log_so3(ref["R_BM"].T[None] @ np.transpose(RW, (0, 2, 1)) @ ref["R_WC"][None] @ RC), axis=1))
    return ref, dt, idx, pW, RW, curve


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--drone", type=int, default=1, help="marker id on the plate (= drone number), default 1")
    ap.add_argument("--marker-size", type=float, default=0.05, help="printed marker side [m] (black square)")
    ap.add_argument("--marker-sizes", default="", help="per-drone sizes [m] like make mocap_extrinsics MARKER_MM (comma list); wins")
    ap.add_argument("--camera", type=int, default=1)
    ap.add_argument("--markers-topic", default="",
                    help="camera marker detections (default /real/camera/markers, camera 2: /real/camera2/markers; old bags: /cam1/markers)")
    ap.add_argument("--mocap-topic", default="/real/mocap/aruco_marker1/pose",
                    help="mocap body carrying the ArUco plate (old bags: /mocap/plate/pose)")
    ap.add_argument("--base-cameras", default=default_base(), help="cameras file whose intrinsics / marker section are kept")
    ap.add_argument("--out", default=os.path.join(WS, "calibration/output/cameras_mocap.yaml"))
    ap.add_argument("--pivot", default="0,0,0", help="expected marker centre in the rigid body frame [m] (0,0,0 = pivot set on "
                    "the marker centre); refined by the fit")
    ap.add_argument("--pivot-sigma", type=float, default=0.03, help="how sure you are of --pivot [m] (1 sigma)")
    ap.add_argument("--max-speed", type=float, default=0.6, help="drop frames where the plate moves faster [m/s] (blur)")
    ap.add_argument("--time-offset", type=float, default=None, help="skip the search and use this dt [s]")
    a = ap.parse_args(argv)

    size = pick_marker_size(a.marker_size, a.marker_sizes, a.drone)
    mk_topic = a.markers_topic or ("/real/camera/markers" if a.camera == 1 else "/real/camera%d/markers" % a.camera)
    print("bag %s\n  marker id %d, size %.1f mm, %s + %s" % (a.bag, a.drone, size * 1e3, mk_topic, a.mocap_topic))
    data, types = read_bag(a.bag, [a.mocap_topic, mk_topic])
    for t in (a.mocap_topic, mk_topic):
        if not data.get(t):
            sys.exit("ERROR: no %s in the bag (topics: %s)" % (t, ", ".join(sorted(types))))
    t_m, p_m, q_m = mocap_series(data[a.mocap_topic])
    t_c, uv, sols, K = marker_observations(data[mk_topic], a.drone, size)
    print("  mocap: %d poses, %.0f Hz, %.1f s;  camera: %d detections of marker %d"
          % (len(t_m), (len(t_m) - 1) / max(t_m[-1] - t_m[0], 1e-9), t_m[-1] - t_m[0], len(t_c), a.drone))
    if len(t_c) < 50:
        sys.exit("ERROR: only %d detections of marker %d: wrong --drone / marker id, or the camera never saw it" % (len(t_c), a.drone))

    prior = [float(v) for v in a.pivot.split(",")]
    try:
        res, dt, idx, pW, RW, curve = calibrate(t_c, uv, sols, K, size, t_m, p_m, q_m, prior, a.pivot_sigma, a.max_speed, a.time_offset)
    except RuntimeError as ex:
        sys.exit("ERROR: %s" % ex)

    e = np.linalg.norm(res["res_pos"], axis=1)
    inl = res["inliers"]
    px = res["reproj_px"]
    rmse = np.sqrt(np.mean(e[inl] ** 2))
    R_WC, t_WC = res["R_WC"], res["t_WC"]
    axis = R_WC[:, 2]
    tilt = np.degrees(np.arccos(np.clip(-axis[2], -1, 1)))
    spread = pW.max(0) - pW.min(0)
    ang = np.degrees(np.linalg.norm(log_so3(np.transpose(RW, (0, 2, 1)) @ RW[len(RW) // 2][None]), axis=1))

    lines = [
        "camera %d in the mocap frame  (%s)" % (a.camera, datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S")),
        "  position          %s m    (1-sigma %s mm)" % (np.round(t_WC, 4).tolist(), np.round(res["sigma"]["t_WC_mm"], 1).tolist()),
        "  optical axis      %s  (%.2f deg from straight down)" % (np.round(axis, 4).tolist(), tilt),
        "  rotation 1-sigma  %s deg" % np.round(res["sigma"]["rot_WC_deg"], 3).tolist(),
        "marker on the rigid body (T_BM)",
        "  centre            %s mm  (1-sigma %s)" % (np.round(1e3 * res["t_BM"], 1).tolist(), np.round(res["sigma"]["t_BM_mm"], 1).tolist()),
        "  rpy               %s deg" % np.round(np.degrees(rpy_from_R(res["R_BM"])), 2).tolist(),
        "fit",
        "  time offset dt    %+.1f ms (mocap stamp = camera stamp + dt)" % (dt * 1e3),
        "  frames            %d used, %d inliers (%.1f %%)" % (len(e), inl.sum(), 100.0 * inl.mean()),
        "  position residual RMSE %.1f mm, median %.1f mm, p95 %.1f mm   per axis RMSE (mocap x y z) %s mm"
        % (rmse * 1e3, np.median(e) * 1e3, np.percentile(e, 95) * 1e3,
           np.round(1e3 * np.sqrt(np.mean(res["res_pos"][inl] ** 2, axis=0)), 1).tolist()),
        "  corner reprojection RMS %.2f px (median frame %.2f px, p95 %.2f px)  <- the quantity that is minimised"
        % (np.sqrt(np.mean(px[inl] ** 2)), np.median(px), np.percentile(px, 95)),
        "  (PnP depth of a small marker is noisy: the position residual below is dominated by it, not by the extrinsics)",
        "  rotation residual median %.2f deg, p95 %.2f deg" % (np.median(res["res_rot_deg"]), np.percentile(res["res_rot_deg"], 95)),
        "  coverage          plate moved %s m (x y z), turned up to %.0f deg" % (np.round(spread, 2).tolist(), ang.max()),
    ]
    warn = []
    if min(spread[0], spread[1]) < 0.5:
        warn.append("plate covered < 0.5 m in x or y: move it over the whole camera footprint")
    if spread[2] < 0.2:
        warn.append("plate height varied < 0.2 m: also lift it (0 .. 1.5 m) - separates camera height from scale errors")
    if ang.max() < 30:
        warn.append("plate barely rotated (< 30 deg): T_BM centre leans on --pivot; yaw / tilt it during the recording")
    if np.median(px) > 1.5:
        warn.append("median reprojection > 1.5 px: check the marker size, the intrinsics, and that the mocap body is this plate")
    if np.any(res["sigma"]["t_WC_mm"] > 5):
        warn.append("camera position uncertain (> 5 mm 1-sigma): record longer / cover more")
    for w in warn:
        lines.append("WARNING: " + w)
    report = "\n".join(lines)
    print(report)

    # ---- write the cameras file (a normal cameras_*.yaml + a mocap section)
    doc = {}
    if a.base_cameras and os.path.isfile(a.base_cameras):
        with open(a.base_cameras) as f:
            doc = yaml.safe_load(f) or {}
    cams = doc.get("cameras") or [{"index": a.camera, "name": "cam%d" % a.camera}]
    cam = next((c for c in cams if int(c.get("index", 1)) == a.camera), cams[0])
    for k in ("yaw_deg", "pitch_deg", "forward", "up_hint", "nadir_tilt_deg", "tilt_toward"):
        cam.pop(k, None)
    cam["position"] = [float(v) for v in t_WC]
    cam["R_wc"] = [float(v) for v in R_WC.ravel()]
    if "intrinsics" not in doc and "intrinsics" not in cam and "intrinsics_file" not in cam:
        cam["intrinsics"] = {"fx": float(K[0, 0]), "fy": float(K[1, 1]), "cx": float(K[0, 2]), "cy": float(K[1, 2]),
                             "width": 1920, "height": 1080}
    doc["cameras"] = [cam]
    doc.pop("calibration", None)
    doc["mocap"] = {
        "frame": "mocap",
        "tool": "magis_mocap_udp/mocap_extrinsics",
        "date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "bag": os.path.abspath(a.bag),
        "base_cameras_file": a.base_cameras,
        "marker_id": a.drone, "marker_size_m": size,
        "time_offset_s": float(dt),
        "body_to_marker": {"t": [float(v) for v in res["t_BM"]], "q_xyzw": [float(v) for v in R_to_quat(res["R_BM"])]},
        "rmse_mm": float(rmse * 1e3), "reprojection_px": float(np.sqrt(np.mean(px[inl] ** 2))), "frames": int(len(e)), "inlier_frac": float(inl.mean()),
        "sigma_position_mm": [float(v) for v in res["sigma"]["t_WC_mm"]],
        "warnings": warn,
    }
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("# camera pose in the MOCAP frame, written by mocap_extrinsics. Use: magis_fusion cameras_file:=%s\n"
                "# (/droneK/ekf2/px4/odom is then in the mocap frame and matches the mocap /real/mocap/aruco_marker1/pose moved by T_BM)\n" % a.out)
        yaml.safe_dump(doc, f, sort_keys=False)
    stem = os.path.splitext(a.out)[0]
    with open(stem + "_report.txt", "w") as f:
        f.write(report + "\n")
    print("wrote %s\n      %s_report.txt" % (a.out, stem))

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
        tt = t_c[idx] - t_c[idx][0]
        for k, c in enumerate("xyz"):
            ax[0, 0].plot(tt, 1e3 * res["res_pos"][:, k], ".", ms=2, label=c)
        ax[0, 0].set(title="position residual (mocap axes)", xlabel="s", ylabel="mm"); ax[0, 0].legend()
        ax[0, 1].plot(tt, res["res_rot_deg"], ".", ms=2); ax[0, 1].set(title="rotation residual", xlabel="s", ylabel="deg")
        sc = ax[1, 0].scatter(pW[:, 0], pW[:, 1], c=1e3 * e, s=4, cmap="viridis", vmax=np.percentile(1e3 * e, 95))
        ax[1, 0].plot(*t_WC[:2], "r*", ms=12, label="camera"); ax[1, 0].set_aspect("equal"); ax[1, 0].legend()
        ax[1, 0].set(title="coverage (colour = residual mm)", xlabel="x [m]", ylabel="y [m]"); fig.colorbar(sc, ax=ax[1, 0])
        if curve is not None:
            grid, costs = curve
            ax[1, 1].plot(1e3 * grid, 1e3 * costs); ax[1, 1].axvline(1e3 * dt, color="r")
            ax[1, 1].set(title="time-offset search", xlabel="dt [ms]", ylabel="position RMSE [mm]")
        fig.savefig(stem + "_residuals.png", dpi=110)
        print("      %s_residuals.png" % stem)
    except Exception as ex:          # plotting is optional
        print("(no plot: %s)" % ex)


if __name__ == "__main__":
    main()
