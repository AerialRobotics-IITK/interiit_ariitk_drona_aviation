"""Camera extrinsics in the mocap frame, from one bag in which drone 1 (ArUco marker 1 on it) was moved under the camera.

  ros2 run magis_mocap_udp mocap_extrinsics BAG [--detection-cameras FILE] [--base-cameras FILE] [--out FILE]
  (make mocap_extrinsics RUN=calib_...)

The calibration always uses ArUco marker 1, by default with the mocap body drone1 (for a plate: --mocap-topic
/real/mocap/charuco/pose). Exactly two inputs, both recorded by `make record`:
  /real/mocap/drone1/pose                 the mocap pose of drone 1 in the mocap frame             (mocap_udp_receiver)
  /raw_aruco_detection/drone1/odom        the raw detection of marker 1: its POSE part only         (raw_pose_node, started by make aruco)
The detection pose is the drone base_link in the world frame of the camera pose file that make aruco used. The tool converts it back to
the camera frame with that same file (the run's cameras_runtime.yaml saved by make record, else the nominal cameras_real.yaml that
make aruco uses without a file; or --detection-cameras FILE). Then, per frame:
the detection gives the marker in the camera, the mocap gives the rigid body in the world; solve
    T_WC * T_CM(i) = T_WB(i) * T_BM
for T_WC (camera in mocap) and T_BM (marker centre/axes on the rigid body), after finding the time offset between the
two streams. Writes a normal cameras file (ekf_fusion with that cameras file then estimates in the mocap frame)
with an extra `mocap:` section (time offset, T_BM, residuals), plus a text report and a residual plot.
The marker size must be the one make aruco used (the profile's marker_cm / MARKER_CM): the PnP is done there. If a recording was made
with the wrong size, give the real printed size with --marker-size (m): the detection translations are rescaled by real / used
(`used` = the marker_size of the run's meta.yaml, or --detection-marker-size).
"""
import argparse
import datetime
import os
import sys

import numpy as np
import yaml

from .common import mocap_series, odom_observations, read_bag
from .se3 import R_to_quat, interp_poses, log_so3, refine_reprojection, rpy_from_R, solve_hand_eye, umeyama

WS = os.environ.get("MAGIS_WS", os.getcwd())


def default_base():
    for p in (os.path.join(WS, "config/localization/calibration/cameras_calibrated.yaml"),
              os.path.join(WS, "config/localization/aruco_detection/cameras_real.yaml")):
        if os.path.isfile(p):
            return p
    return ""


def default_detection_cameras(bag):
    """The camera pose file in whose world frame /raw_aruco_detection/... was published: the run's cameras_runtime.yaml (make record
    copies the file make aruco used), else the nominal one that make aruco uses when the profile has no camera pose file yet."""
    run = os.path.dirname(os.path.abspath(bag.rstrip("/")))
    for p in (os.path.join(run, "cameras_runtime.yaml"), os.path.join(WS, "config/localization/aruco_detection/cameras_real.yaml")):
        if os.path.isfile(p):
            return p
    return ""


def run_marker_size(bag):
    """The marker size [m] make aruco used for this recording: marker_size of the run's meta.yaml (written by make record), else 0.06."""
    meta = os.path.join(os.path.dirname(os.path.abspath(bag.rstrip("/"))), "meta.yaml")
    try:
        with open(meta) as f:
            return float((yaml.safe_load(f) or {}).get("marker_size", 0.06))
    except (IOError, OSError, ValueError):
        return 0.06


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


# The PnP pose of a small marker is accurate sideways (pixel level) and noisy in depth, and the depth noise grows with the range squared.
# The pose-only fit therefore weighs the residual per CAMERA axis instead of equally in all directions.
LAT_SIGMA = 0.004        # m, sideways noise of a marker pose at 2 m
DEPTH_SIGMA = 0.030      # m, depth noise at 2 m
SIGMA_POS = 0.005        # m, the unit of the solver's position residual (se3.solve_hand_eye)


def camera_axis_weights(pC):
    """(N,3) weights of the camera-frame position residual (x right, y down, z forward = depth), from the marker position pC (N,3)."""
    z = np.maximum(pC[:, 2], 0.3)
    s_lat = LAT_SIGMA * (z / 2.0)
    s_dep = DEPTH_SIGMA * (z / 2.0) ** 2
    return SIGMA_POS * np.stack([1.0 / s_lat, 1.0 / s_lat, 1.0 / s_dep], axis=1)


def calibrate_poses(t_c, sols, t_m, p_m, q_m, prior=(0, 0, 0), pivot_sigma=0.03, max_speed=0.6, dt=None, log=print,
                    max_view_deg=60.0, rot_floor_deg=12.0):
    """Extrinsics from POSES only (the raw detection of marker 1 in the camera, sols[i] = [(R_CM, t_CM, 0)], and the mocap pose):
      1. frames where the marker is seen edge-on (its normal more than `max_view_deg` from the line of sight) are dropped: the PnP is junk there;
      2. dt: a coarse search on the positions, then a search with the full weighted model (wide first, narrow after);
      3. the hand-eye fit with a per-camera-axis residual weight (sideways accurate, depth loose);
      4. frames whose rotation disagrees with the fit by more than max(rot_floor_deg, 2.5 x median) are dropped (flipped PnP
         solutions, the two-solution ambiguity of a small marker) and the fit is repeated, up to 4 rounds.
    Returns (res, dt, idx used, pW, RW, search curve or None) like calibrate()."""
    prior = np.asarray(prior, float)
    RC_all = np.array([s[0][0] for s in sols])
    pC_all = np.array([s[0][1] for s in sols])
    rng = np.maximum(np.linalg.norm(pC_all, axis=1), 1e-6)
    view = np.degrees(np.arccos(np.clip(-np.einsum("ni,ni->n", RC_all[:, :, 2], pC_all) / rng, -1, 1)))
    alive = view <= max_view_deg
    log("  detections %d; %d seen edge-on (marker normal > %.0f deg from the line of sight) are dropped" % (
        len(t_c), (~alive).sum(), max_view_deg))
    curve = None
    refine = dt is None
    if refine:
        dt, rms_t, curve = best_time_offset(t_c[alive], pC_all[alive], t_m, p_m, q_m)
        log("  time offset, coarse (position only): %+.1f ms  (%.1f mm)%s" % (
            dt * 1e3, rms_t * 1e3, "  WARNING: at the search edge - clocks not synchronised? (receiver stamp:=auto)" if abs(dt) > 0.49 else ""))

    def frames(d):
        pW, RW, ok = interp_poses(t_m, p_m, q_m, t_c + d, 0.05)
        pW2, _, ok2 = interp_poses(t_m, p_m, q_m, t_c + d + 0.02, 0.05)
        speed = np.linalg.norm(pW2 - pW, axis=1) / 0.02
        use = ok & ok2 & (speed <= max_speed) & alive
        return np.nonzero(use)[0], pW[use], RW[use], ok & ok2, speed

    def fit(idx, pW, RW, init=None):
        return solve_hand_eye(pC_all[idx], RC_all[idx], pW, RW, tX_prior=prior, tX_sigma=pivot_sigma, init=init,
                              Wc=camera_axis_weights(pC_all[idx]))

    idx, pW, RW, okm, speed = frames(dt)
    log("  frames used: %d of %d (no mocap: %d, faster than %.1f m/s: %d)" % (
        len(idx), len(t_c), (~okm).sum(), max_speed, (okm & (speed > max_speed) & alive).sum()))
    if len(idx) < 50:
        raise RuntimeError("too few frames with both camera and mocap (%d)" % len(idx))
    res = fit(idx, pW, RW)
    dropped, thr = 0, rot_floor_deg
    for rnd in range(4):
        if refine:
            def cost(d):
                ii, pw, rw, _, _ = frames(d)
                if len(ii) < 50:
                    return np.inf
                pc = pC_all[ii]
                e = (pc @ res["R_WC"].T + res["t_WC"] - (pw + np.einsum("nij,j->ni", rw, res["t_BM"]))) @ res["R_WC"]
                e = np.sort(np.linalg.norm(e * camera_axis_weights(pc), axis=1))
                return np.mean(e[: int(0.9 * len(e))] ** 2)
            span, step = (0.06, 0.002) if rnd == 0 else (0.01, 0.0005)
            grid = dt + np.arange(-span, span + 1e-9, step)
            dt = float(grid[int(np.argmin([cost(d) for d in grid]))])
            idx, pW, RW, _, _ = frames(dt)
        res = fit(idx, pW, RW, (res["R_WC"], res["t_WC"], res["R_BM"], res["t_BM"]))
        rot = res["res_rot_deg"]
        thr = max(rot_floor_deg, 2.5 * np.median(rot))
        bad = rot > thr
        if not bad.any():
            break
        dropped += int(bad.sum())
        alive[idx[bad]] = False
        idx, pW, RW, _, _ = frames(dt)
        res = fit(idx, pW, RW, (res["R_WC"], res["t_WC"], res["R_BM"], res["t_BM"]))
    log("  time offset, final: dt = %+.1f ms;  %d frames with a flipped / noisy rotation dropped (> %.0f deg off the fit)" % (
        dt * 1e3, dropped, thr))
    return res, dt, idx, pW, RW, curve


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--mocap-topic", default="/real/mocap/drone1/pose",
                    help="mocap pose of the body that carries marker 1 (default: drone 1; a plate: /real/mocap/charuco/pose)")
    ap.add_argument("--detection-topic", default="/raw_aruco_detection/drone1/odom",
                    help="raw detection of marker 1 (only its pose is used)")
    ap.add_argument("--detection-cameras", default="",
                    help="the camera pose file make aruco used while recording (default: <run>/cameras_runtime.yaml, else cameras_real.yaml)")
    ap.add_argument("--marker-size", type=float, default=0.0,
                    help="REAL printed black square [m]; default 0 = the size make aruco used (no rescaling)")
    ap.add_argument("--detection-marker-size", type=float, default=0.0,
                    help="the size make aruco used [m]; default: marker_size of <run>/meta.yaml, else 0.06")
    ap.add_argument("--camera", type=int, default=1)
    ap.add_argument("--base-cameras", default=default_base(), help="cameras file whose intrinsics / marker section are kept")
    ap.add_argument("--out", default=os.path.join(WS, "config/localization/calibration/cameras_mocap.yaml"))
    ap.add_argument("--pivot", default="0,0,0", help="expected marker centre in the rigid body frame [m] (0,0,0 = pivot set on "
                    "the marker centre); refined by the fit")
    ap.add_argument("--pivot-sigma", type=float, default=0.03, help="how sure you are of --pivot [m] (1 sigma)")
    ap.add_argument("--max-speed", type=float, default=0.6, help="drop frames where the plate moves faster [m/s] (blur)")
    ap.add_argument("--time-offset", type=float, default=None, help="skip the search and use this dt [s]")
    a = ap.parse_args(argv)
    a.drone = 1                                                  # the calibration always uses marker 1

    det_cams = a.detection_cameras or default_detection_cameras(a.bag)
    if not det_cams or not os.path.isfile(os.path.expanduser(det_cams)):
        sys.exit("ERROR: no camera pose file for the detection frame: pass --detection-cameras FILE (the one make aruco used)")
    from aruco_detection.geometry import load_cameras
    cam0 = next((c for c in load_cameras(os.path.expanduser(det_cams))["cameras"] if c["index"] == a.camera), None)
    if cam0 is None:
        sys.exit("ERROR: camera %d is not in %s" % (a.camera, det_cams))
    info_topic = "/real/camera/camera_info" if a.camera == 1 else "/real/camera%d/camera_info" % a.camera
    print("bag %s\n  marker 1: %s (pose only) + %s\n  detection frame: the camera pose of %s" % (
        a.bag, a.detection_topic, a.mocap_topic, det_cams))
    data, types = read_bag(a.bag, [a.mocap_topic, a.detection_topic, info_topic])
    for t in (a.mocap_topic, a.detection_topic):
        if not data.get(t):
            sys.exit("ERROR: no %s in the bag (topics: %s). Was make record running while make aruco and make mocap ran?"
                     % (t, ", ".join(sorted(types))))
    t_m, p_m, q_m = mocap_series(data[a.mocap_topic])
    used = a.detection_marker_size or run_marker_size(a.bag)
    scale = (a.marker_size / used) if a.marker_size > 0 else 1.0
    print("  marker size: make aruco used %.1f mm%s" % (used * 1e3, "; real %.1f mm -> the detection translations are scaled by %.4f"
                                                       % (a.marker_size * 1e3, scale) if scale != 1.0 else " (no rescaling)"))
    t_c, sols = odom_observations(data[a.detection_topic], cam0["R_wc"], cam0["c"], scale)
    K = None
    if data.get(info_topic):
        k = data[info_topic][-1][1].k
        K = np.array([[k[0], 0, k[2]], [0, k[4], k[5]], [0, 0, 1.0]])
    print("  mocap: %d poses, %.0f Hz, %.1f s;  camera: %d detections of marker %d"
          % (len(t_m), (len(t_m) - 1) / max(t_m[-1] - t_m[0], 1e-9), t_m[-1] - t_m[0], len(t_c), a.drone))
    if len(t_c) < 50:
        sys.exit("ERROR: only %d detections of marker %d: wrong marker id, or the camera never saw it" % (len(t_c), a.drone))

    prior = [float(v) for v in a.pivot.split(",")]
    try:
        res, dt, idx, pW, RW, curve = calibrate_poses(t_c, sols, t_m, p_m, q_m, prior, a.pivot_sigma, a.max_speed, a.time_offset, print)
    except RuntimeError as ex:
        sys.exit("ERROR: %s" % ex)

    e = np.linalg.norm(res["res_pos"], axis=1)
    inl = res["inliers"]
    rmse = np.sqrt(np.mean(e[inl] ** 2))
    res_cam = res["res_pos"] @ res["R_WC"]            # the residual in the CAMERA axes: x, y sideways, z = depth
    lat = np.sqrt(np.mean(res_cam[inl][:, :2] ** 2))  # sideways rmse per axis (accurate for a marker pose)
    dep = np.sqrt(np.mean(res_cam[inl][:, 2] ** 2))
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
        "  residual in the camera axes: sideways %.1f mm per axis (accurate: this is the quality of the fit), depth %.1f mm (a small marker's depth is noisy)"
        % (lat * 1e3, dep * 1e3),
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
    if lat > 0.012:
        warn.append("sideways residual > 12 mm: check the marker size, the intrinsics, the time offset, and that the mocap body is this plate")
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
    if "intrinsics" not in doc and "intrinsics" not in cam and "intrinsics_file" not in cam and K is not None:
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
        "marker_id": a.drone, "marker_size_m": float(a.marker_size or used), "detection_cameras_file": det_cams,
        "time_offset_s": float(dt),
        "body_to_marker": {"t": [float(v) for v in res["t_BM"]], "q_xyzw": [float(v) for v in R_to_quat(res["R_BM"])]},
        "rmse_mm": float(rmse * 1e3), "sideways_rmse_mm": float(lat * 1e3), "depth_rmse_mm": float(dep * 1e3), "frames": int(len(e)), "inlier_frac": float(inl.mean()),
        "sigma_position_mm": [float(v) for v in res["sigma"]["t_WC_mm"]],
        "warnings": warn,
    }
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("# camera pose in the MOCAP frame, written by mocap_extrinsics. Use: ekf_fusion cameras_file:=%s\n"
                "# (/ekf2/droneK/odom is then in the mocap frame; T_BM below = marker 1 on the body of %s)\n" % (a.out, a.mocap_topic))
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
