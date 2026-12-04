#!/usr/bin/env python3
"""Calibrate the ENVIRONMENT with a ChArUco board: where each camera is in the room (position, height, tilt, heading),
how far apart they are, how large the drone marker looks from there, and how the detector's corners are biased.

The board (generate_charuco.py, A4 by default, printed at 100 %, glued flat) lies FLAT, face up, at a measured place in the room: its centre at
(x, y) metres in the world frame (origin = centre of the floor, x along the breadth, y from cam1 to cam2, z up), its top
edge toward a heading (0 = +y, 90 = -x) and its surface z metres above the floor. Both cameras must see it. The A4 sheet is
small: raise it so it is 2 to 2.5 m from the cameras (z = 1.7 ... 2.0 m on a table / stool / pole; A1 may lie on the floor).
Use several stations (different heights, shifted left and right): more stations = a better pose, and the
test marker printed on the sheet, seen at several ranges, separates the corner bias from a scale error.

    python3 calibrate_environment.py plan                       # what the nominal cameras will see (before you print)
    python3 calibrate_environment.py capture --session room1 --station z170 --board-xy 0 0 --board-z 1.7
    python3 calibrate_environment.py capture --session room1 --station z20 --board-xy 0.3 0 --board-z 2.0
    python3 calibrate_environment.py solve   --session room1    # camera poses, report, config/localization/calibration/cameras_calibrated.yaml

`capture` grabs frames from both cameras (/dev/cam1, /dev/cam2 or --device1/--device2) with the focus locked at the value
used for the intrinsics. `solve` needs the intrinsics of both cameras (calibrate_intrinsics.py): ~/.magis/cameras/camN_c920.yaml
or output/camN_c920.yaml. The result `config/localization/calibration/cameras_calibrated.yaml` is a drop-in `cameras_file:=` for `make aruco`
(position + full rotation per camera, intrinsics, distortion); put its `marker.corner_grow_px` into the detector
(`make aruco ARGS="corner_grow_px:=0.3"`), and the measured marker size into `MARKER_CM`.
"""
import argparse
import glob
import math
import os
import sys
import time

import cv2
import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as cc  # noqa: E402

sys.path.insert(0, os.path.join(cc.REPO, "localization", "aruco_detection"))
from aruco_detection.detection import Detector  # noqa: E402
from aruco_detection.geometry import CameraModel, load_cameras, marker_corners_marker  # noqa: E402

DEFAULT_BOARD = os.path.join(cc.BOARD_DIR, "charuco_4x3_50mm_A4.yaml")
DEFAULT_CAMERAS = os.path.join(cc.REPO, "config", "localization", "aruco_detection", "cameras_real.yaml")
SESSIONS = os.path.join(cc.OUT_DIR, "sessions")


# =====================================================================================================
# Geometry helpers
# =====================================================================================================
def pose_to_camera(rvec, tvec):
    """solvePnP result (world -> camera) -> (R_wc optical->world, c camera centre in world)."""
    R_cw, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    return R_cw.T, -R_cw.T @ np.asarray(tvec, dtype=np.float64).ravel()


def camera_to_pose(R_wc, c):
    R_cw = R_wc.T
    rvec, _ = cv2.Rodrigues(R_cw)
    return rvec, (-R_cw @ c).reshape(3, 1)


def pose_covariance(world, img, K, dist, rvec, tvec, sigma):
    """6x6 covariance of (rvec, tvec) from the Gauss-Newton Jacobian, and the covariance of the camera centre (3x3)
    and of the rotation vector as small angles."""
    _, J = cv2.projectPoints(world.reshape(-1, 1, 3), rvec, tvec, K, dist)
    J = J[:, :6]
    cov = sigma ** 2 * np.linalg.inv(J.T @ J)
    # camera centre c = -R^T t as a function of the pose: propagate numerically
    x0 = np.r_[np.asarray(rvec).ravel(), np.asarray(tvec).ravel()]

    def centre(x):
        return pose_to_camera(x[:3], x[3:])[1]

    G = np.zeros((3, 6))
    for i in range(6):
        d = np.zeros(6)
        d[i] = 1e-6
        G[:, i] = (centre(x0 + d) - centre(x0 - d)) / 2e-6
    return cov, G @ cov @ G.T


def optical_axis_summary(R_wc):
    """(nadir_tilt_deg, tilt_azimuth_deg, image_right_heading_deg): angle of the optical axis from straight down, the
    compass direction (0 = +x, 90 = +y) it leans toward, and the compass direction of the image's right side."""
    f = R_wc[:, 2]
    tilt = math.degrees(math.acos(np.clip(-f[2], -1, 1)))
    az = math.degrees(math.atan2(f[1], f[0]))
    r = R_wc[:, 0]
    return tilt, az, math.degrees(math.atan2(r[1], r[0]))


def angle_between_deg(R1, R2):
    return math.degrees(math.acos(np.clip((np.trace(R1.T @ R2) - 1) / 2, -1, 1)))


# =====================================================================================================
# Stations: capture
# =====================================================================================================
def capture(args, log=print):
    board, meta = cc.load_board(args.board)
    cams = args.cameras
    station_dir = os.path.join(args.out, "sessions", args.session, args.station)
    os.makedirs(station_dir, exist_ok=True)
    devs = {1: args.device1, 2: args.device2}
    info = {"board_xy": [float(args.board_xy[0]), float(args.board_xy[1])], "board_z": float(args.board_z),
            "board_yaw_deg": float(args.board_yaw), "board_file": os.path.abspath(args.board),
            "date": time.strftime("%Y-%m-%d %H:%M:%S"), "focus_absolute": args.focus, "frames": args.frames}
    rc = 0
    t_start = time.time()      # this PC's clock: the mocap alignment (mocap_board_align.py) takes the board body's pose in this window
    for k in cams:
        dev = cc.resolve_device(k, devs.get(k))
        cap = cc.open_camera(dev, 1920, 1080, 30, "MJPG", focus=args.focus, exposure=args.exposure, gain=args.gain,
                             log=log)
        d = os.path.join(station_dir, "cam%d" % k)
        os.makedirs(d, exist_ok=True)
        for old in glob.glob(os.path.join(d, "*.png")):
            os.remove(old)
        n_ok, counts = 0, []
        for i in range(args.frames):
            frame, gray = cc.grab_gray(cap, 2)
            if frame is None:
                continue
            det = board.detect(gray)
            counts.append(0 if det is None else len(det[1]))
            cv2.imwrite(os.path.join(d, "frame_%03d.png" % i), frame)
            n_ok += det is not None
            time.sleep(0.05)
        cap.release()
        total = len(board.corner_xyz())
        log("cam%d (%s): board found in %d / %d frames, %.0f of %d corners on average" % (
            k, dev, n_ok, args.frames, float(np.mean(counts)) if counts else 0, total))
        if n_ok < max(3, args.frames // 2):
            log("  WARNING: cam%d hardly sees the board. Closer / larger board, or turn the camera toward it. "
                "Run `plan` to see what to expect." % k)
            rc = 1
    info["capture_time"] = [float(t_start), float(time.time())]     # unix s, start / end of the frames of this station
    with open(os.path.join(station_dir, "station.yaml"), "w") as f:
        yaml.safe_dump(info, f, sort_keys=False)
    log("station '%s' stored in %s" % (args.station, station_dir))
    return rc


# =====================================================================================================
# Stations: solve
# =====================================================================================================
INTRINSICS_FILE = "cam%d_c920.yaml"      # locate_roof_camera.py --jetson sets "cam%d_pole.yaml" (the Jetson pole camera's lens file)


def load_intrinsics(index, dirs, size, log):
    for d in dirs:
        p = os.path.join(os.path.expanduser(d), INTRINSICS_FILE % index)
        if os.path.isfile(p):
            K, dist, sz, extra = cc.read_intrinsics_yaml(p)
            if tuple(sz) != tuple(size):
                log("  cam%d: %s is for %dx%d, images are %dx%d: ignored" % (index, p, sz[0], sz[1], size[0], size[1]))
                continue
            return K, dist, p, extra
    log("  WARNING cam%d: no intrinsics file (calibrate_intrinsics.py): using the nominal C920x, no distortion. "
        "Poses will be less accurate." % index)
    fx = cc.NOMINAL_FX_1080P * size[0] / 1920.0
    return np.array([[fx, 0, size[0] / 2.0], [0, fx, size[1] / 2.0], [0, 0, 1.0]]), np.zeros(5), None, {}


def average_detections(images, board, min_fraction=0.4):
    """Detect the board in each image and average the corner positions per id. -> (ids, px (N,2), n_frames_used, spread_px)."""
    acc = {}
    used = 0
    for gray in images:
        det = board.detect(gray)
        if det is None:
            continue
        used += 1
        for p, i in zip(*det):
            acc.setdefault(int(i), []).append(p)
    keep = {i: np.array(v) for i, v in acc.items() if len(v) >= max(1, min_fraction * used)}
    if not keep:
        return None
    ids = np.array(sorted(keep))
    px = np.array([keep[i].mean(axis=0) for i in ids])
    spread = float(np.mean([keep[i].std(axis=0).mean() for i in ids]))
    return ids, px, used, spread


def detect_marker(images, test, detector=None):
    """The drone-format test marker with the detector the drones use: -> (4,2) mean corners or None."""
    det = detector or Detector(ids=[test["id"]])
    acc = []
    for gray in images:
        for mid, c in det.detect(gray):
            if mid == test["id"]:
                acc.append(c)
    if len(acc) < 2:
        return None
    return np.mean(acc, axis=0)


def marker_world_corners(board_w, board_h, test, centre_xy, z, yaw_deg, size_m=None):
    """World corners (4,3) (ArUco order TL TR BR BL as printed) of the test marker."""
    R, t = cc.board_to_world(board_w, board_h, centre_xy, z, yaw_deg)
    s = (size_m if size_m else test["size_mm"] / 1e3) / 2.0
    cx, cy = test["centre_mm"][0] / 1e3, test["centre_mm"][1] / 1e3
    pb = np.array([[cx - s, cy - s, 0], [cx + s, cy - s, 0], [cx + s, cy + s, 0], [cx - s, cy + s, 0]])
    return pb @ R.T + t


HEIGHT_TOL_MM = 40.0           # a typed height of a raised placement is used if the board's own estimate agrees this well
HEIGHT_SIGMA_MM = 5.0          # how well a tape measures that height: its weight in the camera solve
MIN_FLOOR_FOR_HEIGHTS = 3      # floor placements besides p1 needed before the estimate is good enough to check a typed height


def solve_pose(world, img, K, dist, R0=None, c0=None, log=print):
    """Camera pose from board corners with a few rounds of outlier rejection. -> dict."""
    planar = np.ptp(world[:, 2]) < 1e-3
    rvec = tvec = None
    best = None
    tries = []
    if R0 is not None:
        rv, tv = camera_to_pose(R0, c0)
        tries.append((rv.copy(), tv.copy(), True))
    if planar and len(world) >= 4:
        ok, rvs, tvs, _ = cv2.solvePnPGeneric(world.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist,
                                              flags=cv2.SOLVEPNP_IPPE, reprojectionError=np.zeros((0, 1)))
        for rv, tv in zip(rvs, tvs):
            tries.append((rv.copy(), tv.copy(), True))
    else:
        ok, rv, tv = cv2.solvePnP(world.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist, flags=cv2.SOLVEPNP_EPNP)
        if ok:
            tries.append((rv, tv, True))
    for rv, tv, guess in tries:
        ok, rv2, tv2 = cv2.solvePnP(world.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist, rv, tv,
                                    useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            continue
        R_wc, c = pose_to_camera(rv2, tv2)
        if R_wc[:, 2] @ np.array([0, 0, -1.0]) <= 0 or c[2] <= 0:      # must look down from above the floor
            continue
        proj, _ = cv2.projectPoints(world.reshape(-1, 1, 3), rv2, tv2, K, dist)
        e = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        if best is None or e.mean() < best[2]:
            best = (rv2, tv2, e.mean())
    if best is None:
        raise RuntimeError("no plausible camera pose (camera above the floor, looking down) fits the board corners: "
                           "check --board-xy / --board-z / --board-yaw of the station")
    rvec, tvec, _ = best
    keep = np.ones(len(world), bool)
    for _ in range(4):
        w, i = world[keep], img[keep]
        ok, rvec, tvec = cv2.solvePnP(w.reshape(-1, 1, 3), i.reshape(-1, 1, 2), K, dist, rvec, tvec,
                                      useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
        proj, _ = cv2.projectPoints(world.reshape(-1, 1, 3), rvec, tvec, K, dist)
        err = np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)
        thr = max(1.0, 3.0 * float(np.sqrt(np.mean(err[keep] ** 2))))
        new = err < thr
        if new.sum() < 6 or (new == keep).all():
            keep = new if new.sum() >= 6 else keep
            break
        keep = new
    rms = float(np.sqrt(np.mean(err[keep] ** 2)))
    cov6, cov_c = pose_covariance(world[keep], img[keep], K, dist, rvec, tvec, max(rms, 0.05))
    R_wc, c = pose_to_camera(rvec, tvec)
    return dict(R_wc=R_wc, c=c, rvec=rvec, tvec=tvec, rms=rms, max_err=float(err[keep].max()), n=int(keep.sum()),
                n_rejected=int((~keep).sum()), sigma_c=np.sqrt(np.diag(cov_c)),
                sigma_rot_deg=math.degrees(math.sqrt(np.trace(cov6[:3, :3]) / 3.0)), err=err, keep=keep)


def _board_pnp(xyz_b, img, K, dist):
    """pose of the board in the camera from its own corners (planar IPPE, the better of its two answers, refined)"""
    ok, rvs, tvs, _ = cv2.solvePnPGeneric(xyz_b.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist, flags=cv2.SOLVEPNP_IPPE,
                                          reprojectionError=np.zeros((0, 1)))
    best = None
    for rv, tv in zip(rvs, tvs):
        ok, rv, tv = cv2.solvePnP(xyz_b.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist, rv, tv, useExtrinsicGuess=True,
                                  flags=cv2.SOLVEPNP_ITERATIVE)
        proj, _ = cv2.projectPoints(xyz_b.reshape(-1, 1, 3), rv, tv, K, dist)
        e = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img, axis=1)))
        if best is None or e < best[2]:
            best = (rv, tv, e)
    R_cb, _ = cv2.Rodrigues(best[0])
    return R_cb, best[1].ravel()


HEIGHT_PRIOR_PX = 0.2      # pixel noise used to weigh a typed height against the corners: residual = (z - typed) / sigma_z * this


def _tilt_R(tx, ty):
    """small tilt of a board about the world x then y axis: Rx(tx) @ Ry(ty)"""
    cx, sx, cy, sy = math.cos(tx), math.sin(tx), math.cos(ty), math.sin(ty)
    return np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]) @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])


def tilted_board_params(R_wb, centre):
    """(x, y, yaw_deg, z, tx, ty) of a board with rotation R_wb and grid centre `centre` in the world"""
    n = -R_wb[:, 2]                                   # the printed side's normal (up)
    ty = math.asin(float(np.clip(n[0], -1, 1)))
    tx = math.atan2(-n[1], n[2])
    R_l = _tilt_R(tx, ty).T @ R_wb
    return [float(centre[0]), float(centre[1]), math.degrees(math.atan2(R_l[1, 0], R_l[0, 0])), float(centre[2]), tx, ty]


def solve_free(per_station, xyz, bw, bh, K, dist, log=print, height_sigma_m=0.005):
    """BOARD IS THE WORLD: the reference placement defines the frame (its grid centre = origin, its top edge = +y, its surface
    height = its board_z); every other placement lies flat at its known height (floor or a measured table) but at an UNKNOWN
    x, y and heading. One least-squares fit of all corners: the camera pose (6) + (x, y, heading) of each free placement.
    The free placements are what pins the camera tilt: one flat board seen from 3 m leaves tilt and sideways shift coupled.
    A station with info["height_prior"] (a raised placement whose typed height passed the check) is NOT assumed level: its
    x, y, heading, height and two tilts are solved (start: info["init"]), and one more residual pulls its height to
    info["typed_z"] (+- height_sigma_m, the tape).
    Updates each station's board_xy / board_yaw_deg (and ps['world']) to the solved values. -> dict like solve_pose."""
    from scipy.optimize import least_squares
    names = list(per_station)
    refs = [n for n in names if per_station[n]["info"].get("reference")] or \
        [n for n in names if not per_station[n]["info"].get("free") and not per_station[n]["info"].get("height_prior")]
    if not refs:
        raise SystemExit("board-is-world: no reference placement (the first one defines the frame)")
    ref = refs[0]
    free = [n for n in names if n != ref]
    prior = {n for n in free if per_station[n]["info"].get("height_prior")}
    offset, j = {}, 6
    for n in free:
        offset[n] = j
        j += 6 if n in prior else 3
    w_z = HEIGHT_PRIOR_PX / height_sigma_m
    centre_b = np.array([bw / 2.0, bh / 2.0, 0.0])
    s0 = per_station[ref]["info"]
    R_wb0, t_wb0 = cc.board_to_world(bw, bh, s0["board_xy"], s0["board_z"], s0["board_yaw_deg"])
    r0 = solve_pose(xyz[per_station[ref]["ids"]] @ R_wb0.T + t_wb0, per_station[ref]["px"], K, dist, log=log)
    p0 = [*r0["rvec"].ravel(), *r0["tvec"].ravel()]
    for n in free:                     # start values: each board's own PnP, carried into the world by the reference camera pose
        ps = per_station[n]
        if n in prior:
            p0 += list(ps["info"]["init"])
            continue
        R_cb, t_cb = _board_pnp(xyz[ps["ids"]], ps["px"], K, dist)
        p_w = r0["R_wc"] @ (R_cb @ centre_b + t_cb) + r0["c"]
        x_w = r0["R_wc"] @ R_cb[:, 0]
        p0 += [p_w[0], p_w[1], math.degrees(math.atan2(x_w[1], x_w[0]))]
    p0 = np.array(p0, float)

    def world_of(n, p):
        s = per_station[n]["info"]
        if n == ref:
            xy, yaw = s["board_xy"], s["board_yaw_deg"]
        else:
            j = offset[n]
            xy, yaw = p[j:j + 2], p[j + 2]
        if n in prior:
            j = offset[n]
            R_l, _ = cc.board_to_world(bw, bh, xy, p[j + 3], yaw)
            R_wb = _tilt_R(p[j + 4], p[j + 5]) @ R_l
            return (xyz[per_station[n]["ids"]] - centre_b) @ R_wb.T + np.array([xy[0], xy[1], p[j + 3]])
        R_wb, t_wb = cc.board_to_world(bw, bh, xy, s["board_z"], yaw)
        return xyz[per_station[n]["ids"]] @ R_wb.T + t_wb

    masks = {n: np.ones(len(per_station[n]["ids"]), bool) for n in names}

    def errors(p):
        out = {}
        for n in names:
            proj, _ = cv2.projectPoints(world_of(n, p).reshape(-1, 1, 3), p[:3], p[3:6], K, dist)
            out[n] = proj.reshape(-1, 2) - per_station[n]["px"]
        return out

    def residual(p):
        e = errors(p)
        z = [w_z * (p[offset[n] + 3] - per_station[n]["info"]["typed_z"]) for n in free if n in prior]
        return np.concatenate([e[n][masks[n]].ravel() for n in names] + [np.array(z, float)])

    for _ in range(3):                 # fit, drop corners > 3 x rms (at least 1 px), fit again
        sol = least_squares(residual, p0, method="lm", x_scale="jac")
        p0 = sol.x
        e = errors(p0)
        allm = np.concatenate([np.linalg.norm(e[n], axis=1)[masks[n]] for n in names])
        thr = max(1.0, 3.0 * float(np.sqrt(np.mean(allm ** 2))))
        new = {n: np.linalg.norm(e[n], axis=1) < thr for n in names}
        if all((new[n] == masks[n]).all() for n in names) or any(new[n].sum() < 6 for n in names):
            break
        masks = new
    p = sol.x
    r = sol.fun
    dof = max(1, len(r) - len(p))
    sigma_px = float(np.sqrt(np.sum(r ** 2) / dof))
    J = sol.jac
    cov = np.linalg.pinv(J.T @ J) * max(sigma_px, 0.05) ** 2
    rvec, tvec = p[:3].reshape(3, 1), p[3:6].reshape(3, 1)
    R_wc, c = pose_to_camera(rvec, tvec)

    def centre(q):
        return pose_to_camera(q[:3].reshape(3, 1), q[3:6].reshape(3, 1))[1]
    Jc = np.zeros((3, 6))
    for i in range(6):                 # camera centre covariance by a numerical Jacobian of c(rvec, tvec)
        d = np.zeros(len(p))
        d[i] = 1e-6
        Jc[:, i] = (centre(p + d) - centre(p - d)) / 2e-6
    cov_c = Jc @ cov[:6, :6] @ Jc.T
    e = errors(p)
    err = np.concatenate([np.linalg.norm(e[n], axis=1) for n in names])
    keep = np.concatenate([masks[n] for n in names])
    for n in names:                    # write the solved placements back: the marker check, the report and the check images use them
        ps = per_station[n]
        s = ps["info"]
        if n != ref:
            j = offset[n]
            sd = np.sqrt(np.clip(np.diag(cov)[j:j + 3], 0, None))
            s["board_xy"] = [float(p[j]), float(p[j + 1])]
            s["board_yaw_deg"] = float((p[j + 2] + 180.0) % 360.0 - 180.0)
            s["solved_sigma"] = [float(1e3 * sd[0]), float(1e3 * sd[1]), float(sd[2])]
            if n in prior:
                s["board_z"] = float(p[j + 3])
            # its own PnP plane against the floor: a board that is not flat (or a wrong height) shows here
            R_cb, _ = _board_pnp(xyz[ps["ids"]], ps["px"], K, dist)
            s["own_tilt_deg"] = float(math.degrees(math.acos(np.clip(-(R_wc @ R_cb[:, 2])[2], -1, 1))))
        ps["world"] = world_of(n, p)
    return dict(R_wc=R_wc, c=c, rvec=rvec, tvec=tvec, rms=float(np.sqrt(np.mean(err[keep] ** 2))),
                max_err=float(err[keep].max()), n=int(keep.sum()), n_rejected=int((~keep).sum()),
                sigma_c=np.sqrt(np.clip(np.diag(cov_c), 0, None)),
                sigma_rot_deg=math.degrees(math.sqrt(max(np.trace(cov[:3, :3]), 0) / 3.0)), err=err, keep=keep,
                reference=ref, free=free)


def _place_raised(ps, res, xyz, bw, bh):
    """a raised board in the world: its own PnP carried by the camera pose `res` (any height and tilt, nothing assumed)"""
    R_wb = res["R_wc"] @ ps["R_cb"]
    t_wb = res["R_wc"] @ ps["t_cb"] + res["c"]
    ps["world"] = xyz[ps["ids"]] @ R_wb.T + t_wb
    cen = R_wb @ np.array([bw / 2.0, bh / 2.0, 0.0]) + t_wb
    info = ps["info"]
    info["board_xy"] = [float(cen[0]), float(cen[1])]
    info["board_z"] = float(cen[2])
    info["board_yaw_deg"] = float(math.degrees(math.atan2(R_wb[0, 1], -R_wb[1, 1])))   # heading of the top edge
    info["own_tilt_deg"] = float(math.degrees(math.acos(np.clip(-R_wb[2, 2], -1, 1))))
    return R_wb, cen


def floor_placements(per_station):
    """the free placements lying at the reference placement's height (not the reference itself, not a table)"""
    ref = next((ps["info"] for ps in per_station.values() if ps["info"].get("reference")), None)
    return [n for n, ps in per_station.items() if ref is not None and ps["info"].get("free")
            and abs(ps["info"]["board_z"] - ref["board_z"]) < 0.02]


def _use_heights(args, per_station, pose_ps, res, board_world, xyz, bw, bh, K, dist, log):
    """Raised placements with a typed height. The height is first ESTIMATED from the board's own corners through the camera pose
    of pass A (the typed value plays no part); if both agree within --height-tol-mm (and 3+ floor placements besides p1 make
    that estimate trustworthy), pass B solves the camera again with these placements: tilt solved, height pulled to the typed
    one. -> the camera solve to use."""
    tol = getattr(args, "height_tol_mm", HEIGHT_TOL_MM) / 1e3
    sigma = getattr(args, "height_sigma_mm", HEIGHT_SIGMA_MM) / 1e3
    n_floor = len(floor_placements(per_station))
    accepted = {}
    for name, ps in per_station.items():
        info = ps["info"]
        if not info.get("raised"):
            continue
        info.update(est_z=info["board_z"], est_tilt_deg=info["own_tilt_deg"], used_for_pose=False)
        if info.get("typed_z") is None:
            info["height_note"] = "no height typed"
        elif getattr(args, "ignore_heights", False):
            info["height_note"] = "--ignore-heights"
        elif not board_world:
            info["height_note"] = "only with board-is-world"
        elif n_floor < MIN_FLOOR_FOR_HEIGHTS:
            info["height_note"] = "only %d floor placement(s) besides p1, %d needed to check it" % (n_floor, MIN_FLOOR_FOR_HEIGHTS)
        elif abs(info["typed_z"] - info["est_z"]) > tol:
            info["height_note"] = "height disagrees by more than %.0f mm" % (1e3 * tol)
        else:
            R_wb, cen = _place_raised(ps, res, xyz, bw, bh)
            info.update(height_prior=True, init=tilted_board_params(R_wb, cen))
            accepted[name] = ps
    if not accepted:
        return res
    first = res
    floor_state = {n: dict(ps["info"]) for n, ps in pose_ps.items()}
    try:
        res = solve_free(dict(pose_ps, **accepted), xyz, bw, bh, K, dist, log, height_sigma_m=sigma)
    except Exception as e:  # noqa: BLE001 - keep the floor-only pose rather than no result
        log("  [WARN] the solve with the typed heights failed (%s): using the floor-only camera pose" % e)
        for n, ps in pose_ps.items():
            ps["info"].update(floor_state[n])
        for ps in accepted.values():
            ps["info"]["height_note"] = "solve failed"
            _place_raised(ps, first, xyz, bw, bh)
        return first
    for ps in accepted.values():
        ps["info"]["used_for_pose"] = True
    for ps in per_station.values():
        if ps["info"].get("raised") and not ps["info"]["used_for_pose"]:
            _place_raised(ps, res, xyz, bw, bh)
    res["floor_only"] = {"c": first["c"], "R_wc": first["R_wc"]}
    return res


def height_scale_hint(stations):
    """-> estimated / typed height ratio above the floor if 3+ typed heights are all off in the same proportion, else None
    (then the board's square size or the lens file is wrong, not the tape)"""
    ref = next((s for s in stations if s.get("reference")), None)
    if ref is None:
        return None
    r = np.array([(s["est_z"] - ref["board_z"]) / (s["typed_z"] - ref["board_z"]) for s in stations
                  if s.get("raised") and s.get("typed_z") is not None and "est_z" in s
                  and s["typed_z"] - ref["board_z"] > 0.2])
    if len(r) >= 3 and abs(np.median(r) - 1.0) >= 0.02 and np.std(r) < 0.015:
        return float(np.median(r))
    return None


def load_stations(session_dir):
    st = []
    for d in sorted(glob.glob(os.path.join(session_dir, "*", "station.yaml"))):
        with open(d) as f:
            info = yaml.safe_load(f)
        info["name"] = os.path.basename(os.path.dirname(d))
        info["dir"] = os.path.dirname(d)
        st.append(info)
    if not st:
        raise SystemExit("no stations in %s (run `capture` first)" % session_dir)
    return st


def read_gray_frames(folder):
    out = []
    for p in sorted(glob.glob(os.path.join(folder, "*.png")) + glob.glob(os.path.join(folder, "*.jpg"))):
        g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        if g is not None:
            out.append(g)
    return out


def solve(args, log=print):
    board, meta = cc.load_board(args.board)
    charuco_marker_mm = getattr(args, "charuco_marker_mm", None)
    if board.kind == "charuco" and (args.square_mm or charuco_marker_mm):
        # rebuild it: the OpenCV board (detection, corner interpolation) holds the sizes too, not only square_m / marker_m
        board = cc.CharucoSpec(board.cols, board.rows, (args.square_mm / 1e3) if args.square_mm else board.square_m,
                               (charuco_marker_mm / 1e3) if charuco_marker_mm else board.marker_m, board.dict_name)
    elif args.square_mm:
        board.square_m = args.square_mm / 1e3
    bw, bh = board.size_m
    test = meta.get("test_marker")
    if test and args.marker_mm:
        test = dict(test, size_mm=args.marker_mm)
    session_dir = os.path.join(args.out, "sessions", args.session)
    stations = load_stations(session_dir)
    nominal = {}
    if args.cameras_file and os.path.isfile(args.cameras_file):
        for c in load_cameras(args.cameras_file)["cameras"]:
            nominal[c["index"]] = c
    cam_ids = sorted({int(os.path.basename(p)[3:]) for s in stations for p in glob.glob(os.path.join(s["dir"], "cam*"))})
    log("session %s: %d station(s) %s, cameras %s" % (args.session, len(stations), [s["name"] for s in stations], cam_ids))
    log("board: %s" % board.describe())
    xyz = board.corner_xyz()
    results = {}
    marker_rows = []
    drone_meta = meta.get("drone_markers")
    if drone_meta:
        # one print: a measured square size (--square-mm) scales the drone markers on the same sheet by the same factor
        f = board.square_m / (meta["board"]["square_mm"] / 1e3)
        drone_meta = dict(drone_meta, size_mm=drone_meta["size_mm"] * f,
                          markers=[dict(m, centre_mm=[v * f for v in m["centre_mm"]]) for m in drone_meta["markers"]])
    drone_rows = []
    for k in cam_ids:
        world_all, img_all, st_slices = [], [], []
        size = None
        per_station = {}
        for s in stations:
            frames = read_gray_frames(os.path.join(s["dir"], "cam%d" % k))
            if not frames:
                continue
            size = (frames[0].shape[1], frames[0].shape[0])
            det = average_detections(frames, board)
            if det is None:
                log("  cam%d / %s: board not found" % (k, s["name"]))
                continue
            ids, px, used, spread = det
            R_wb, t_wb = cc.board_to_world(bw, bh, s["board_xy"], s["board_z"], s["board_yaw_deg"])
            world = xyz[ids] @ R_wb.T + t_wb
            per_station[s["name"]] = dict(ids=ids, px=px, world=world, frames=frames, spread=spread, used=used, info=s,
                                          R_wb=R_wb, t_wb=t_wb)
            if not s.get("raised"):         # raised placements join the camera solve only through a checked typed height
                world_all.append(world)
                img_all.append(px)
            note = ""
            if s.get("raised"):
                note = "  (raised, %s)" % ("no height typed" if s.get("typed_z") is None else "typed %.3f m" % s["typed_z"])
            log("  cam%d / %-10s: %2d/%d corners, %d frames, corner jitter %.3f px%s" % (
                k, s["name"], len(ids), len(xyz), used, spread, note))
        if not world_all:
            if per_station:
                log("  cam%d: only raised placements: the camera pose needs floor placements" % k)
            continue
        K, dist, ifile, iextra = load_intrinsics(k, args.intrinsics_dir, size, log)
        nom = nominal.get(k)
        for ps in per_station.values():
            for key in ("height_prior", "init", "est_z", "est_tilt_deg", "used_for_pose", "height_note"):
                ps["info"].pop(key, None)
        # pass A: the camera from the reference and the free (floor / old table) placements; raised ones are left out
        pose_ps = {n: ps for n, ps in per_station.items() if not ps["info"].get("raised")}
        board_world = any(s.get("free") or s.get("reference") for s in stations)   # locate_roof_camera.py --board-is-world
        if board_world:
            res = solve_free(pose_ps, xyz, bw, bh, K, dist, log)
        else:
            res = solve_pose(np.vstack(world_all), np.vstack(img_all), K, dist,
                             nom["R_wc"] if nom else None, nom["c"] if nom else None, log)
        # every placement's own board pose in the camera (24-35 corners: ~1 mm): the truth for the drone markers on it, and for
        # the raised ones also their place in the world through the camera pose
        for ps in per_station.values():
            ps["R_cb"], ps["t_cb"] = _board_pnp(xyz[ps["ids"]], ps["px"], K, dist)
        for ps in per_station.values():
            if ps["info"].get("raised"):
                _place_raised(ps, res, xyz, bw, bh)
        res = _use_heights(args, per_station, pose_ps, res, board_world, xyz, bw, bh, K, dist, log)
        res.update(K=K, dist=dist, size=size, ifile=ifile, per_station=per_station, nominal=nom)
        results[k] = res
        # per-station residuals with the joint pose
        for name, ps in per_station.items():
            proj, _ = cv2.projectPoints(ps["world"].reshape(-1, 1, 3), res["rvec"], res["tvec"], K, dist)
            ps["rms"] = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - ps["px"]) ** 2, axis=1))))
        # test marker, drone detector
        if test:
            for name, ps in per_station.items():
                det_c = detect_marker(ps["frames"], test)
                if det_c is None:
                    log("  cam%d / %s: test marker (id %d) not detected" % (k, name, test["id"]))
                    continue
                s = ps["info"]
                wc = marker_world_corners(bw, bh, test, s["board_xy"], s["board_z"], s["board_yaw_deg"])
                if s.get("raised"):                   # any tilt: from the board's own pose, not from "flat at board_z"
                    flat_R, flat_t = cc.board_to_world(bw, bh, s["board_xy"], s["board_z"], s["board_yaw_deg"])
                    in_board = (wc - flat_t) @ flat_R
                    wc = (in_board @ ps["R_cb"].T + ps["t_cb"]) @ res["R_wc"].T + res["c"]
                exp, _ = cv2.projectPoints(wc.reshape(-1, 1, 3), res["rvec"], res["tvec"], K, dist)
                exp = exp.reshape(-1, 2)
                # compare in the undistorted image (what the detector node feeds the EKF)
                det_u = cv2.undistortPoints(det_c.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2) if np.any(dist) else det_c
                exp_u = cv2.undistortPoints(exp.reshape(-1, 1, 2), K, dist, P=K).reshape(-1, 2) if np.any(dist) else exp
                side_d = float(np.mean([np.linalg.norm(det_u[i] - det_u[(i + 1) % 4]) for i in range(4)]))
                side_e = float(np.mean([np.linalg.norm(exp_u[i] - exp_u[(i + 1) % 4]) for i in range(4)]))
                cen = det_u.mean(axis=0) - exp_u.mean(axis=0)
                R_cw = res["R_wc"].T
                rng_m = float(np.linalg.norm(res["c"] - wc.mean(axis=0)))
                marker_rows.append(dict(camera=k, station=name, side_det=side_d, side_exp=side_e,
                                        grow_px=side_e - side_d, centre_off=cen, range_m=rng_m,
                                        corner_rows=det_u - exp_u, det_u=det_u, world=wc, K=K, R_wc=res["R_wc"],
                                        c=res["c"], z_true=float(wc[:, 2].mean())))
        if drone_meta:
            for name, ps in per_station.items():
                rows = drone_marker_rows(ps, drone_meta, K, dist, res)
                for r in rows:
                    r.update(camera=k, station=name, kind=placement_kind(ps["info"], stations))
                drone_rows.extend(rows)
                if not rows:
                    log("  cam%d / %s: no drone marker of the board detected" % (k, name))
    return finish(args, results, marker_rows, stations, board, test, log, drone_rows=drone_rows, drone_meta=drone_meta)


# =====================================================================================================
# Drone markers on the board (generate_charuco.py --preset a1drone): the real drone markers at board-known poses
# =====================================================================================================
_DRONE_DETECTOR = {}


def placement_kind(info, stations):
    """floor / table (an old session's typed, level height) / raised"""
    if info.get("raised"):
        return "raised"
    ref = next((s for s in stations if s.get("reference")), None)
    return "table" if info["board_z"] - (ref["board_z"] if ref else 0.0) > 0.05 else "floor"


def drone_detector(ids):
    """The drone detector (aruco_detection, the parameters of config/detector.yaml, CUSTOM_3X3) for the board's ids."""
    key = tuple(sorted(ids))
    if key not in _DRONE_DETECTOR:
        params = {"dictionary": "CUSTOM_3X3"}
        try:
            with open(os.path.join(cc.REPO, "config", "localization", "aruco_detection", "detector.yaml")) as f:
                rp = yaml.safe_load(f)["/**"]["ros__parameters"]
            from aruco_detection.detection import DEFAULT_PARAMS
            params.update({k: v for k, v in rp.items() if k in DEFAULT_PARAMS})
        except Exception:  # noqa: BLE001 - the defaults are the same values
            pass
        _DRONE_DETECTOR[key] = Detector(params, ids=list(key))
    return _DRONE_DETECTOR[key]


def drone_marker_corners_board(meta, marker):
    """(4,3) corners of one drone marker in the board frame (x right, y down the print), ArUco order TL TR BR BL as printed."""
    h = meta["size_mm"] / 2e3
    cx, cy = marker["centre_mm"][0] / 1e3, marker["centre_mm"][1] / 1e3
    return np.array([[cx - h, cy - h, 0], [cx + h, cy - h, 0], [cx + h, cy + h, 0], [cx - h, cy + h, 0]])


def undistort_px(uv, K, dist):
    uv = np.asarray(uv, float).reshape(-1, 1, 2)
    return cv2.undistortPoints(uv, K, dist, P=K).reshape(-1, 2) if dist is not None and np.any(dist) else uv.reshape(-1, 2)


def drone_marker_rows(ps, meta, K, dist, res):
    """Every drone marker of the board seen in this placement: detected corners (mean over the frames, undistorted like the
    detector node) next to where the board's own pose says they are. A detection counts only at its marker's place (a few
    ChArUco markers also decode as 3x3 ids)."""
    det = drone_detector([m["id"] for m in meta["markers"]])
    R_cb, t_cb = ps["R_cb"], ps["t_cb"]
    out = []
    for m in meta["markers"]:
        P = drone_marker_corners_board(meta, m) @ R_cb.T + t_cb              # true corners in the camera frame
        if (P[:, 2] <= 0).any():
            continue
        exp = (P @ K.T)[:, :2] / P[:, 2:3]                                   # undistorted pinhole pixels
        side_e = float(np.mean([np.linalg.norm(exp[i] - exp[(i + 1) % 4]) for i in range(4)]))
        acc = []
        for gray in ps["frames"]:
            for mid, c in det.detect(gray):
                if mid != m["id"]:
                    continue
                cu = undistort_px(c, K, dist)
                if np.linalg.norm(cu.mean(axis=0) - exp.mean(axis=0)) < 0.5 * side_e:
                    acc.append(cu)
        if len(acc) < 2:
            continue
        cu = np.mean(acc, axis=0)
        side_d = float(np.mean([np.linalg.norm(cu[i] - cu[(i + 1) % 4]) for i in range(4)]))
        centre_w = res["R_wc"] @ P.mean(axis=0) + res["c"]
        out.append(dict(id=int(m["id"]), det_u=cu, exp_u=exp, P_cam=P, side_det=side_d, side_exp=side_e,
                        range_m=float(np.linalg.norm(P.mean(axis=0))), K=K, R_wc=res["R_wc"], c=res["c"],
                        z_world=float(centre_w[2]), raised=bool(ps["info"].get("raised")), n_frames=len(acc)))
    return out


def fit_drone_markers(rows):
    """side_det = scale * side_exp - grow over all readings (robust): grow [px] = what the detector loses on the edge,
    scale = the marker size to configure / the nominal one. Both need a spread of marker sizes in the picture (heights);
    without it the scale stays 1 and only grow is fitted."""
    se = np.array([r["side_exp"] for r in rows])
    sd = np.array([r["side_det"] for r in rows])
    keep = np.ones(len(rows), bool)
    separated = len(rows) >= 4 and np.ptp(se) > 0.25 * np.mean(se)
    for _ in range(4):
        if separated:
            A = np.column_stack([se, -np.ones(len(se))])
            sol, *_ = np.linalg.lstsq(A[keep], sd[keep], rcond=None)
            scale, grow = float(sol[0]), float(sol[1])
        else:
            scale, grow = 1.0, float(np.mean((se - sd)[keep]))
        r = sd - (scale * se - grow)
        rms = float(np.sqrt(np.mean(r[keep] ** 2)))
        new = np.abs(r) < max(3.0 * rms, 0.15)
        if (new == keep).all() or new.sum() < 3:
            break
        keep = new
    return dict(scale=scale, grow_px=grow, separated=bool(separated), resid_px=rms, keep=keep, n=int(keep.sum()))


def drone_marker_reading(row, size_m, grow_px):
    """The marker centre in the camera frame as the drone pipeline would compute it: the detector grows the corners by grow_px
    (detector_node.py), then the square-marker PnP with size_m (IPPE_SQUARE, the solution that reprojects best)."""
    c = np.asarray(row["det_u"], float)
    if grow_px:
        d = c - c.mean(axis=0)
        c = c + d / np.linalg.norm(d, axis=1, keepdims=True) * (grow_px / math.sqrt(2.0))
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    ok, rvs, tvs, errs = cv2.solvePnPGeneric(obj, c.reshape(-1, 1, 2), row["K"], None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None
    best = int(np.argmin(np.asarray(errs).ravel())) if errs is not None and len(errs) else 0
    return np.asarray(tvs[best], float).ravel()


def drone_marker_errors(rows, size_m, grow_px):
    """(N,3) world-axis error (read - true) of every reading's marker centre, and (N,) range error [m]."""
    E, R = [], []
    for r in rows:
        t = drone_marker_reading(r, size_m, grow_px)
        truth = r["P_cam"].mean(axis=0)
        if t is None:
            E.append([np.nan] * 3)
            R.append(np.nan)
            continue
        E.append(r["R_wc"] @ (t - truth))
        R.append(np.linalg.norm(t) - np.linalg.norm(truth))
    return np.array(E), np.array(R)


HEIGHT_BANDS = [(-1.0, 0.2, "floor (< 0.2 m)"), (0.2, 0.6, "0.2 - 0.6 m"), (0.6, 1.0, "0.6 - 1.0 m"), (1.0, 9.0, "above 1.0 m")]


def drone_marker_section(rows, meta, say):
    """Report + the `marker:` block of cameras_calibrated.yaml from the drone markers on the board."""
    size_nom = meta["size_mm"] / 1e3
    fit = fit_drone_markers(rows)
    keep = fit["keep"]
    for i, r in enumerate(rows):
        r["_kept"] = bool(keep[i])
    used = [r for r, k in zip(rows, keep) if k]
    rng = np.array([r["range_m"] for r in used])
    zs = np.array([r["z_world"] for r in used])
    n_pl = len({r["station"] for r in used})
    n_raised = len({r["station"] for r in used if r["raised"]})
    say("")
    say("=== drone markers on the board (%s ids %s, %.1f mm): %d readings from %d placements (%d raised), ranges %.2f..%.2f m, "
        "heights %.2f..%.2f m ===" % (meta.get("dictionary", "CUSTOM_3X3"), ",".join(str(m["id"]) for m in meta["markers"]),
                                     1e3 * size_nom, len(used), n_pl, n_raised, rng.min(), rng.max(), zs.min(), zs.max()))
    for st in sorted({r["station"] for r in rows}, key=lambda n: (len(n), n)):
        rr = [r for r in rows if r["station"] == st]
        say("   %-6s %-6s z %+.2f m  range %.2f m  %d marker(s): edge %.2f px detected vs %.2f px true (loses %+.2f px)%s" % (
            st, rr[0].get("kind", "raised" if rr[0]["raised"] else "floor"), np.mean([r["z_world"] for r in rr]),
            np.mean([r["range_m"] for r in rr]), len(rr), np.mean([r["side_det"] for r in rr]),
            np.mean([r["side_exp"] for r in rr]), np.mean([r["side_exp"] - r["side_det"] for r in rr]),
            "" if all(r["_kept"] for r in rr) else "  (%d thrown out)" % sum(not r["_kept"] for r in rr)))
    say("=> corner_grow_px = %.2f   marker size scale = %.4f   (fit rms %.2f px over %d readings)" % (
        fit["grow_px"], fit["scale"], fit["resid_px"], fit["n"]))
    if fit["separated"]:
        say("   the drone pipeline reads a %.1f mm marker right with corner_grow_px %.2f and marker size %.2f mm: configure the "
            "drones' MEASURED marker size x %.4f (the camera and EKF steps of ./docker/scripts/swarm_up.sh do it from this file)" % (
                1e3 * size_nom, fit["grow_px"], 1e3 * size_nom * fit["scale"], fit["scale"]))
    else:
        say("   [WARN] the marker sizes in the picture hardly differ (all placements at about the same height): only "
            "corner_grow_px is fitted, the size scale stays 1. Add RAISED placements at 0.5, 1.0 and 1.5 m.")
    if n_raised == 0 and not any(r.get("kind") == "table" for r in used):
        say("   [WARN] no raised placement: the drone marker calibration only saw the floor. Lift the board to 0.5 / 1.0 / "
            "1.5 m (any tilt, the height is optional: 'raised').")
    elif np.ptp(rng) < 0.8:
        say("   [note] the readings span %.2f m in range: raised placements up to ~1.5 m make the size scale firmer." % np.ptp(rng))

    before, rb = drone_marker_errors(used, size_nom, 0.0)
    after, ra = drone_marker_errors(used, size_nom * fit["scale"], fit["grow_px"])
    say("   x / y / z error a drone marker would have (world axes, mean +- sd, mm), before (grow 0, size as printed) -> after:")
    bands = []
    for lo, hi, label in HEIGHT_BANDS:
        sel = (zs >= lo) & (zs < hi)
        if not sel.any():
            continue
        b, a = before[sel], after[sel]
        say("     %-16s n %3d   before x %+5.1f+-%4.1f  y %+5.1f+-%4.1f  z %+6.1f+-%4.1f   after x %+5.1f+-%4.1f  "
            "y %+5.1f+-%4.1f  z %+5.1f+-%4.1f" % (label, sel.sum(), *[v for i in range(3) for v in
                                                                    (1e3 * np.nanmean(b[:, i]), 1e3 * np.nanstd(b[:, i]))],
                                                 *[v for i in range(3) for v in (1e3 * np.nanmean(a[:, i]),
                                                                                 1e3 * np.nanstd(a[:, i]))]))
        bands.append({"band": label, "n": int(sel.sum()),
                      "mean_mm": [round(1e3 * float(np.nanmean(a[:, i])), 1) for i in range(3)],
                      "sd_mm": [round(1e3 * float(np.nanstd(a[:, i])), 1) for i in range(3)]})
    off = 1e3 * float(np.nanmean(ra))
    say("   range offset left after the fit: %+.1f mm (sd %.1f mm); 3D error after: rms %.1f mm (before %.1f mm)" % (
        off, 1e3 * float(np.nanstd(ra)), 1e3 * float(np.sqrt(np.nanmean(np.sum(after ** 2, axis=1)))),
        1e3 * float(np.sqrt(np.nanmean(np.sum(before ** 2, axis=1))))))
    if abs(off) > 10.0:
        say("   [WARN] a range offset above 1 cm is left: the board is not flat, a placement moved while capturing, or the "
            "lens (fx) is off: redo calibrate_intrinsics.py")
    return {"corner_grow_px": round(fit["grow_px"], 3), "size_scale": round(fit["scale"], 5),
            "source": "drone markers on the board", "nominal_size_m": round(size_nom, 5),
            "scale_separated": fit["separated"], "samples": fit["n"], "fit_rms_px": round(fit["resid_px"], 3),
            "range_m": [round(float(rng.min()), 3), round(float(rng.max()), 3)],
            "heights_m": [round(float(zs.min()), 3), round(float(zs.max()), 3)],
            "range_offset_mm": round(off, 1),
            "error_after_mm": {"mean": [round(1e3 * float(np.nanmean(after[:, i])), 1) for i in range(3)],
                               "sd": [round(1e3 * float(np.nanstd(after[:, i])), 1) for i in range(3)]},
            "error_before_mm": {"mean": [round(1e3 * float(np.nanmean(before[:, i])), 1) for i in range(3)],
                                "sd": [round(1e3 * float(np.nanstd(before[:, i])), 1) for i in range(3)]},
            "by_height": bands}


def marker_range_reading(row, size_m, grow_px):
    """What the drone detector would read for the test marker of `row`: its corners grown by grow_px as detector_node.py does,
    IPPE_SQUARE PnP (undistorted corners, so no distortion) -> (measured camera->marker range, measured marker centre in the world)."""
    c = np.asarray(row["det_u"], float)
    if grow_px:
        d = c - c.mean(axis=0)
        c = c + d / np.linalg.norm(d, axis=1, keepdims=True) * (grow_px / math.sqrt(2.0))
    h = size_m / 2.0
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    ok, rvec, tvec = cv2.solvePnP(obj, c.reshape(-1, 1, 2), row["K"], None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None, None
    t = tvec.ravel()
    return float(np.linalg.norm(t)), row["c"] + row["R_wc"] @ t


def fit_range_error(rows, size_m, grow_px):
    """The z / range fit on the calibration's own placements: the test marker at every placement height,
    range error e = measured - true camera->marker distance against the true distance d, fitted constant (a), linear (a + b d:
    marker size) and quadratic (a + b d + c d^2: corner bias). -> dict or None."""
    pts = []
    for r in rows:
        dm, pw = marker_range_reading(r, size_m, grow_px)
        if dm is None:
            continue
        dt = float(np.linalg.norm(r["c"] - r["world"].mean(axis=0)))
        pts.append(dict(station=r["station"], z_true=r["z_true"], z_meas=float(pw[2]), d=dt, e=dm - dt))
    if not pts:
        return None
    d = np.array([p["d"] for p in pts])
    e = np.array([p["e"] for p in pts])
    fits = {}
    for deg in (0, 1, 2):
        if len(pts) < deg + 2:
            continue
        A = np.vander(d, deg + 1, increasing=True)
        coef, *_ = np.linalg.lstsq(A, e, rcond=None)
        fits[deg] = ([float(v) for v in coef], float(math.sqrt(np.mean((A @ coef - e) ** 2))))
    best = None
    if fits:
        lo = min(f[1] for f in fits.values())
        best = min(k for k in fits if fits[k][1] <= lo + 0.003)   # the simplest model within 3 mm rms of the best (noise floor)
    return dict(points=pts, fits=fits, best=best, span_m=float(np.ptp(d)), grow_px=grow_px)


def fit_marker(rows, test_size_m):
    """grow (edge px lost by the detector) and relative scale error eps from side_det = side_exp (1 + eps) - grow.
    One range: eps = 0. Needs two clearly different sizes to separate them."""
    if not rows:
        return None
    se = np.array([r["side_exp"] for r in rows])
    sd = np.array([r["side_det"] for r in rows])
    out = {"n": len(rows), "grow_px": float(np.mean(se - sd)), "scale_eps": 0.0, "separated": False}
    if len(rows) >= 3 and np.ptp(se) > 0.25 * np.mean(se):
        A = np.column_stack([se, -np.ones(len(se))])
        sol, *_ = np.linalg.lstsq(A, sd, rcond=None)
        out.update(scale_eps=float(sol[0] - 1.0), grow_px=float(sol[1]), separated=True,
                   resid_px=float(np.sqrt(np.mean((A @ sol - sd) ** 2))))
    out["marker_size_m"] = test_size_m * (1.0 + out["scale_eps"]) if out["separated"] else test_size_m
    return out


def view_centre(cam, height, margin_px):
    """(x, y) of the middle of the usable picture (shrunk by margin_px, pinhole, as the geofence does) on the plane z = height:
    the mean of its four corners. cam: one `cameras:` entry of the output."""
    K, c, R = cam["intrinsics"], np.array(cam["position"]), np.array(cam["R_wc"]).reshape(3, 3)
    pts = []
    for u in (margin_px, K["width"] - margin_px):
        for v in (margin_px, K["height"] - margin_px):
            ray = R @ np.array([(u - K["cx"]) / K["fx"], (v - K["cy"]) / K["fy"], 1.0])
            pts.append(c + ray * (height - c[2]) / ray[2])
    return np.mean(pts, axis=0)[:2]


def recentre_world(out, height, margin_px=90.0):
    """Moves the world frame of the OUTPUT (camera poses and placements) so that nothing has to be aligned by hand: (0, 0) = the
    middle of cam1's usable view at z = height, +x = the picture's right side (levelled), z and the floor unchanged.
    Returns (old x y of the new origin, old heading of the new +x [deg])."""
    cam = out["cameras"][0]
    origin = view_centre(cam, height, margin_px)
    R = np.array(cam["R_wc"]).reshape(3, 3)
    psi = math.atan2(R[1, 0], R[0, 0])
    rot = np.array([[math.cos(psi), math.sin(psi), 0.0], [-math.sin(psi), math.cos(psi), 0.0], [0.0, 0.0, 1.0]])
    shift = np.array([origin[0], origin[1], 0.0])
    for k in out["cameras"]:
        k["position"] = [float(v) for v in rot @ (np.array(k["position"]) - shift)]
        k["R_wc"] = [float(v) for v in (rot @ np.array(k["R_wc"]).reshape(3, 3)).ravel()]
    for p in out.get("placements", []):
        xy = rot @ (np.array([p["board_xy"][0], p["board_xy"][1], 0.0]) - shift)
        p["board_xy"] = [float(xy[0]), float(xy[1])]
        p["board_yaw_deg"] = float((p["board_yaw_deg"] - math.degrees(psi) + 180.0) % 360.0 - 180.0)
    return origin, math.degrees(psi)


def finish(args, results, marker_rows, stations, board, test, log, drone_rows=None, drone_meta=None):
    lines = []

    def say(t=""):
        lines.append(t)
        log(t)

    say("")
    free_mode = any(s.get("free") or s.get("reference") for s in stations)
    zs = sorted({round(float(s["board_z"]), 3) for s in stations if not s.get("raised") or s.get("used_for_pose")})
    if free_mode:
        say("=== camera pose, BOARD IS THE WORLD: origin = grid centre of placement %s, +y = its top edge, z up ===" %
            next((s["name"] for s in stations if s.get("reference")), stations[0]["name"]))
        for s in stations:
            if s.get("free") and "solved_sigma" in s:
                say("  placement %-4s (%s, z %.3f m): solved at x %+.3f y %+.3f m, heading %+.1f deg (1 sigma %.1f %.1f mm, "
                    "%.2f deg); its own plane is %.2f deg from the floor" % (
                        s["name"], "table" if s["board_z"] > 0.05 else "floor", s["board_z"], s["board_xy"][0],
                        s["board_xy"][1], s["board_yaw_deg"], *s["solved_sigma"], s.get("own_tilt_deg", 0.0)))
                if s.get("own_tilt_deg", 0.0) > 2.0:
                    say("    [WARN] placement %s does not look flat at its height (> 2 deg): a bent board, a sloped table or a "
                        "wrong table height. Fix it or leave that placement out (delete its folder, --solve-only)" % s["name"])
        raised = [s for s in stations if s.get("raised") and "est_z" in s]
        if raised:
            say("  raised placements: the typed height is checked against an estimate from the board's own corners (floor-only "
                "camera pose), limit %.0f mm; used ones help the camera pose (tilt solved)" % getattr(args, "height_tol_mm",
                                                                                                 HEIGHT_TOL_MM))
            say("  %-9s %7s %9s %9s %6s %9s %8s %8s %8s  %s" % ("placement", "typed", "estimated", "diff", "tilt", "after fit",
                                                               "x", "y", "heading", "used for the camera pose"))
            for s in raised:
                typed = s.get("typed_z")
                say("  %-9s %7s %9.3f %9s %5.1f° %9s %+8.3f %+8.3f %+7.1f°  %s" % (
                    s["name"], "-" if typed is None else "%.3f" % typed, s["est_z"],
                    "-" if typed is None else "%+.0f mm" % (1e3 * (s["est_z"] - typed)), s["own_tilt_deg"],
                    "%+.0f mm" % (1e3 * (s["board_z"] - typed)) if s.get("used_for_pose") else "-",
                    s["board_xy"][0], s["board_xy"][1], s["board_yaw_deg"],
                    "yes" if s.get("used_for_pose") else "no (%s)" % s.get("height_note", "-")))
            ratio = height_scale_hint(stations)
            if ratio is not None:
                say("[WARN] the estimated heights are all %+.1f %% against the typed ones: check the board's square size "
                    "(SQUARE=<measured mm>) and the lens file; a tape does not err in proportion like this" % (100 * (ratio - 1)))
            for k, r in sorted(results.items()):
                if "floor_only" not in r:
                    continue
                moved = 1e3 * float(np.linalg.norm(r["c"] - r["floor_only"]["c"]))
                say("  cam%d: floor only -> with the typed heights the camera moved %.1f mm, rotated %.2f deg" % (
                    k, moved, angle_between_deg(r["R_wc"], r["floor_only"]["R_wc"])))
                if moved > 20.0:
                    say("[WARN] the typed heights move the camera by more than 2 cm: check them (ARGS=--ignore-heights solves "
                        "without them)")
        n_free = sum(1 for s in stations if s.get("free"))
        if n_free == 0:
            say("[WARN] one placement only: tilt and sideways position of the camera are coupled (a 0.3 deg tilt error looks "
                "like a 1.5 cm shift), so heights away from the floor can be off by several mm. Add 3 or more floor "
                "placements near the corners of the picture (nothing to measure).")
        elif n_free < 3:
            say("[note] %d extra placement(s): 3 or more spread to the corners of the picture pin the tilt better." % n_free)
        if zs[-1] - zs[0] < 0.4 and not any(s.get("raised") for s in stations):
            say("[note] no raised placement: the camera height comes from the board size and the lens only. One placement on a "
                "table (measure only its height) checks the scale where the drones fly.")
    else:
        say("=== camera poses in the room (world: ENU, origin = floor centre, x breadth, y cam1 -> cam2, z up) ===")
    if free_mode:
        pass
    elif zs[-1] - zs[0] < 0.4:
        say("[WARN] all stations are at the same height (z = %s m). One flat board seen from 4 m leaves the camera's tilt and "
            "position partly ambiguous: the pose can be several cm off while the 1-sigma below still looks small. Add stations "
            "with the board raised by >= 0.5 m (a box, a table), and shifted sideways." % ", ".join("%.2f" % z for z in zs))
    elif len(stations) < 3:
        say("[note] %d stations: three or more (different heights, different places) make the pose robust." % len(stations))
    out_cams = []
    for k, r in sorted(results.items()):
        c, R = r["c"], r["R_wc"]
        tilt, az, img_right = optical_axis_summary(R)
        say("cam%d: position  x %+.3f  y %+.3f  z %+.3f m   (1 sigma: %.1f %.1f %.1f mm)" % (
            k, c[0], c[1], c[2], *(1e3 * r["sigma_c"])))
        say("      looks %.2f deg from straight down toward heading %.0f deg (0 = +x, 90 = +y); image right side points to "
            "heading %.1f deg; orientation 1 sigma %.3f deg" % (tilt, az, img_right, r["sigma_rot_deg"]))
        say("      board corners: %d used (%d rejected), reprojection RMS %.3f px (max %.2f); stations: %s" % (
            r["n"], r["n_rejected"], r["rms"], r["max_err"],
            ", ".join("%s %.2f px" % (n, ps["rms"]) for n, ps in r["per_station"].items())))
        lvl = "ok" if r["rms"] < 0.5 else "WARN" if r["rms"] < 1.0 else "BAD"
        if lvl != "ok":
            say("      [%s] RMS above 0.5 px: check that the board is flat, the intrinsics are from THIS camera at the same "
                "focus, and --board-xy / --board-yaw are surveyed accurately" % lvl)
        if r["ifile"] is None:
            say("      [WARN] no intrinsics file: nominal lens, no distortion")
        nom = None if free_mode else r.get("nominal")     # board is the world: no nominal room frame to compare with
        if nom is not None:
            dpos = c - nom["c"]
            dtilt = angle_between_deg(R, nom["R_wc"])
            say("      against the nominal %s: position moved (%+.1f, %+.1f, %+.1f) cm, rotated %.2f deg" % (
                "cameras file", *(100 * dpos), dtilt))
            if dtilt > 20:
                say("      [WARN] more than 20 deg from the nominal orientation: wrong --board-yaw, a mirrored board or the "
                    "wrong camera number?")
        out_cams.append(dict(index=k, name="cam%d" % k, position=[float(v) for v in c],
                             R_wc=[float(v) for v in R.ravel()],
                             intrinsics=dict(fx=float(r["K"][0, 0]), fy=float(r["K"][1, 1]), cx=float(r["K"][0, 2]),
                                             cy=float(r["K"][1, 2]), width=int(r["size"][0]), height=int(r["size"][1]),
                                             distortion=[float(v) for v in r["dist"]])))
    if len(results) >= 2:
        ks = sorted(results)
        a, b = results[ks[0]], results[ks[1]]
        d = b["c"] - a["c"]
        say("")
        say("cam%d <-> cam%d: distance %.3f m (horizontal %.3f m, height difference %+.3f m), optical axes %.2f deg apart" % (
            ks[0], ks[1], np.linalg.norm(d), np.linalg.norm(d[:2]), d[2], angle_between_deg(a["R_wc"], b["R_wc"])))
        for z in (0.2, 1.0, 1.8):
            p = np.array([0.0, 0.0, z])
            ra, rb = p - a["c"], p - b["c"]
            ang = math.degrees(math.acos(np.clip(ra @ rb / np.linalg.norm(ra) / np.linalg.norm(rb), -1, 1)))
            say("      at the room centre, z = %.1f m: ranges %.2f m / %.2f m, triangulation angle %.1f deg" % (
                z, np.linalg.norm(ra), np.linalg.norm(rb), ang))
    # what the cameras give the tracking
    say("")
    say("=== the drone marker (%.0f mm) seen by the calibrated cameras: pixels across its edge ===" % (
        1e3 * (args.marker_size or 0.06)))
    ms = args.marker_size or 0.06
    mc = marker_corners_marker(ms)
    for k, r in sorted(results.items()):
        cam = CameraModel(r["K"], r["R_wc"], r["c"])
        row = []
        for z in (0.0, 0.5, 1.0, 1.5):
            sizes = []
            for x in (-1.5, 0.0, 1.5):
                for y in (-1.5, 0.0, 1.5):
                    uv, dep = cam.project(mc + np.array([x, y, z + 0.03]))
                    if (uv[:, 0] > 0).all() and (uv[:, 0] < r["size"][0]).all() and (uv[:, 1] > 0).all() and \
                            (uv[:, 1] < r["size"][1]).all():
                        sizes.append(np.mean([np.linalg.norm(uv[i] - uv[(i + 1) % 4]) for i in range(4)]))
            row.append("z=%.1f: %s" % (z, "outside" if not sizes else "%.0f..%.0f px (%d/9 spots seen)" % (
                min(sizes), max(sizes), len(sizes))))
        say("cam%d  %s" % (k, "   ".join(row)))
    say("      (the detector needs about 16 px; x, y in {-1.5, 0, 1.5} m)")

    # marker bias
    cal_marker, cal_marker_zfit = {}, None
    if drone_rows:
        cal_marker = drone_marker_section(drone_rows, drone_meta, say)
    elif drone_meta:
        say("")
        say("[WARN] no drone marker of the board was detected in any placement: no drone marker calibration")
    if marker_rows and test and not drone_rows:
        say("")
        say("=== detector corner bias, measured on the test marker (id %d, %.1f mm) ===" % (test["id"], test["size_mm"]))
        for r in marker_rows:
            say("cam%d / %-10s range %.2f m: edge %.2f px detected vs %.2f px expected -> the detector loses %.2f px; "
                "centre offset (%+.2f, %+.2f) px" % (r["camera"], r["station"], r["range_m"], r["side_det"],
                                                     r["side_exp"], r["grow_px"], *r["centre_off"]))
        fit = fit_marker(marker_rows, test["size_mm"] / 1e3)
        say("=> corner_grow_px = %.2f%s" % (fit["grow_px"], "" if fit["separated"] else
                                            "   (one range only: assumes the print is exactly %.1f mm)" % test["size_mm"]))
        if fit["separated"]:
            say("=> printed marker is %+.2f %% off its nominal size (marker size %.2f mm; use MARKER_CM=%.3f)" % (
                100 * fit["scale_eps"], 1e3 * fit["marker_size_m"], 100 * fit["marker_size_m"]))
        grow = fit["grow_px"]
        f = float(np.mean([r["K"][0, 0] for r in results.values()]))
        for k, r in sorted(results.items()):
            H = r["c"][2]
            say("   cam%d: if corner_grow_px stayed 0, the depth of a drone at z = 0.5 / 1.0 / 1.5 m would be off by "
                "%.0f / %.0f / %.0f mm" % (k, *(1e3 * (H - z - 0.03) ** 2 * grow / (r["K"][0, 0] * ms) for z in (0.5, 1.0, 1.5))))
        cal_marker = {"corner_grow_px": round(grow, 3), "size_m": round(fit["marker_size_m"], 5),
                      "scale_separated": bool(fit["separated"]), "samples": fit["n"]}
        cal_marker_zfit = None
        if (grow < 0 or grow > 1.0):
            say("   [WARN] a corner bias outside 0..1 px is unusual: check the sheet was printed 100 % and the test marker "
                "was measured (--marker-mm)")
        # the z fit from the same placements: the board at several heights = the test marker at several ranges
        size_m = fit["marker_size_m"]
        names = ["constant", "linear", "quadratic"]
        for g, label in ((0.0, "corner_grow_px 0"), (grow, "corner_grow_px %.2f (fitted above)" % grow)):
            zf = fit_range_error(marker_rows, size_m, g)
            if not zf:
                continue
            say("")
            say("=== z / range fit over the placement heights, test marker as the drone detector would read it, %s ===" % label)
            say("   %-8s %8s %8s %8s %8s %10s" % ("place", "z_true", "z_meas", "dz", "d_true", "range err"))
            for q in zf["points"]:
                say("   %-8s %+8.3f %+8.3f %+8.3f %8.3f %+10.3f" % (q["station"], q["z_true"], q["z_meas"], q["z_meas"] - q["z_true"],
                                                                 q["d"], q["e"]))
            for deg, (coef, rms) in sorted(zf["fits"].items()):
                say("   %-9s %s   rms %.1f mm" % (names[deg], "  ".join("%s=%+.4f" % (n, c) for n, c in zip("abc", coef)),
                                                  1e3 * rms))
            noisy = zf["best"] is not None and zf["fits"][zf["best"]][1] > 0.02
            if noisy:
                # one small marker at ~18 px: 1 px of edge error = ~5 % of the range = ~15 cm at 3 m, so one reading per placement
                # scatters more than any model term; only the mean offset says something
                say("   [WARN] the placements scatter %.0f mm rms around every model: one %.1f mm marker at this range is too noisy "
                    "for a linear / quadratic term. Only the mean is usable: the range reads %+.0f mm, z %+.0f mm on average." % (
                        1e3 * zf["fits"][zf["best"]][1], 1e3 * size_m, 1e3 * float(np.mean([q["e"] for q in zf["points"]])),
                        1e3 * float(np.mean([q["z_meas"] - q["z_true"] for q in zf["points"]]))))
                zf["best"] = 0
            if zf["best"] is not None and not noisy:
                coef = zf["fits"][zf["best"]][0]
                say("   best: %s" % names[zf["best"]].upper())
                if zf["best"] == 0:
                    say("   constant: the range reads %+.1f mm wrong at every height (camera height / floor offset)" % (1e3 * coef[0]))
                if zf["best"] >= 1:
                    say("   linear: the detector acts as if the marker were %.2f mm (configured %.2f mm)" % (
                        1e3 * size_m / (1 + coef[1]), 1e3 * size_m))
                if zf["best"] == 2:
                    say("   quadratic: corner bias left over -> corner_grow_px %.2f + %.2f = %.2f" % (
                        g, coef[2] * f * size_m, g + coef[2] * f * size_m))
            if zf["span_m"] < 0.8 and not noisy:
                say("   [WARN] the placements span only %.2f m in range: the linear / quadratic terms are not trustworthy. Add "
                    "placements on a box or table at ~0.5, 1.0 and 1.5 m (type the surface height)." % zf["span_m"])
            if g == grow:
                cal_marker_zfit = {"model": ("constant (too noisy for more)" if noisy else names[zf["best"]])
                                   if zf["best"] is not None else None,
                                   "coefficients": zf["fits"][zf["best"]][0] if zf["best"] is not None else [],
                                   "rms_mm": round(1e3 * zf["fits"][zf["best"]][1], 2) if zf["best"] is not None else None,
                                   "range_span_m": round(zf["span_m"], 3),
                                   "points": [{"placement": q["station"], "z_true": round(q["z_true"], 4),
                                               "dz_mm": round(1e3 * (q["z_meas"] - q["z_true"]), 1),
                                               "range_err_mm": round(1e3 * q["e"], 1)} for q in zf["points"]]}
    elif test:
        say("")
        say("test marker not detected in any station: no corner-bias estimate (the marker needs >= 16 px; closer station)")

    # outputs
    out = {"intrinsics": {"width": int(next(iter(results.values()))["size"][0]),
                          "height": int(next(iter(results.values()))["size"][1])},
           "cameras": out_cams,
           "calibration": {"tool": "localization/calibration/calibrate_environment.py", "date": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "session": args.session, "stations": [s["name"] for s in stations],
                           "board": board.describe(),
                           "reprojection_rms_px": {"cam%d" % k: round(r["rms"], 4) for k, r in results.items()},
                           "position_sigma_mm": {"cam%d" % k: [round(1e3 * float(v), 2) for v in r["sigma_c"]]
                                                 for k, r in results.items()}}}
    if cal_marker:
        if cal_marker_zfit:
            cal_marker["z_fit"] = cal_marker_zfit
        out["marker"] = cal_marker
    # every placement of the board in the world frame as solved (free ones) or typed (reference / measured ones): the grid centre on the
    # printed surface, heading of its top edge (0 = +y). mocap_board_align.py pairs them with the mocap pose of the board's rigid body.
    out["placements"] = [{"name": s["name"], "board_xy": [float(v) for v in s["board_xy"]], "board_z": float(s["board_z"]),
                          "board_yaw_deg": float(s["board_yaw_deg"]), "reference": bool(s.get("reference", False)),
                          "free": bool(s.get("free", False)), "raised": bool(s.get("raised", False)),
                          "sigma_mm_mm_deg": [float(v) for v in s.get("solved_sigma", [0.0, 0.0, 0.0])],
                          "typed_z": None if s.get("typed_z") is None else float(s["typed_z"]),
                          "est_z": None if s.get("est_z") is None else float(s["est_z"]),
                          "used_for_pose": bool(s.get("used_for_pose", not s.get("raised"))),
                          "own_tilt_deg": float(s.get("own_tilt_deg", 0.0)),
                          "capture_time": [float(v) for v in s["capture_time"]] if s.get("capture_time") else None}
                         for s in stations]
    height = getattr(args, "center_height", None)
    if free_mode and height is not None:      # board is the world: the board did not have to be aligned, the frame moves to the view
        origin, psi = recentre_world(out, height, getattr(args, "view_margin_px", 90.0))
        cam = out["cameras"][0]
        out["calibration"]["world_origin"] = {"view_centre_height_m": float(height), "in_board_frame_xy": [float(v) for v in origin],
                                              "x_heading_in_board_frame_deg": float(psi)}
        say("")
        say("=== WORLD MOVED TO THE CAMERA VIEW (the written file; everything above is in the frame of the first board) ===")
        say("  (0, 0) = middle of the usable view at z = %.2f m: it was at x %+.3f y %+.3f m of the board frame; +x = the "
            "picture's right side (was heading %+.1f deg); the floor stays z = 0" % (height, origin[0], origin[1], psi))
        say("  %s now at x %+.3f  y %+.3f  z %.3f m. Mark the new origin: the floor point at x %+.3f y %+.3f m from the first "
            "board's centre (board axes)" % (cam["name"], *cam["position"], origin[0], origin[1]))
    os.makedirs(args.out, exist_ok=True)
    # the pose file goes where the profiles read it (config/localization/calibration/); with an explicit --out (the tests, a trial)
    # it stays next to the report
    pose_dir = cc.RESULT_DIR if os.path.abspath(args.out) == os.path.abspath(cc.OUT_DIR) else args.out
    os.makedirs(pose_dir, exist_ok=True)
    path = os.path.join(pose_dir, "cameras_calibrated.yaml")
    with open(path, "w") as f:
        f.write("# written by localization/calibration/calibrate_environment.py - read by the camera and EKF steps of ./docker/scripts/swarm_up.sh (profiles real-camera, real-mocap-camera): %s\n"
                % path)
        yaml.safe_dump(out, f, sort_keys=False)
    with open(os.path.join(args.out, "environment_report.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    # debug images: detected vs reprojected board corners
    for k, r in results.items():
        for name, ps in r["per_station"].items():
            img = cv2.cvtColor(ps["frames"][0], cv2.COLOR_GRAY2BGR)
            proj, _ = cv2.projectPoints(ps["world"].reshape(-1, 1, 3), r["rvec"], r["tvec"], r["K"], r["dist"])
            for p, q in zip(ps["px"], proj.reshape(-1, 2)):
                cv2.circle(img, (int(round(p[0])), int(round(p[1]))), 9, (0, 255, 0), 2)
                cv2.circle(img, (int(round(q[0])), int(round(q[1]))), 3, (0, 0, 255), -1)
            cv2.imwrite(os.path.join(args.out, "check_cam%d_%s.jpg" % (k, name)), img)
    say("")
    say("wrote %s" % path)
    say("report: %s    check images: %s" % (os.path.join(args.out, "environment_report.txt"),
                                           os.path.join(args.out, "check_cam*_*.jpg (green = detected, red = reprojected)")))
    say("use it:  ./docker/scripts/swarm_up.sh real_camera <drones>  reads %s%s" % (
        path, " (corner_grow_px %.2f, marker size scale %.4f from it)" % (
            cal_marker["corner_grow_px"], cal_marker.get("size_scale", 1.0)) if cal_marker else ""))
    return dict(results=results, marker_rows=marker_rows, marker=cal_marker, path=path)


# =====================================================================================================
# plan
# =====================================================================================================
def plan(args, log=print):
    board, meta = cc.load_board(args.board)
    bw, bh = board.size_m
    cams = load_cameras(args.cameras_file)["cameras"]
    log("board %s" % board.describe())
    log("nominal cameras from %s\n" % args.cameras_file)
    for z in (0.0, 1.0):
        R, t = cc.board_to_world(bw, bh, (args.board_xy[0], args.board_xy[1]), z, args.board_yaw)
        for cam in cams:
            m = CameraModel(cam["K"], cam["R_wc"], cam["c"])
            pts = board.corner_xyz() @ R.T + t
            uv, dep = m.project(pts)
            ok = (uv[:, 0] > 5) & (uv[:, 0] < cam["width"] - 5) & (uv[:, 1] > 5) & (uv[:, 1] < cam["height"] - 5) & (dep > 0)
            sq = board.square_m * cam["K"][0, 0] / float(np.mean(dep))
            cell = getattr(board, "marker_m", board.square_m) * cam["K"][0, 0] / float(np.mean(dep)) / 7.0
            log("board centre (%.2f, %.2f, z=%.1f): %s sees %d/%d corners, range %.2f m, square %.0f px, marker cell %.1f px %s" % (
                args.board_xy[0], args.board_xy[1], z, cam["name"], ok.sum(), len(ok), float(np.mean(dep)), sq, cell,
                "" if (ok.all() and sq >= 22) else "  <- move the board / use a larger one (need all corners, >= 22 px squares)"))
    log("\nStations: floor (z = 0) at the room centre, then the same sheet raised on a box at 0.5 and 1.0 m, "
        "and moved 0.5 m to each side: at least 3 stations; the sheet must be FLAT and level.")


def add_height_arguments(p):
    p.add_argument("--height-tol-mm", type=float, default=HEIGHT_TOL_MM,
                   help="raised placements: use the typed height if the board's own estimate agrees this well (default %(default)s)")
    p.add_argument("--height-sigma-mm", type=float, default=HEIGHT_SIGMA_MM,
                   help="raised placements: accuracy of the typed height, its weight in the camera solve (default %(default)s)")
    p.add_argument("--ignore-heights", action="store_true", help="solve without the typed heights of the raised placements")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p):
        p.add_argument("--board", default=DEFAULT_BOARD, help="board .yaml from generate_charuco.py")
        p.add_argument("--out", default=cc.OUT_DIR, help="sessions, report, check pictures (default localization/calibration/output); with the default, cameras_calibrated.yaml goes to config/localization/calibration/")

    p = sub.add_parser("plan", help="what the nominal cameras would see of the board")
    common(p)
    p.add_argument("--cameras-file", default=DEFAULT_CAMERAS)
    p.add_argument("--board-xy", type=float, nargs=2, default=[0.0, 0.0])
    p.add_argument("--board-yaw", type=float, default=0.0)

    p = sub.add_parser("capture", help="grab frames of one board station from the cameras")
    common(p)
    p.add_argument("--session", required=True)
    p.add_argument("--station", required=True, help="name of this board placement")
    p.add_argument("--board-xy", type=float, nargs=2, required=True, metavar=("X", "Y"), help="board centre in the world [m]")
    p.add_argument("--board-z", type=float, default=0.0, help="height of the sheet above the floor [m]")
    p.add_argument("--board-yaw", type=float, default=0.0, help="heading of the sheet's top edge (0 = +y, 90 = -x)")
    p.add_argument("--cameras", type=int, nargs="+", default=[1, 2])
    p.add_argument("--device1")
    p.add_argument("--device2")
    p.add_argument("--frames", type=int, default=15)
    p.add_argument("--focus", type=int, default=0, help="the locked focus used for the intrinsics")
    p.add_argument("--exposure", type=int, default=None)
    p.add_argument("--gain", type=int, default=None)

    p = sub.add_parser("solve", help="camera poses + marker bias from the stored stations")
    common(p)
    p.add_argument("--session", required=True)
    p.add_argument("--cameras-file", default=DEFAULT_CAMERAS, help="nominal poses (start values and comparison)")
    p.add_argument("--intrinsics-dir", nargs="+", default=["~/.magis/cameras", cc.LENS_DIR, cc.OUT_DIR])
    p.add_argument("--square-mm", type=float, help="measured square size of the printed board")
    p.add_argument("--marker-mm", type=float, help="measured size of the test marker")
    p.add_argument("--marker-size", type=float, default=0.06, help="drone marker size [m] for the visibility table")
    add_height_arguments(p)

    args = ap.parse_args()
    if args.cmd == "plan":
        plan(args)
    elif args.cmd == "capture":
        sys.exit(capture(args))
    else:
        solve(args)


if __name__ == "__main__":
    main()
