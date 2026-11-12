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
    python3 calibrate_environment.py solve   --session room1    # camera poses, report, cameras_calibrated.yaml

`capture` grabs frames from both cameras (/dev/cam1, /dev/cam2 or --device1/--device2) with the focus locked at the value
used for the intrinsics. `solve` needs the intrinsics of both cameras (calibrate_intrinsics.py): ~/.magis/cameras/camN_c920.yaml
or output/camN_c920.yaml. The result `output/cameras_calibrated.yaml` is a drop-in `cameras_file:=` for `make aruco`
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

sys.path.insert(0, os.path.join(cc.REPO, "src", "magis_aruco"))
from magis_aruco.detection import Detector  # noqa: E402
from magis_aruco.geometry import CameraModel, load_cameras, marker_corners_marker  # noqa: E402

DEFAULT_BOARD = os.path.join(cc.BOARD_DIR, "charuco_4x3_50mm_A4.yaml")
DEFAULT_CAMERAS = os.path.join(cc.REPO, "src", "magis_aruco", "config", "cameras_real.yaml")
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
WINDOW = "calibration preview"


def show_frame(frame, det, board, text):
    """Live window: the camera image (scaled to fit) with the detected board corners and a status line."""
    img = frame.copy() if frame.ndim == 3 else cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    n = 0 if det is None else len(det[1])
    total = len(board.corner_xyz())
    if det is not None:
        for p in det[0]:
            cv2.circle(img, (int(round(p[0])), int(round(p[1]))), 6, (0, 255, 0), 2)
    ok = n >= 0.6 * total
    col = (0, 200, 0) if ok else (0, 0, 255)
    h, w = img.shape[:2]
    cv2.rectangle(img, (0, 0), (w, 70), (0, 0, 0), -1)
    cv2.putText(img, "board corners %d / %d  %s" % (n, total, "OK" if ok else "NOT FOUND: whole board must be visible, flat, sharp"),
                (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
    cv2.putText(img, text, (15, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    scale = min(1.0, 1280.0 / w, 800.0 / h)
    if scale < 1.0:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    cv2.imshow(WINDOW, img)
    return n


def live_preview(cap, board, text):
    """Show the camera until SPACE / Enter (True) or q / Esc (False)."""
    while True:
        frame, gray = cc.grab_gray(cap, 1)
        if frame is None:
            continue
        show_frame(frame, board.detect(gray), board, text)
        key = cv2.waitKey(30) & 0xFF
        if key in (32, 13):
            return True
        if key in (ord("q"), 27):
            return False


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
    for k in cams:
        dev = cc.resolve_device(k, devs.get(k))
        cap = cc.open_camera(dev, getattr(args, "width", 1920), getattr(args, "height", 1080), 30, "MJPG", focus=args.focus, exposure=args.exposure, gain=args.gain,
                             log=log)
        d = os.path.join(station_dir, "cam%d" % k)
        os.makedirs(d, exist_ok=True)
        for old in glob.glob(os.path.join(d, "*.png")):
            os.remove(old)
        n_ok, counts = 0, []
        show = getattr(args, "preview", False) and cc.have_display()
        if show:
            if not live_preview(cap, board, "cam%d %s: SPACE = capture, q = quit" % (k, dev)):
                cap.release()
                raise SystemExit("aborted")
        for i in range(args.frames):
            frame, gray = cc.grab_gray(cap, 2)
            if frame is None:
                continue
            det = board.detect(gray)
            if show:
                show_frame(frame, det, board, "capturing %d/%d - keep the board still" % (i + 1, args.frames))
            counts.append(0 if det is None else len(det[1]))
            cv2.imwrite(os.path.join(d, "frame_%03d.png" % i), frame)
            n_ok += det is not None
            time.sleep(0.05)
        cap.release()
        if show:
            cv2.destroyAllWindows()
            cv2.waitKey(1)
        total = len(board.corner_xyz())
        log("cam%d (%s): board found in %d / %d frames, %.0f of %d corners on average" % (
            k, dev, n_ok, args.frames, float(np.mean(counts)) if counts else 0, total))
        if n_ok < max(3, args.frames // 2):
            log("  WARNING: cam%d hardly sees the board. Closer / larger board, or turn the camera toward it. "
                "Run `plan` to see what to expect." % k)
            rc = 1
    with open(os.path.join(station_dir, "station.yaml"), "w") as f:
        yaml.safe_dump(info, f, sort_keys=False)
    log("station '%s' stored in %s" % (args.station, station_dir))
    return rc


# =====================================================================================================
# Stations: solve
# =====================================================================================================
def load_intrinsics(index, dirs, size, log):
    for d in dirs:
        p = os.path.join(os.path.expanduser(d), "cam%d_c920.yaml" % index)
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
    if args.square_mm:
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
            world_all.append(world)
            img_all.append(px)
            log("  cam%d / %-10s: %2d/%d corners, %d frames, corner jitter %.3f px" % (
                k, s["name"], len(ids), len(xyz), used, spread))
        if not world_all:
            continue
        K, dist, ifile, iextra = load_intrinsics(k, args.intrinsics_dir, size, log)
        nom = nominal.get(k)
        res = solve_pose(np.vstack(world_all), np.vstack(img_all), K, dist,
                         nom["R_wc"] if nom else None, nom["c"] if nom else None, log)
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
                                        corner_rows=det_u - exp_u))
    if not results:
        raise SystemExit("the board was not found in any station: nothing to solve. Look at the stored frames in %s "
                         "(whole board visible, flat, sharp, lit; camera looking down at it) and capture again." % session_dir)
    return finish(args, results, marker_rows, stations, board, test, log)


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


def finish(args, results, marker_rows, stations, board, test, log):
    lines = []

    def say(t=""):
        lines.append(t)
        log(t)

    say("")
    say("=== camera poses in the room (world: ENU, origin = floor centre, x breadth, y cam1 -> cam2, z up) ===")
    zs = sorted({round(float(s["board_z"]), 3) for s in stations})
    if len(stations) == 1 and len(results) == 1:
        say("[note] one station: the roof HEIGHT is reliable (it comes from the board's size); x / y / tilt can be ~1-2 cm ambiguous: "
            "add a station with the board on a table for those.")
    if zs[-1] - zs[0] < 0.4:
        say("[WARN] all stations are at the same height (z = %s m). One flat board seen from 4 m leaves the camera's tilt and "
            "position partly ambiguous: the pose can be several cm off while the 1-sigma below still looks small. Add stations "
            "with the board raised by >= 0.5 m (a box, a table), and shifted sideways." % ", ".join("%.2f" % z for z in zs))
    elif len(stations) < 3:
        say("[note] %d stations: three or more (different heights, different places) make the pose robust." % len(stations))
    out_cams = []
    for k, r in sorted(results.items()):
        c, R = r["c"], r["R_wc"]
        tilt, az, img_right = optical_axis_summary(R)
        say("cam%d: ROOF HEIGHT (camera above the floor) = %.3f m" % (k, c[2]))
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
        nom = r.get("nominal")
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
        1e3 * (args.marker_size or 0.05)))
    ms = args.marker_size or 0.05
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
    cal_marker = {}
    if marker_rows and test:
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
        if (grow < 0 or grow > 1.0):
            say("   [WARN] a corner bias outside 0..1 px is unusual: check the sheet was printed 100 % and the test marker "
                "was measured (--marker-mm)")
    elif test:
        say("")
        say("test marker not detected in any station: no corner-bias estimate (the marker needs >= 16 px; closer station)")

    # outputs
    out = {"intrinsics": {"width": int(next(iter(results.values()))["size"][0]),
                          "height": int(next(iter(results.values()))["size"][1])},
           "cameras": out_cams,
           "calibration": {"tool": "calibration/calibrate_environment.py", "date": time.strftime("%Y-%m-%d %H:%M:%S"),
                           "session": args.session, "stations": [s["name"] for s in stations],
                           "board": board.describe(),
                           "reprojection_rms_px": {"cam%d" % k: round(r["rms"], 4) for k, r in results.items()},
                           "position_sigma_mm": {"cam%d" % k: [round(1e3 * float(v), 2) for v in r["sigma_c"]]
                                                 for k, r in results.items()}}}
    if cal_marker:
        out["marker"] = cal_marker
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, "cameras_calibrated.yaml")
    with open(path, "w") as f:
        f.write("# written by calibration/calibrate_environment.py - use with: make aruco ARGS=\"cameras_file:=%s\"\n"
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
    say("use it:  make aruco 2 ARGS=\"cameras_file:=%s%s\"" % (
        path, " corner_grow_px:=%.2f" % cal_marker["corner_grow_px"] if cal_marker else ""))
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


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    def common(p):
        p.add_argument("--board", default=DEFAULT_BOARD, help="board .yaml from generate_charuco.py")
        p.add_argument("--out", default=cc.OUT_DIR)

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
    p.add_argument("--intrinsics-dir", nargs="+", default=["~/.magis/cameras", cc.OUT_DIR])
    p.add_argument("--square-mm", type=float, help="measured square size of the printed board")
    p.add_argument("--marker-mm", type=float, help="measured size of the test marker")
    p.add_argument("--marker-size", type=float, default=0.05, help="drone marker size [m] for the visibility table")

    args = ap.parse_args()
    if args.cmd == "plan":
        plan(args)
    elif args.cmd == "capture":
        sys.exit(capture(args))
    else:
        solve(args)


if __name__ == "__main__":
    main()
