#!/usr/bin/env python3
"""Where the MOCAP frame lies in the camera's world frame, from the ChArUco board that carries the mocap rigid body `charuco`.

The camera pose comes from locate_roof_camera.py --board-is-world (config/localization/calibration/cameras_calibrated.yaml): the world W is the board at
placement 1, and every further placement is solved in W (x, y, heading; its height is known). While those placements are captured
the mocap records the board's rigid body B in the mocap frame M (make mocap + make bag). Per placement i:

    T_W_G(i)  =  T_W_M  *  T_M_B(i)  *  T_B_G          G = the board grid: centre of the printed grid, x = right, y = top edge, z up

T_W_M (mocap -> world) and T_B_G (grid on the body) are the same for all placements: one least-squares fit. The floor placements turn
the board about z only, so the HEIGHT of the body origin above the printed surface cannot be seen: measure it (--body-height, m;
QTM's default body origin = the centroid of its balls, so: the mean height of the ball centres above the print).
Needs >= 3 placements with different headings (best 0 / 90 / 180 / 270 deg) at different spots.

    python3 -I mocap_board_align.py --bag logs/hardware/bags/board_calib_<time> --body-height 0.012
        [--calibrated config/localization/calibration/cameras_calibrated.yaml] [--topic /real/mocap/charuco/pose] [--out config/localization/calibration/cameras_mocap.yaml]

Writes config/localization/calibration/cameras_mocap.yaml: the camera pose in the MOCAP frame (T_M_C = T_W_M^-1 * T_W_C), in the format of mocap_extrinsics, so
analyze.py and localization_eval put every mocap pose into the camera's world with it (T_W_M = T_W_C * T_M_C^-1); plus a `mocap:` section
(T_W_M, T_B_G, residual per placement) and output/cameras_mocap_report.txt. If the bag has /real/mocap/camera/pose, the camera body's
pose relative to the optical frame is stored too (`camera_body_in_optical`): a later run can tell from it that the camera or QTM moved.
No ROS needed: the bag (ROS 2 sqlite3) is read directly.
"""
import argparse
import datetime
import glob
import math
import os
import sqlite3
import struct
import sys

import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "output")                      # reports (git-ignored)
RESULT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "config", "localization", "calibration")   # the two camera files the profiles read

SIGMA_POS = 0.002      # m, a placement position (camera solve ~1 mm + mocap < 0.5 mm + the grid on the body)
SIGMA_ROT = 0.2        # deg, a placement heading / tilt
SIGMA_H = 0.001        # m, the measured --body-height
MAX_JITTER = 0.001     # m, a placement whose body moved more than this (std) during its capture is not used
EDGE = 0.3             # s, trimmed from both ends of each capture window (the board settles / is picked up)


# ------------------------------------------------------------------------------------------------ bag (no ROS)
def _bag_files(path):
    path = os.path.expanduser(path)
    if os.path.isfile(path):
        return [path]
    files = sorted(glob.glob(os.path.join(path, "*.db3")))
    if not files:
        raise SystemExit("no .db3 file in %s" % path)
    return files


def _pose_cdr(data):
    """geometry_msgs/PoseStamped CDR -> (header stamp s, p (3,), q xyzw (4,))."""
    data = bytes(data)
    le = data[1] == 1
    e = "<" if le else ">"
    b = data[4:]                                   # after the 4-byte encapsulation header; alignment is relative to here
    sec, nsec, n = struct.unpack_from(e + "iII", b, 0)
    o = 12 + n
    o += (-o) % 8
    v = struct.unpack_from(e + "7d", b, o)
    return sec + nsec * 1e-9, np.array(v[:3]), np.array(v[3:])


def read_poses(bag, topic):
    """-> t (N,) bag receive time [unix s, this PC's clock], p (N,3), q (N,4); None if the topic is not in the bag."""
    ts, ps, qs = [], [], []
    found = False
    for f in _bag_files(bag):
        db = sqlite3.connect(f)
        row = db.execute("SELECT id, type FROM topics WHERE name = ?", (topic,)).fetchone()
        if row:
            found = True
            if not row[1].endswith("PoseStamped"):
                raise SystemExit("%s is %s, expected geometry_msgs/msg/PoseStamped" % (topic, row[1]))
            for t, d in db.execute("SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp", (row[0],)):
                _, p, q = _pose_cdr(d)
                ts.append(t * 1e-9)
                ps.append(p)
                qs.append(q)
        db.close()
    if not found:
        return None
    return np.array(ts), np.array(ps).reshape(-1, 3), np.array(qs).reshape(-1, 4)


# ------------------------------------------------------------------------------------------------ geometry
def T(R, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def inv(M):
    R, t = M[:3, :3], M[:3, 3]
    return T(R.T, -R.T @ t)


def rz(deg):
    return Rotation.from_euler("z", deg, degrees=True).as_matrix()


def grid_in_world(pl):
    """placement (cameras_calibrated.yaml `placements` entry) -> T_W_G: the grid centre on the print, x right, y top edge, z up."""
    return T(rz(pl["board_yaw_deg"]), [pl["board_xy"][0], pl["board_xy"][1], pl["board_z"]])


def mean_pose(p, q):
    R = Rotation.from_quat(q).mean().as_matrix()
    return T(R, np.median(p, axis=0))


def body_height(T_BG):
    """height of the body origin above the printed surface, along the grid normal."""
    return float(inv(T_BG)[2, 3])


# ------------------------------------------------------------------------------------------------ solve
def solve(T_WG, T_MB, h, sigma_pos=SIGMA_POS, sigma_rot=SIGMA_ROT, sigma_h=SIGMA_H):
    """T_WG, T_MB: lists of 4x4 per placement; h: body origin height above the print [m].
    -> dict(T_WM, T_BG, res_mm (N,), res_deg (N,), sigma_WM (6,) [mm x3, deg x3], cost)."""
    n = len(T_WG)
    srot = math.radians(sigma_rot)

    def unpack(x, R0w, R0b):
        Rw = Rotation.from_rotvec(x[0:3]).as_matrix() @ R0w
        Rb = Rotation.from_rotvec(x[6:9]).as_matrix() @ R0b
        return T(Rw, x[3:6]), T(Rb, x[9:12])

    def residual(x, R0w, R0b):
        Twm, Tbg = unpack(x, R0w, R0b)
        r = []
        for Twg, Tmb in zip(T_WG, T_MB):
            P = Twm @ Tmb @ Tbg
            r.extend((P[:3, 3] - Twg[:3, 3]) / sigma_pos)
            r.extend(Rotation.from_matrix(Twg[:3, :3].T @ P[:3, :3]).as_rotvec() / srot)
        r.append((body_height(Tbg) - h) / sigma_h)
        return np.array(r)

    best = None
    for a in range(0, 360, 30):              # QTM's yaw is unknown: try 12 starts
        Rw = rz(a) @ np.eye(3)
        # rotation of the grid on the body from placement 1, then the translations linearly
        Rb = T_MB[0][:3, :3].T @ Rw.T @ T_WG[0][:3, :3]
        A, y = [], []
        for Twg, Tmb in zip(T_WG, T_MB):     # p_W = Rw (R_MB t_BG + t_MB) + t_WM
            A.append(np.hstack([Rw @ Tmb[:3, :3], np.eye(3)]))
            y.append(Twg[:3, 3] - Rw @ Tmb[:3, 3])
        A.append(np.hstack([-Rb.T, np.zeros((3, 3))])[2:3])     # body height prior: (-R_BG^T t_BG)_z = h
        y.append([h])
        sol_t = np.linalg.lstsq(np.vstack(A), np.concatenate(y), rcond=None)[0]
        x0 = np.concatenate([np.zeros(3), sol_t[3:], np.zeros(3), sol_t[:3]])
        s = least_squares(residual, x0, args=(Rw, Rb), method="lm", x_scale="jac", max_nfev=5000)
        if best is None or s.cost < best[0].cost:
            best = (s, Rw, Rb)
    s, Rw, Rb = best
    Twm, Tbg = unpack(s.x, Rw, Rb)
    r = s.fun[:-1].reshape(n, 6)
    res_mm = np.linalg.norm(r[:, :3], axis=1) * sigma_pos * 1e3
    res_deg = np.degrees(np.linalg.norm(r[:, 3:], axis=1) * srot)
    dof = max(1, len(s.fun) - len(s.x))
    scale = max(1.0, float(np.sum(s.fun ** 2) / dof))           # the residuals larger than the assumed sigmas: widen the errors
    cov = np.linalg.pinv(s.jac.T @ s.jac) * scale
    sd = np.sqrt(np.clip(np.diag(cov), 0, None))
    return dict(T_WM=Twm, T_BG=Tbg, res_mm=res_mm, res_deg=res_deg, cost=float(s.cost),
                sigma_WM=np.concatenate([1e3 * sd[3:6], np.degrees(sd[0:3])]))


def check_spread(T_WG):
    """warnings about placements that cannot pin the fit."""
    warn = []
    yaws = np.array([math.degrees(math.atan2(M[1, 0], M[0, 0])) for M in T_WG])
    d = np.abs((yaws[:, None] - yaws[None, :] + 180.0) % 360.0 - 180.0)
    if len(T_WG) < 3:
        warn.append("only %d placement(s) with a mocap pose: 3 or more are needed (4 to 6 recommended)" % len(T_WG))
    if d.max() < 45.0:
        warn.append("the headings differ by %.0f deg at most: turn the board (0 / 90 / 180 / 270 deg) or the grid offset on the "
                    "body is not determined" % d.max())
    xy = np.array([M[:2, 3] for M in T_WG])
    if len(xy) >= 2 and np.ptp(xy, axis=0).max() < 0.5:
        warn.append("the placements are within %.2f m of each other: spread them over the room" % np.ptp(xy, axis=0).max())
    return warn


# ------------------------------------------------------------------------------------------------ main
def windows(placements, bag_t, t, p, q, log):
    """per placement: the body's mean pose in its capture window (trimmed), or a reason why not."""
    out = []
    for pl in placements:
        w = pl.get("capture_time")
        if not w:
            out.append((pl, None, "no capture_time (captured before this version: capture it again)"))
            continue
        a, b = w[0] + EDGE, w[1] - EDGE
        k = (t >= a) & (t <= b)
        if k.sum() < 10:
            where = "the bag covers %s .. %s" % tuple(datetime.datetime.fromtimestamp(v).strftime("%H:%M:%S") for v in bag_t)
            out.append((pl, None, "%d mocap poses in its window %s .. %s (%s)" % (
                k.sum(), *(datetime.datetime.fromtimestamp(v).strftime("%H:%M:%S") for v in (a, b)), where)))
            continue
        jit = float(np.max(np.std(p[k], axis=0)))
        if jit > MAX_JITTER:
            out.append((pl, None, "the body moved during the capture (std %.1f mm > %.1f mm)" % (1e3 * jit, 1e3 * MAX_JITTER)))
            continue
        out.append((pl, mean_pose(p[k], q[k]), "%d poses, std %.2f mm" % (k.sum(), 1e3 * jit)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, help="bag (folder or .db3) recorded during the whole locate_roof_camera.py session")
    ap.add_argument("--body-height", type=float, required=True,
                    help="height of the mocap body ORIGIN above the printed surface of the board [m] (QTM default origin = ball centroid)")
    ap.add_argument("--calibrated", default=os.path.join(RESULT, "cameras_calibrated.yaml"))
    ap.add_argument("--topic", default="/real/mocap/charuco/pose")
    ap.add_argument("--camera-topic", default="/real/mocap/camera/pose")
    ap.add_argument("--out", default=os.path.join(RESULT, "cameras_mocap.yaml"))
    a = ap.parse_args(argv)

    lines = []

    def log(s=""):
        lines.append(s)
        print(s)

    with open(os.path.expanduser(a.calibrated)) as f:
        doc = yaml.safe_load(f)
    placements = doc.get("placements")
    if not placements:
        raise SystemExit("%s has no `placements`: solve the session again with this version (locate_roof_camera.py --session <name> "
                         "--board-is-world --solve-only)" % a.calibrated)
    cam = doc["cameras"][0]
    T_WC = T(np.array(cam["R_wc"], float).reshape(3, 3), np.array(cam["position"], float))
    data = read_poses(a.bag, a.topic)
    if data is None or len(data[0]) == 0:
        raise SystemExit("no %s in %s: was make mocap running and the bag on its ROS domain?" % (a.topic, a.bag))
    t, p, q = data
    log("board body %s: %d poses in the bag; camera session %s, %d placement(s)" % (
        a.topic, len(t), doc.get("calibration", {}).get("session", "?"), len(placements)))
    used = []
    for pl, Tmb, why in windows(placements, (t[0], t[-1]), t, p, q, log):
        log("  %-4s %s heading %+7.1f at (%+.3f, %+.3f): %s" % (
            pl["name"], "ref " if pl.get("reference") else "    ", pl["board_yaw_deg"], *pl["board_xy"], why))
        if Tmb is not None:
            used.append((pl, Tmb))
    T_WG = [grid_in_world(pl) for pl, _ in used]
    T_MB = [Tmb for _, Tmb in used]
    warn = check_spread(T_WG) if T_WG else ["no placement has a mocap pose"]
    if len(used) < 3:
        for w in warn:
            log("[ERROR] " + w)
        raise SystemExit(1)
    r = solve(T_WG, T_MB, a.body_height)
    T_WM, T_BG = r["T_WM"], r["T_BG"]
    T_MC = inv(T_WM) @ T_WC

    rpy = Rotation.from_matrix(T_WM[:3, :3]).as_euler("xyz", degrees=True)
    log("")
    log("=== mocap frame in the world (p_world = R p_mocap + t) ===")
    log("  t   (%+.4f, %+.4f, %+.4f) m      1 sigma (%.1f, %.1f, %.1f) mm" % (*T_WM[:3, 3], *r["sigma_WM"][:3]))
    log("  rpy (%+.3f, %+.3f, %+.3f) deg   1 sigma (%.3f, %.3f, %.3f) deg   (roll/pitch = tilt of the mocap's z against the floor)"
        % (*rpy, *r["sigma_WM"][3:]))
    G_B = inv(T_BG)
    log("  grid on the board body: the body origin is at (%+.1f, %+.1f, %+.1f) mm in the grid frame, axes %.1f deg apart" % (
        *(1e3 * G_B[:3, 3]), np.degrees(np.linalg.norm(Rotation.from_matrix(T_BG[:3, :3]).as_rotvec()))))
    log("")
    log("  per placement residual (world - mocap):")
    for (pl, _), e, d in zip(used, r["res_mm"], r["res_deg"]):
        log("    %-4s %5.1f mm  %5.2f deg%s" % (pl["name"], e, d, "   <- large" if e > 5.0 or d > 0.5 else ""))
    rms = float(np.sqrt(np.mean(r["res_mm"] ** 2)))
    log("  rms %.1f mm, %.2f deg" % (rms, float(np.sqrt(np.mean(r["res_deg"] ** 2)))))
    if rms > 5.0:
        warn.append("residual rms %.1f mm > 5 mm: a board that moved, balls that shifted on the board, a wrong --body-height, or a "
                    "placement solved badly (its own_tilt in the report)" % rms)
    log("")
    log("=== camera (optical frame) in the mocap frame -> %s ===" % a.out)
    log("  position (%+.4f, %+.4f, %+.4f) m" % tuple(T_MC[:3, 3]))

    cam_body = None
    cd = read_poses(a.bag, a.camera_topic)
    if cd is not None and len(cd[0]) > 10:
        T_MK = mean_pose(cd[1], cd[2])
        cam_body = inv(T_MC) @ T_MK          # the camera body in the optical frame: fixed as long as nobody touches the camera or QTM
        jit = float(np.max(np.std(cd[1], axis=0)))
        log("  camera mocap body %s: at (%+.4f, %+.4f, %+.4f) m in the mocap frame (std %.2f mm), %.1f mm from the optical centre"
            % (a.camera_topic, *T_MK[:3, 3], 1e3 * jit, 1e3 * np.linalg.norm(cam_body[:3, 3])))
    else:
        log("  (no %s in the bag: the camera-body check is skipped)" % a.camera_topic)

    for w in warn:
        log("[WARN] " + w)

    out = dict(doc)
    c = dict(cam)
    c["position"] = [float(v) for v in T_MC[:3, 3]]
    c["R_wc"] = [float(v) for v in T_MC[:3, :3].ravel()]
    out["cameras"] = [c]
    out.pop("calibration", None)
    out.pop("placements", None)
    out["mocap"] = {
        "frame": "mocap",
        "tool": "localization/calibration/mocap_board_align.py",
        "date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "bag": os.path.abspath(os.path.expanduser(a.bag)),
        "base_cameras_file": os.path.abspath(os.path.expanduser(a.calibrated)),
        "session": doc.get("calibration", {}).get("session"),
        "board_topic": a.topic,
        "body_height_m": float(a.body_height),
        "time_offset_s": 0.0,        # camera driver and mocap receiver both stamp with this PC's clock
        "world_from_mocap": {"t": [float(v) for v in T_WM[:3, 3]], "q_xyzw": [float(v) for v in Rotation.from_matrix(T_WM[:3, :3]).as_quat()],
                             "sigma_mm_deg": [float(v) for v in r["sigma_WM"]]},
        "board_body_to_grid": {"t": [float(v) for v in T_BG[:3, 3]], "q_xyzw": [float(v) for v in Rotation.from_matrix(T_BG[:3, :3]).as_quat()]},
        "placements": [{"name": pl["name"], "residual_mm": float(e), "residual_deg": float(d)}
                       for (pl, _), e, d in zip(used, r["res_mm"], r["res_deg"])],
        "rmse_mm": rms,
        "warnings": warn,
    }
    if cam_body is not None:
        out["mocap"]["camera_body_in_optical"] = {"t": [float(v) for v in cam_body[:3, 3]],
                                                  "q_xyzw": [float(v) for v in Rotation.from_matrix(cam_body[:3, :3]).as_quat()]}
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    with open(a.out, "w") as f:
        f.write("# camera pose in the MOCAP frame, written by localization/calibration/mocap_board_align.py from the ChArUco board session %s.\n"
                "# The world of the camera (cameras_calibrated.yaml) = world_from_mocap * mocap. Used by analyze.py / localization_eval.\n"
                % out["mocap"]["session"])
        yaml.safe_dump(out, f, sort_keys=False)
    os.makedirs(OUT, exist_ok=True)
    rep = os.path.join(OUT, os.path.splitext(os.path.basename(a.out))[0] + "_report.txt")
    with open(rep, "w") as f:
        f.write("\n".join(lines) + "\n")
    print("wrote %s\n      %s" % (a.out, rep))
    return 0 if rms <= 5.0 else 2


if __name__ == "__main__":
    sys.exit(main())
