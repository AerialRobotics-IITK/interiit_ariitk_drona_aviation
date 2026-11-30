#!/usr/bin/env python3
"""cameras_mocap.yaml for the Jetson camera, fitted from flights (no board session needed).

Why this works: in real_mocap_camera the EKF track is in the camera's world W (the board of calibration/output/cameras_calibrated.yaml)
and the mocap sees the SAME drone in its own frame M. Both are gravity aligned (z up), so W -> M is a yaw rotation plus a shift:

    p_M = Rz(psi) p_W + (tx, ty, tz)

psi, tx, ty come from a least-squares fit of the EKF xy track to the mocap xy track while the drone is in the air (mocap z > 0.35 m).
tz is NOT fitted: the drone's z difference (~0.1 m) is the mocap body origin against the point the EKF gives (base_link), which cannot
be told from a floor offset with a flying drone; the mocap camera body and the vision camera height agree to < 1 cm, so tz = 0.
The camera pose in M (what analyze.py wants) is then   R_wc_M = Rz(psi) R_wc_W,   c_M = Rz(psi) c_W + t.

Run in the container (needs rclpy for the bag reader):
  docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v $PWD:$PWD -w $PWD magis-sim:foxy bash -c \
    "source /opt/ros/foxy/setup.bash && source install/setup.bash && python3 tmp/mocap_align_from_flights.py [--write]"
"""
import argparse
import datetime
import os
import sys

import numpy as np
import yaml

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(WS, "src", "magis_bringup", "analysis"))
import bag_reader as br  # noqa: E402

RUNS = [("20261130_004118", [1, 4]), ("20261130_004355", [1, 4]), ("20261130_004615", [1, 4]),
        ("20261130_005009", [1, 4]), ("20261130_005542", [1, 4]), ("1", [3])]
CASE = os.path.join(WS, "analysis", "real_mocap_camera")
CAL = os.path.join(WS, "calibration", "output", "cameras_calibrated.yaml")
OUT = os.path.join(WS, "calibration", "output", "cameras_mocap.yaml")
Z_AIR = 0.35
MIN_AIR = 1000        # drone-runs with fewer in-air samples (a short flight over a small area) cannot pin the yaw: left out


def quat_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fit_yaw(a, b):
    """b ~ Rz(psi) a + t, xy only (rigid, scale 1). -> psi [rad], t (2,), residual rms."""
    ma, mb = a.mean(0), b.mean(0)
    A, B = a - ma, b - mb
    psi = np.arctan2((A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]).sum(), (A * B).sum())
    R = np.array([[np.cos(psi), -np.sin(psi)], [np.sin(psi), np.cos(psi)]])
    res = B - A @ R.T
    return psi, mb - R @ ma, float(np.sqrt((res ** 2).sum(1).mean()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true", help="write calibration/output/cameras_mocap.yaml (else only print)")
    a = ap.parse_args()
    with open(os.path.join(WS, "src", "localization_eval", "config", "eval.yaml")) as f:
        off = np.array(yaml.safe_load(f)["truth"]["body_to_base_m"], float)   # base_link in the mocap body axes (same as analyze.py)
    rows, A_all, B_all = [], [], []
    for run, drones in RUNS:
        topics = []
        for k in drones:
            topics += ["/ekf2/drone%d/odom" % k, "/real/mocap/drone%d/pose" % k]
        data, *_ = br.read_bag(os.path.join(CASE, run, "bag"), topics)
        for k in drones:
            if "/ekf2/drone%d/odom" % k not in data or "/real/mocap/drone%d/pose" % k not in data:
                print("skipped %s drone%d: no EKF or mocap topic in the bag" % (run, k))
                continue
            e, m = data["/ekf2/drone%d/odom" % k], data["/real/mocap/drone%d/pose" % k]
            fe, fm = e["f"], m["f"]
            if (np.interp(e["t"], m["t"], m["f"]["pose.position.z"]) > Z_AIR).sum() < MIN_AIR:
                print("skipped %s drone%d: in the air for fewer than %d samples (yaw not determined)" % (run, k, MIN_AIR))
                continue
            pe = np.c_[fe["pose.pose.position.x"], fe["pose.pose.position.y"]]
            pm = np.c_[[np.interp(e["t"], m["t"], fm["pose.position." + c]) for c in "xyz"]].T
            q = np.c_[[np.interp(e["t"], m["t"], fm["pose.orientation." + c]) for c in "xyzw"]].T
            pb = pm + np.einsum("nij,j->ni", np.array([quat_R(*qq / np.linalg.norm(qq)) for qq in q]), off)   # mocap point = base_link
            fly = pm[:, 2] > Z_AIR
            psi, t, rms = fit_yaw(pe[fly], pb[fly, :2])
            rows.append((run, k, int(fly.sum()), np.degrees(psi), t[0], t[1], rms))
            step = max(1, int(fly.sum() // 3000))                                  # equal weight per drone-run in the pooled fit
            A_all.append(pe[fly][::step])
            B_all.append(pb[fly, :2][::step])
    print("%-17s %5s %7s %10s %8s %8s %9s" % ("run", "drone", "n_air", "yaw [deg]", "tx [m]", "ty [m]", "rms [cm]"))
    for r in rows:
        print("%-17s %5d %7d %10.2f %8.3f %8.3f %9.2f" % (r[0], r[1], r[2], r[3], r[4], r[5], 100 * r[6]))
    psi, t, rms = fit_yaw(np.vstack(A_all), np.vstack(B_all))
    yaws = np.array([r[3] for r in rows])
    txy = np.array([[r[4], r[5]] for r in rows])
    print("\nPOOLED: yaw %.2f deg (per drone-run %.2f .. %.2f, std %.2f)   t = (%.3f, %.3f) m (std %.1f / %.1f mm)   rms %.2f cm" % (
        np.degrees(psi), yaws.min(), yaws.max(), yaws.std(), t[0], t[1], 1e3 * txy[:, 0].std(), 1e3 * txy[:, 1].std(), 100 * rms))
    with open(CAL) as f:
        cam = yaml.safe_load(f)["cameras"][0]
    Rw, cw = np.array(cam["R_wc"], float).reshape(3, 3), np.array(cam["position"], float)
    Rz = np.array([[np.cos(psi), -np.sin(psi), 0], [np.sin(psi), np.cos(psi), 0], [0, 0, 1.0]])
    tM = np.array([t[0], t[1], 0.0])
    R_m, c_m = Rz @ Rw, Rz @ cw + tM
    cdata, *_ = br.read_bag(os.path.join(CASE, "20261130_005542", "bag"), ["/real/mocap/camera/pose"])
    cb = np.median(np.c_[[cdata["/real/mocap/camera/pose"]["f"]["pose.position." + c] for c in "xyz"]].T, axis=0)
    print("camera in the mocap frame: %s   (mocap camera BODY median %s: difference %s mm)" % (c_m.round(3), cb.round(3), (1e3 * (c_m - cb)).round(0)))
    if not a.write:
        print("(dry run: nothing written; add --write)")
        return
    out = {
        "intrinsics": {"width": 1920, "height": 1080},
        "cameras": [{"index": 1, "name": "cam1", "position": [float(v) for v in c_m],
                     "R_wc": [float(v) for v in R_m.ravel()],
                     "intrinsics": cam["intrinsics"]}],       # inline, like cameras_calibrated.yaml: no dependence on ~/.magis in a container
        "mocap": {
            "frame": "mocap", "tool": "tmp/mocap_align_from_flights.py (flight fit, NOT mocap_board_align.py)",
            "date": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "method": "yaw + xy shift fitted EKF xy -> mocap xy of the base_link, drone in the air; tz = 0 (not observable)",
            "base_cameras_file": CAL, "yaw_W_to_M_deg": float(np.degrees(psi)),
            "t_W_to_M": [float(v) for v in tM],
            "runs": ["%s drone%d" % (r[0], r[1]) for r in rows],
            "yaw_per_run_min_max_deg": [float(yaws.min()), float(yaws.max())],
            "rmse_xy_cm": float(100 * rms),
            "camera_body_median_in_mocap": [float(v) for v in cb],
            "warnings": ["fitted from flights of the same EKF it is used to judge: the camera body position check (< 3 cm) is the "
                         "independent part; redo with mocap_board_align.py when a board session with the mocap exists"],
        },
    }
    with open(OUT, "w") as f:
        f.write("# camera pose in the MOCAP frame for the Jetson camera (cameras_calibrated.yaml = board world W, rotated/shifted into M).\n"
                "# Written by tmp/mocap_align_from_flights.py. analyze.py puts the mocap into the camera's world with it. The old C920 file is in\n"
                "# calibration/output/old_c920_pose/cameras_mocap.yaml.\n")
        yaml.safe_dump(out, f, sort_keys=False)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
