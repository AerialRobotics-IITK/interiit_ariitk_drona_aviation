#!/usr/bin/env python3
"""Is the camera's z error a constant, linear or quadratic? Measure, then fit.

Put ONE marker at several KNOWN heights (floor, box, table, ...; spread over the picture too), type the true height of the marker's
printed surface above the floor each time, the tool averages /raw_aruco_detection/droneK/odom for a few seconds. Then it fits the
range error (measured camera->marker distance minus the true one) against the true distance d:

    constant  e = a                 camera height / floor offset
    linear    e = a + b d           b = marker size wrong: true size = configured / (1 + b)
    quadratic e = a + b d + c d^2   c = detector corner bias: extra corner_grow_px ~= c * f * size

Run inside the running camera container (make camera, profile real-camera):
    docker exec -it magis-camera bash -c "source install/setup.bash && python3 tmp/z_offset_fit.py --id 4"
Points are saved to tmp/z_offset_<id>.csv of the repo; --fit-only re-fits a saved file. Each point is the MEDIAN of its readings after
throwing out false detections (readings more than 10 cm from the median: another marker misread as K, a second marker K in view).
"""
import argparse
import csv
import math
import os
import time

import numpy as np
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MARKER_DZ = 0.032   # m, the raw detection reports base_link = the marker plane minus this (aruco_detection/geometry.py MARKER_DZ)


def camera(cfile):
    c = yaml.safe_load(open(cfile))["cameras"][0]
    return np.array(c["position"], float), float(c["intrinsics"]["fx"])


def sample(topic, secs):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("z_offset_fit")
    pts = []
    sub = node.create_subscription(Odometry, topic, lambda m: pts.append(
        (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)), qos_profile_sensor_data)
    t = time.time()
    while time.time() - t < secs:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(sub)
    node.destroy_node()
    return np.array(pts)


def fit(rows, cam, fx, size_m, grow):
    p = np.array([[r["x"], r["y"], r["z"]] for r in rows])
    zt = np.array([r["z_true"] for r in rows])
    v = p - cam
    dm = np.linalg.norm(v, axis=1)                       # measured range
    d = (cam[2] - zt) / (-v[:, 2] / dm)                  # true range along the same ray (the direction is right, only the scale is off)
    e = dm - d
    print("\n%-4s %-8s %-8s %-8s %-9s %-9s" % ("#", "z_true", "z_meas", "dz", "d_true", "range err"))
    for i, r in enumerate(rows):
        print("%-4d %+8.3f %+8.3f %+8.3f %9.3f %+9.3f" % (i + 1, zt[i], p[i, 2], p[i, 2] - zt[i], d[i], e[i]))
    n = len(rows)
    print("\nfits of the range error e(d) [m], d = true camera->marker distance:")
    res = {}
    for name, deg in (("constant ", 0), ("linear   ", 1), ("quadratic", 2)):
        if n < deg + 2:
            print("  %s needs at least %d points (have %d)" % (name, deg + 2, n))
            continue
        A = np.vander(d, deg + 1, increasing=True)
        coef, *_ = np.linalg.lstsq(A, e, rcond=None)
        rms = math.sqrt(np.mean((A @ coef - e) ** 2))
        res[deg] = (coef, rms)
        print("  %s %s   rms %.1f mm" % (name, "  ".join("%s=%+.4f" % (k, c) for k, c in zip("abc", coef)), rms * 1e3))
    if not res:
        return
    lo = min(r[1] for r in res.values())
    best = min(k for k in res if res[k][1] <= lo + 0.003)   # the simplest model within 3 mm rms of the best (noise floor)
    print("\nbest: %s" % ["CONSTANT offset", "LINEAR (scale)", "QUADRATIC"][best])
    if d.max() - d.min() < 0.5:
        print("  [WARN] the true ranges span only %.2f m: add points at very different heights (floor, 0.5 m, 1 m, 1.5 m)" % (d.max() - d.min()))
    coef = res[best][0]
    if best >= 1:
        b = coef[1]
        print("  marker size: the detector acts as if the marker were %.1f mm; configured %.1f mm -> try drone_marker_cm: %.2f"
              % (size_m * 1e3 / (1 + b), size_m * 1e3, size_m * 100 / (1 + b)))
    if best == 2:
        c = coef[2]
        print("  corner bias: corner_grow_px %.2f + %.2f = %.2f (only trust it with points over a 1 m+ range span)"
              % (grow, c * fx * size_m, grow + c * fx * size_m))
    if best == 0:
        print("  constant: the camera height is off by %+.3f m along the ray -> z reads %+.3f m wrong everywhere" % (coef[0], -coef[0]))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--id", type=int, required=True, help="marker id (drone K)")
    ap.add_argument("--secs", type=float, default=4.0)
    ap.add_argument("--cameras-file", default=os.path.join(REPO, "calibration", "output", "cameras_calibrated.yaml"))
    ap.add_argument("--marker-cm", type=float, help="the size the detector runs with (default: drone_marker_cm of markers.yaml)")
    ap.add_argument("--corner-grow", type=float, default=1.06, help="corner_grow_px the detector runs with")
    ap.add_argument("--fit-only", action="store_true")
    a = ap.parse_args()
    if a.marker_cm is None:
        a.marker_cm = float(yaml.safe_load(open(os.path.join(REPO, "src", "magis_bringup", "config", "markers.yaml")))["drone_marker_cm"])
    cam, fx = camera(a.cameras_file)
    out = os.path.join(REPO, "tmp", "z_offset_%d.csv" % a.id)
    rows = []
    if os.path.exists(out):
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(out))]
        print("%d saved point(s) in %s (delete the file to start over)" % (len(rows), out))
    print("camera at (%.3f, %.3f, %.3f), fx %.1f, marker %.1f cm, corner_grow_px %.2f" % (*cam, fx, a.marker_cm, a.corner_grow))
    if not a.fit_only:
        topic = "/raw_aruco_detection/drone%d/odom" % a.id
        print("place marker %d, type the TRUE height of the MARKER's printed surface above the floor [m] (on a drone: the top of the\n"
              "marker on the drone, not the drone centre; a bare marker flat on the floor: 0). Enter = fit and quit" % a.id)
        while True:
            s = input("\ntrue z [m]: ").strip()
            if not s:
                break
            pts = sample(topic, a.secs)
            if len(pts) < 5:
                print("  only %d readings on %s: marker in view? (not saved)" % (len(pts), topic))
                continue
            med = np.median(pts, axis=0)
            good = np.linalg.norm(pts - med, axis=1) < 0.10
            if good.sum() < 5:
                print("  readings scattered (%d of %d near the median): keep the marker still, nothing else with id %d in view (not saved)"
                      % (good.sum(), len(pts), a.id))
                continue
            if (~good).any():
                print("  [!] %d of %d readings thrown out as false detections (e.g. z %+.2f): is a second marker %d in view?"
                      % ((~good).sum(), len(pts), pts[~good][0, 2], a.id))
            pts = pts[good]
            m, sd = np.median(pts, axis=0), pts.std(axis=0)
            m[2] += MARKER_DZ                 # base_link -> marker plane, so it compares with the typed marker height
            rows.append({"z_true": float(s), "x": m[0], "y": m[1], "z": m[2]})
            print("  %d readings: marker at x %+.3f y %+.3f z %+.3f (std %.3f)  -> dz %+.3f   (drone base_link z %+.3f)"
                  % (len(pts), *m, sd[2], m[2] - float(s), m[2] - MARKER_DZ))
            os.makedirs(os.path.dirname(out), exist_ok=True)
            with open(out, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=["z_true", "x", "y", "z"])
                w.writeheader()
                w.writerows(rows)
    if rows:
        fit(rows, cam, fx, a.marker_cm / 100.0, a.corner_grow)


if __name__ == "__main__":
    main()
