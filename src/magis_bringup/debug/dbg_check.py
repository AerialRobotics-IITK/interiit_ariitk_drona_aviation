#!/usr/bin/env python3
"""Live health check of one part of the real/simulated setup, independent of any profile (used by `make cam_check`, `mocap_check`,
`drones_check_live`, `doctor`; see src/magis_bringup/debug/README.md). Runs INSIDE the container (it knows our message types).

  dbg_check.py camera  [--env real|gazebo] [--ids 1,2]        camera picture, camera_info, ArUco detection (markers in view, raw odom)
  dbg_check.py mocap   [--bodies camera,drone1,...]           every mocap body: rate, position, empty slot?, stale?
  dbg_check.py drones  [--ids 1,2]                            magisros of each drone: connected, ok_to_arm, imu/attitude/altitude rates
  dbg_check.py doctor  [--env ...] [--ids ...] [--bodies ...] every group above + EKF + /droneK/odom, ONE snapshot, exit code 1 if
                                                              something required is missing   (--seconds N: sampling time, default 4)

Options: --once N = print one snapshot after N seconds and exit (exit code 1 when a required topic is not flowing).
Every row says WHY a topic is not flowing: NO PUBLISHER (nobody advertises it: step not running / wrong ROS_DOMAIN_ID) or SILENT (advertised, no
message arrives: wrong QoS / sender stopped).
"""
import argparse
import collections
import math
import os
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

FRESH = 1.5          # s: a topic is "flowing" when its last message is younger than this
WINDOW = 2.0         # s: the rate is measured over this window

GREEN, RED, YELLOW, DIM, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m"


def color(text, c, use):
    return c + text + RESET if use else text


class Row:
    def __init__(self, label, topic, detail=None, required=True, hint="", min_hz=0.0):
        self.label, self.topic, self.detail, self.required, self.hint, self.min_hz = label, topic, detail, required, hint, min_hz
        self.times = collections.deque(maxlen=2000)
        self.msg = None
        self.type = None
        self.sub = None

    def rate(self, now):
        return sum(1 for t in self.times if now - t <= WINDOW) / WINDOW

    def age(self, now):
        return now - self.times[-1] if self.times else None


class Checker:
    def __init__(self, title):
        rclpy.init()
        self.node = rclpy.create_node("dbg_check_%d" % (int(time.time() * 1000) % 100000))
        self.rows = []
        self.sections = []          # (title, [rows])
        self.title = title
        self.start = time.time()

    def section(self, title, rows):
        self.sections.append((title, rows))
        self.rows += rows

    def _ensure_subs(self):
        graph = dict(self.node.get_topic_names_and_types())
        for r in self.rows:
            if r.sub is None and r.topic in graph:
                r.type = graph[r.topic][0]
                try:
                    cls = get_message(r.type)
                except Exception:           # message package unknown here
                    r.type = r.type + " (type unknown)"
                    r.sub = False
                    continue
                r.sub = self.node.create_subscription(cls, r.topic, self._cb(r), qos_profile_sensor_data)
        return graph

    @staticmethod
    def _cb(row):
        def cb(msg):
            row.times.append(time.time())
            row.msg = msg
        return cb

    def status(self, r, graph, now):
        """-> (ok, text, color)"""
        age = r.age(now)
        if r.topic not in graph:
            return False, "NO PUBLISHER", RED
        if age is None:
            return False, "SILENT (advertised, no message yet)", YELLOW
        if age > FRESH:
            return False, "STALE (last message %.1f s ago)" % age, RED
        hz = r.rate(now)
        if r.min_hz and hz < r.min_hz:
            return False, "SLOW %.1f Hz (< %.0f)" % (hz, r.min_hz), YELLOW
        return True, "%5.1f Hz" % hz, GREEN

    def render(self, use_color):
        now = time.time()
        graph = self._ensure_subs()
        lines = [color("%s   (ROS_DOMAIN_ID=%s, %.0f s)" % (self.title, os.environ.get("ROS_DOMAIN_ID", "0"), now - self.start), DIM, use_color)]
        bad = []
        for title, rows in self.sections:
            lines.append("")
            lines.append(title)
            for r in rows:
                ok, text, c = self.status(r, graph, now)
                extra = ""
                if ok and r.detail and r.msg is not None:
                    try:
                        extra = r.detail(r.msg)
                    except Exception as e:      # a detail must never kill the check
                        extra = "(detail: %s)" % e
                mark = "ok " if ok else ("-- " if not r.required else "BAD")
                lines.append("  %s %-26s %s  %s%s" % (color(mark, c if r.required or ok else DIM, use_color), r.label,
                                                      color("%-34s" % text, c, use_color), extra, "" if r.required else color("  (optional)", DIM, use_color)))
                if not ok and r.required:
                    bad.append(r)
        lines.append("")
        if bad:
            lines.append(color("%d problem(s):" % len(bad), RED, use_color))
            for r in bad:
                lines.append("  - %s [%s]%s" % (r.label, r.topic, (": " + r.hint) if r.hint else ""))
        else:
            lines.append(color("everything required is flowing", GREEN, use_color))
        return "\n".join(lines), not bad

    def spin(self, seconds):
        end = time.time() + seconds
        last = 0.0
        while rclpy.ok() and time.time() < end:
            if time.time() - last > 0.5:            # topics that appear later are subscribed as soon as they are advertised
                self._ensure_subs()
                last = time.time()
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def run(self, once):
        use_color = sys.stdout.isatty()
        if once is not None:
            self.spin(once)
            text, ok = self.render(use_color)
            print(text)
            return 0 if ok else 1
        try:
            while rclpy.ok():
                self.spin(1.0)
                text, _ = self.render(use_color)
                if use_color:
                    sys.stdout.write("\033[H\033[J")
                print(text + "\n\n(Ctrl-C to stop)", flush=True)
        except KeyboardInterrupt:
            pass
        return 0


# ---- the details shown behind a rate -------------------------------------------------------------------------------------
def d_markers(m):
    ids = sorted(int(x.id) for x in m.markers)
    return ("markers in view: %s" % ids) if ids else "no marker in view (empty list = detector alive)"


def d_odom(m):
    p = m.pose.pose.position
    return "x %+.3f y %+.3f z %+.3f" % (p.x, p.y, p.z)


def d_pose(m):
    p = m.pose.position
    if all(abs(v) < 1e-9 for v in (p.x, p.y, p.z)):
        return "x 0 y 0 z 0   <- EMPTY slot? (body not tracked / not sent)"
    if any(math.isnan(v) for v in (p.x, p.y, p.z)):
        return "NaN position: the body is LOST by the mocap (occluded or not labelled)"
    return "x %+.3f y %+.3f z %+.3f" % (p.x, p.y, p.z)


def d_twist(m):
    v = m.twist.linear
    return "v %+.2f %+.2f %+.2f" % (v.x, v.y, v.z)


def d_state(m):
    flags = [n for n in ("low_battery", "crash", "signal_loss", "calibrating", "mag_calibration_required") if getattr(m, n)]
    s = "connected=%s ok_to_arm=%s armed=%s mode=%s" % (m.connected, m.ok_to_arm, m.armed, m.mode)
    return s + ("  FLAGS: " + ",".join(flags) if flags else "")


def d_alt(m):
    return " ".join("%s=%.2f" % (f, getattr(m, f)) for f in m.get_fields_and_field_types() if isinstance(getattr(m, f), float))


def d_diag(m):
    return ""


# ---- the groups ------------------------------------------------------------------------------------------------------------
def camera_rows(env, ids):
    p = "/gazebo/camera" if env == "gazebo" else "/real/camera"
    img = p + ("/image_raw" if env == "gazebo" else "/image_raw/compressed")
    rows = [
        Row("camera picture", img, min_hz=5, hint="the camera driver is not publishing: is the camera plugged in (make camera, CAM_DEVICE=/dev/videoN), permissions, another program using it?"),
        Row("camera_info", p + "/camera_info", min_hz=1, hint="same container as the picture; check the camera_driver log"),
        Row("aruco detection (markers)", p + "/markers", d_markers, min_hz=2, hint="the detector is not running (it starts with make camera / cam_check) or gets no picture"),
        Row("detector debug picture", p + "/debug_image", required=False, hint="2 Hz picture with the markers drawn in: make cam_check opens it"),
    ]
    rows += [Row("raw detection drone%d" % k, "/raw_aruco_detection/drone%d/odom" % k, d_odom, required=False,
                 hint="marker %d is not in view of the camera, or the raw_pose_node is not running" % k) for k in ids]
    return rows


def mocap_rows(bodies):
    rows = []
    for b in bodies:
        rows.append(Row("%s pose" % b, "/real/mocap/%s/pose" % b, d_pose, min_hz=20,
                        hint="body '%s': is it tracked in QTM and sent by the lab sender (drones:=...)? is the slot name right (body_names in config/real.yaml)? make mocap_probe shows the raw UDP" % b))
        rows.append(Row("%s velocity" % b, "/real/mocap/%s/velocity" % b, d_twist, min_hz=20, hint="same packet as the pose"))
    return rows


def drone_rows(ids):
    rows = []
    for k in ids:
        n = "/drone%d/magisros" % k
        rows += [
            Row("drone%d state" % k, n + "/state", d_state, hint="drone%d not connected: make drones_check (IP/MAC), same WiFi as the drone, only ONE client on its port 23" % k),
            Row("drone%d imu" % k, n + "/imu/data", min_hz=5, hint="the IMU is polled over WiFi (camera.imu_rate in real.yaml); is the drone connected?"),
            Row("drone%d attitude" % k, n + "/attitude", min_hz=5, hint="see imu"),
            Row("drone%d altitude" % k, n + "/altitude", d_alt, hint="see imu"),
            Row("drone%d tof" % k, n + "/tof", required=False, hint="only with a ToF sensor (and TOF=true)"),
        ]
    return rows


def estimator_rows(ids):
    rows = []
    for k in ids:
        rows += [
            Row("ekf drone%d" % k, "/ekf2/drone%d/odom" % k, d_odom, required=False, hint="make ekf_fusion not running, or marker %d not in view" % k),
            Row("odom drone%d" % k, "/drone%d/odom" % k, d_odom, required=False, hint="/droneK/odom is what the controller flies on (EKF or mocap)"),
        ]
    return rows


def ids_of(text):
    return [int(v) for v in str(text).replace(" ", ",").split(",") if v.strip()]


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("camera", "mocap", "drones", "doctor"))
    ap.add_argument("--env", default="real", choices=("real", "gazebo"))
    ap.add_argument("--ids", default="1")
    ap.add_argument("--bodies", default="camera,drone1,drone2,drone3,drone4,charuco")
    ap.add_argument("--once", type=float, default=None)
    ap.add_argument("--seconds", type=float, default=4.0)
    a = ap.parse_args(argv[1:])
    ids = ids_of(a.ids)
    bodies = [b for b in a.bodies.replace(" ", ",").split(",") if b and b != "-"]
    once = a.once
    c = Checker("%s check" % a.what)
    if a.what == "camera":
        c.section("camera + ArUco detection (%s)" % a.env, camera_rows(a.env, ids))
    elif a.what == "mocap":
        c.section("mocap bodies (UDP receiver)", mocap_rows(bodies))
    elif a.what == "drones":
        c.section("drones (magisros)", drone_rows(ids))
    else:
        once = once if once is not None else a.seconds
        c.section("camera + ArUco detection (%s)" % a.env, camera_rows(a.env, ids))
        if a.env == "real":
            c.section("mocap bodies", [r for r in mocap_rows(bodies)])
            for r in c.sections[-1][1]:
                r.required = False
        c.section("drones (magisros)", drone_rows(ids))
        c.section("estimator / odometry", estimator_rows(ids))
    try:
        return c.run(once)
    finally:
        rclpy.try_shutdown() if hasattr(rclpy, "try_shutdown") else rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main(sys.argv))
