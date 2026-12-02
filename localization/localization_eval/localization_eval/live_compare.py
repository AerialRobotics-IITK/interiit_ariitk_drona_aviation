"""live_compare: the EKF of ONE drone against that drone's own mocap body, as numbers that update in place (the vision test, terminal 2).

  ros2 run localization_eval live_compare <drone K> [--config eval.yaml]

  EKF    /ekf2/droneK/odom                 position, velocity, orientation (quaternion) of the drone's base_link, in the frame of the camera pose file
  mocap  /real/mocap/droneK/{pose,velocity}  the mocap body of drone K (same frame: the camera pose in the mocap frame, make mocap_extrinsics)
  difference = EKF - mocap, per number; the orientation also as one angle [deg].

Only this drone is read: drones are never mixed. The numbers are the LATEST value of each side (no interpolation, no time offset): good for
watching, a few mm / mm/s of difference are timing. The exact comparison (time offset, interpolation) is make eval and make report.
"""
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from . import config
from .core import drone_body_truth

BEST_EFFORT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
FRESH_S = 0.5            # a side older than this is shown as missing
ROWS = [("position x", "m", 0, 0), ("position y", "m", 0, 1), ("position z", "m", 0, 2),
        ("velocity x", "m/s", 1, 0), ("velocity y", "m/s", 1, 1), ("velocity z", "m/s", 1, 2),
        ("quaternion x", "", 2, 0), ("quaternion y", "", 2, 1), ("quaternion z", "", 2, 2), ("quaternion w", "", 2, 3)]


def align(q_ref, q):
    """q and -q are the same orientation: flip q to the same side as q_ref (so the differences are meaningful)."""
    return -q if float(np.dot(q_ref, q)) < 0.0 else q


def angle_deg(q_a, q_b):
    """The rotation between two orientations [deg]."""
    d = abs(float(np.dot(q_a, q_b))) / max(np.linalg.norm(q_a) * np.linalg.norm(q_b), 1e-12)
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def table(ekf, mocap):
    """ekf / mocap = (p, v, q) numpy arrays or None -> [(label, unit, ekf value, mocap value, difference)], orientation angle (or None)."""
    rows = []
    q_m = None
    if ekf is not None and mocap is not None:
        q_m = align(ekf[2], mocap[2])
    for label, unit, group, i in ROWS:
        e = None if ekf is None else ekf[group][i]
        m = None if mocap is None else (q_m[i] if group == 2 and q_m is not None else mocap[group][i])
        rows.append((label, unit, e, m, None if e is None or m is None or not (np.isfinite(e) and np.isfinite(m)) else e - m))
    ang = angle_deg(ekf[2], mocap[2]) if ekf is not None and mocap is not None else None
    return rows, ang


class Compare(Node):
    def __init__(self, drone, cfg):
        super().__init__("live_compare_drone%d" % drone)
        self.drone = drone
        tc = cfg["truth"]
        self.offset = np.array(tc["body_to_base_m"], float)
        self.lock = threading.Lock()
        self.ekf = self.pose = self.vel = None          # (time, ...)
        body = config.topic(tc["drone_body"], drone)
        self.topics = (config.topic(cfg["topics"]["ekf"], drone), config.topic(tc["pose_topic"], drone, body=body),
                       config.topic(tc["velocity_topic"], drone, body=body))
        self.create_subscription(Odometry, self.topics[0], self._on_ekf, BEST_EFFORT)
        self.create_subscription(PoseStamped, self.topics[1], self._on_pose, BEST_EFFORT)
        self.create_subscription(TwistStamped, self.topics[2], self._on_vel, BEST_EFFORT)
        self.rates = {"ekf": [], "mocap": []}

    def _tick(self, key):
        now = time.time()
        r = self.rates[key]
        r.append(now)
        while r and now - r[0] > 1.0:
            r.pop(0)

    def _on_ekf(self, m):
        o, v = m.pose.pose, m.twist.twist.linear
        with self.lock:
            self.ekf = (time.time(), np.array([o.position.x, o.position.y, o.position.z]), np.array([v.x, v.y, v.z]),
                        np.array([o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w]))
            self._tick("ekf")

    def _on_pose(self, m):
        o = m.pose
        with self.lock:
            self.pose = (time.time(), np.array([o.position.x, o.position.y, o.position.z]),
                         np.array([o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w]))
            self._tick("mocap")

    def _on_vel(self, m):
        t, a = m.twist.linear, m.twist.angular
        with self.lock:
            self.vel = (time.time(), np.array([t.x, t.y, t.z]), np.array([a.x, a.y, a.z]))

    def latest(self):
        """-> (ekf, mocap, ekf rate, mocap rate, why-not text): ekf / mocap = (p, v, q) or None."""
        now = time.time()
        with self.lock:
            ekf, pose, vel = self.ekf, self.pose, self.vel
            rates = (len(self.rates["ekf"]), len(self.rates["mocap"]))
        e = (ekf[1], ekf[2], ekf[3]) if ekf and now - ekf[0] < FRESH_S else None
        m = None
        if pose and now - pose[0] < FRESH_S:
            v = vel[1] if vel and now - vel[0] < FRESH_S else None
            w = vel[2] if v is not None else None
            p, q, vb, _ = drone_body_truth(pose[1], pose[2], v, w, self.offset)
            m = (p, vb if vb is not None else np.full(3, np.nan), q)
        why = []
        if e is None:
            why.append("no EKF output on %s (marker not in view? ekf_fusion running?)" % self.topics[0])
        if m is None:
            why.append("no mocap pose on %s (drone tracked in QTM? in the lab sender's list?)" % self.topics[1])
        elif m[1] is not None and np.isnan(m[1]).any():
            why.append("no mocap velocity on %s (velocity numbers missing)" % self.topics[2])
        return e, m, rates[0], rates[1], why


def fmt(v, width=11, prec=4, sign=False):
    if v is None or not np.isfinite(v):
        return "-".rjust(width)
    return ("%+*.*f" if sign else "%*.*f") % (width, prec, v)


def render(drone, rows, ang, rates, why, width):
    out = ["\x1b[1mdrone %d\x1b[0m   EKF vs its own mocap body      \x1b[90mdifference = EKF - mocap\x1b[0m" % drone,
           "\x1b[90m%-13s %11s %11s %12s\x1b[0m" % ("", "EKF", "mocap", "difference")]
    for label, unit, e, m, d in rows:
        out.append("%-13s%s%s \x1b[33m%s\x1b[0m %s" % (label, fmt(e), fmt(m), fmt(d, 12, 4, True), unit))
    out.append("orientation difference \x1b[33m%s\x1b[0m deg" % fmt(ang, 6, 2))
    out.append("\x1b[90mEKF %d Hz, mocap %d Hz\x1b[0m" % rates)
    for w in why:
        out.append("\x1b[31m%s\x1b[0m" % w)
    return out


def main(args=None):
    argv = list(sys.argv[1:] if args is None else args)
    if not argv:
        sys.exit(__doc__)
    drone = int(argv[0].replace("drone", ""))
    path = argv[argv.index("--config") + 1] if "--config" in argv else os.path.join(
        __import__("ament_index_python.packages", fromlist=["x"]).get_package_share_directory("magis_config"), "localization", "localization_eval", "eval.yaml")
    cfg = config.load(path)
    rclpy.init()
    node = Compare(drone, cfg)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    sys.stdout.write("\x1b[?25l\x1b[2J")
    try:
        while True:
            time.sleep(0.2)
            e, m, re_, rm, why = node.latest()
            rows, ang = table(e, m)
            lines = render(drone, rows, ang, (re_, rm), why, 80)
            sys.stdout.write("\x1b[H" + "".join(l + "\x1b[K\r\n" for l in lines) + "\x1b[J")
            sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        sys.stdout.write("\x1b[?25h\r\n")
        rclpy.shutdown()


if __name__ == "__main__":
    main()
