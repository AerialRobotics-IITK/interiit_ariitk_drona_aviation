"""ROS 2 node: record desired vs actual trajectory of every drone, evaluate on shutdown.

  desired: /droneK/formation/reference   (published by formation_node every tick while airborne)
  actual:  /droneK/<actual_topic>        (default gz/odom = Gazebo ground truth; odom = mocap-style)

Each desired sample is paired with the actual position/velocity linearly interpolated to the same
stamp (the odom arrives at 100 Hz, the reference at 20 Hz). Rows are written to
<out_dir>/<YYYYmmdd-HHMMSS>/trajectory.csv as they come in; on Ctrl+C the run is evaluated
(report.txt + plots, see evaluation.py). Re-evaluate later with
  python3 -m magis_formation.evaluation <run dir>
"""
import bisect
import csv
import os
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from . import evaluation

ODOM_KEEP = 300              # odom samples kept per drone (3 s at 100 Hz) for interpolation


def stamp_s(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def interpolate(hist_t, hist_v, t):
    """Linear interpolation of the 6-vectors hist_v at time t; None when t is outside the history
    (or more than 0.1 s past its end)."""
    if not hist_t or t < hist_t[0] or t > hist_t[-1] + 0.1:
        return None
    i = bisect.bisect_left(hist_t, t)
    if i >= len(hist_t):
        return hist_v[-1]
    if i == 0 or hist_t[i] == t:
        return hist_v[i]
    t0, t1 = hist_t[i - 1], hist_t[i]
    u = (t - t0) / (t1 - t0)
    return tuple(a + u * (b - a) for a, b in zip(hist_v[i - 1], hist_v[i]))


class Recorder(Node):
    def __init__(self):
        super().__init__("trajectory_recorder")
        self.names = list(self.declare_parameter("drones", ["drone1", "drone2", "drone3", "drone4"]).value)
        actual = self.declare_parameter("actual_topic", "gz/odom").value
        base = self.declare_parameter("out_dir", "").value or os.path.join(
            os.environ.get("MAGIS_WS", os.getcwd()), "results")
        self.plots = bool(self.declare_parameter("plots", True).value)
        self.run_dir = os.path.join(base, time.strftime("%Y%m%d-%H%M%S"))
        os.makedirs(self.run_dir, exist_ok=True)
        self.file = open(os.path.join(self.run_dir, "trajectory.csv"), "w", newline="")
        self.csv = csv.writer(self.file)
        self.csv.writerow(evaluation.COLS)
        self.rows = 0
        self.pending = {n: deque() for n in self.names}        # references waiting for newer odom
        self.hist = {n: (deque(maxlen=ODOM_KEEP), deque(maxlen=ODOM_KEEP)) for n in self.names}
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)   # reads reliable and best effort
        for n in self.names:
            self.create_subscription(Odometry, "/%s/%s" % (n, actual), lambda m, n=n: self._on_odom(n, m), qos)
            self.create_subscription(Odometry, "/%s/formation/reference" % n, lambda m, n=n: self._on_ref(n, m), 50)
        self.get_logger().info("recording %s: desired /<drone>/formation/reference vs actual /<drone>/%s -> %s" % (
            ", ".join(self.names), actual, self.run_dir))

    def _on_odom(self, n, m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        ts, vs = self.hist[n]
        t = stamp_s(m)
        if ts and t <= ts[-1]:
            if t < ts[-1] - 1.0:               # clock jumped back (sim reset): start over
                ts.clear()
                vs.clear()
            else:
                return
        ts.append(t)
        vs.append((p.x, p.y, p.z, v.x, v.y, v.z))
        self._flush(n)

    def _on_ref(self, n, m):
        self.pending[n].append(m)
        self._flush(n)

    def _flush(self, n):
        ts, vs = self.hist[n]
        q = self.pending[n]
        while q:
            m = q[0]
            t = stamp_s(m)
            if ts and t > ts[-1]:
                if len(q) < 40:                  # wait for odom past this stamp (2 s of references at most)
                    return
                q.popleft()                      # odom stopped: drop
                continue
            q.popleft()
            a = interpolate(list(ts), list(vs), t)
            if a is None:
                continue
            p, v = m.pose.pose.position, m.twist.twist.linear
            self.csv.writerow(["%.3f" % t, n, m.child_frame_id] +
                              ["%.4f" % x for x in (p.x, p.y, p.z, v.x, v.y, v.z)] + ["%.4f" % x for x in a])
            self.rows += 1
            if self.rows % 200 == 0:
                self.file.flush()

    def finish(self):
        self.file.close()
        print("trajectory_recorder: %d samples in %s" % (self.rows, self.run_dir), flush=True)
        if self.rows:
            print(evaluation.run(self.run_dir, plots=self.plots), flush=True)
            print("plots and report.txt in %s" % self.run_dir, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
