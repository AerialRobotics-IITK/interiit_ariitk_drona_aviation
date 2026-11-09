"""eval_record: log the camera odometry next to Gazebo's ground truth, for the evaluation (evaluation.py).

  /droneK/odom     the estimate under test (camera -> detector -> tag_bridge -> magis_mocap)     -> est.csv
  /droneK/gz/odom  Gazebo ground truth (the p3d plugin on the drone body)                        -> truth.csv
  + meta.json (how it was recorded)

  ros2 run magis_apriltag eval_record --ros-args -p count:=4 -p duration:=60 -p use_sim_time:=true \\
      -p output:=~/.magis/sitl/eval/my_run
Stops after `duration` seconds of (sim) time, or on Ctrl-C (0 = until Ctrl-C); the files are written when it stops.
Then:  ros2 run magis_apriltag eval_report ~/.magis/sitl/eval/my_run
"""
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from magis_apriltag import evaluation
from magis_apriltag.params import number, numbers


def _row(name, m):
    p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return (name, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, yaw, v.x, v.y, v.z)


class Recorder(Node):
    def __init__(self):
        super().__init__("eval_record")
        self.declare_parameter("count", 1)
        self.declare_parameter("output", "~/.magis/sitl/eval/run")
        self.declare_parameter("est_topic", "/{name}/odom")
        self.declare_parameter("truth_topic", "/{name}/gz/odom")
        self.declare_parameter("detector", "")
        self.declare_parameter("camera_res", "")
        self.declare_parameter("note", "")
        self.out = os.path.expanduser(self.get_parameter("output").value)
        os.makedirs(self.out, exist_ok=True)
        self.duration = number(self, "duration", 0.0)
        self.camera_xyz = numbers(self, "camera_xyz", [0.0, 0.0, 4.0])
        self.tag_size = number(self, "tag_size", 0.0)
        qos = QoSProfile(depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.est, self.truth = [], []
        self.names = ["drone%d" % (i + 1) for i in range(int(self.get_parameter("count").value))]
        for n in self.names:
            self.create_subscription(Odometry, self.get_parameter("est_topic").value.format(name=n),
                                     lambda m, n=n: self.est.append(_row(n, m)), qos)
            self.create_subscription(Odometry, self.get_parameter("truth_topic").value.format(name=n),
                                     lambda m, n=n: self.truth.append(_row(n, m)), qos)
        self.t0 = None            # taken once the clock is valid: with sim time it reads 0 until the first /clock message
        self.t_wall = time.time()
        self.done = False
        self.create_timer(1.0, self._tick)
        self.get_logger().info("recording %s: estimate %s, truth %s -> %s%s" % (
            ", ".join(self.names), self.get_parameter("est_topic").value, self.get_parameter("truth_topic").value, self.out,
            " for %.0f s" % self.duration if self.duration > 0 else " until Ctrl-C"))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        now = self._now()
        if self.t0 is None:
            if now > 0.0:
                self.t0 = now
            return
        el = now - self.t0
        if int(el) % 5 == 0:
            self.get_logger().info("%.0f s: %d estimate / %d truth samples" % (el, len(self.est), len(self.truth)))
        if self.duration > 0 and el >= self.duration:
            self.done = True

    def finish(self):
        evaluation.write_csv(os.path.join(self.out, "est.csv"), self.est)
        evaluation.write_csv(os.path.join(self.out, "truth.csv"), self.truth)
        meta = {"camera_xyz": self.camera_xyz,
                "detector": self.get_parameter("detector").value, "camera_res": self.get_parameter("camera_res").value,
                "tag_size": self.tag_size, "note": self.get_parameter("note").value,
                "drones": self.names, "recorded": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t_wall)),
                "sim_seconds": round(self._now() - self.t0, 2) if self.t0 is not None else 0.0, "estimate_samples": len(self.est), "truth_samples": len(self.truth)}
        meta = {k: v for k, v in meta.items() if v not in ("", 0.0)}
        with open(os.path.join(self.out, "meta.json"), "w") as f:
            json.dump(meta, f, indent=2)
        self.get_logger().info("wrote %s (%d estimate, %d truth samples)" % (self.out, len(self.est), len(self.truth)))


def main(args=None):
    rclpy.init(args=args)
    node = Recorder()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
