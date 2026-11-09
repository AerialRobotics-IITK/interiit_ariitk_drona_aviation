"""error_monitor (simulation only): how good is the tag odometry? Compares /droneK/odom (from the
overhead camera) with Gazebo's ground truth /droneK/gz/odom and logs RMS / max error.

  ros2 run magis_apriltag error_monitor --ros-args -p count:=4 -p use_sim_time:=true
"""
import bisect
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from magis_apriltag.params import number


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ErrorMonitor(Node):
    def __init__(self):
        super().__init__("error_monitor")
        self.declare_parameter("count", 1)
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.truth = {}
        self.err = {}
        for i in range(int(self.get_parameter("count").value)):
            name = "drone%d" % (i + 1)
            self.truth[name] = ([], [])           # stamps, (x, y, z, yaw)
            self.err[name] = []
            self.create_subscription(Odometry, "/%s/gz/odom" % name, lambda m, n=name: self._truth(n, m), qos)
            self.create_subscription(Odometry, "/%s/odom" % name, lambda m, n=name: self._odom(n, m), qos)
        self.create_timer(number(self, "period", 5.0), self._report)

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _truth(self, n, m):
        ts, vs = self.truth[n]
        ts.append(self._t(m))
        p = m.pose.pose
        vs.append((p.position.x, p.position.y, p.position.z, _yaw(p.orientation)))
        if len(ts) > 400:
            del ts[:100], vs[:100]

    def _odom(self, n, m):
        ts, vs = self.truth[n]
        if not ts:
            return
        t = self._t(m)
        i = bisect.bisect_left(ts, t)
        cand = [j for j in (i - 1, i) if 0 <= j < len(ts)]
        j = min(cand, key=lambda k: abs(ts[k] - t))
        if abs(ts[j] - t) > 0.02:
            return
        p = m.pose.pose
        gx, gy, gz, gyaw = vs[j]
        dyaw = math.atan2(math.sin(_yaw(p.orientation) - gyaw), math.cos(_yaw(p.orientation) - gyaw))
        self.err[n].append((p.position.x - gx, p.position.y - gy, p.position.z - gz, dyaw))

    def _report(self):
        for n, e in self.err.items():
            if not e:
                self.get_logger().info("%s: no tag odometry yet" % n)
                continue
            k = len(e)
            rms = [math.sqrt(sum(v[i] ** 2 for v in e) / k) for i in range(4)]
            mx = [max(abs(v[i]) for v in e) for i in range(4)]
            self.get_logger().info("%s: %d samples  RMS xyz %.1f %.1f %.1f mm, yaw %.2f deg | max xy %.1f mm" % (
                n, k, rms[0] * 1e3, rms[1] * 1e3, rms[2] * 1e3, math.degrees(rms[3]), max(mx[0], mx[1]) * 1e3))
            e.clear()


def main(args=None):
    rclpy.init(args=args)
    node = ErrorMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
