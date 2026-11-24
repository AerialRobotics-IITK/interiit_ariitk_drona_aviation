"""Roll / pitch / yaw [deg] of the camera odometry, for bags and live plots.

  /droneK/odom_in        -> /droneK/odom_in/rpy_deg        (geometry_msgs/Vector3Stamped, x = roll, y = pitch, z = yaw)
  /droneK/odom_filtered  -> /droneK/odom_filtered/rpy_deg

Parameter: drones [1].
"""
import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .se3 import quat_to_R, rpy_from_R


class RpyNode(Node):
    def __init__(self):
        super().__init__("aruco_rpy")
        drones = [int(d) for d in self.declare_parameter("drones", [1]).value]
        self.subs = []
        for d in drones:
            for src in ("odom_in", "odom_filtered"):
                topic = "/drone%d/%s" % (d, src)
                pub = self.create_publisher(Vector3Stamped, topic + "/rpy_deg", 50)
                self.subs.append(self.create_subscription(Odometry, topic, lambda m, p=pub: self._cb(m, p), 50))
        self.get_logger().info("rpy_deg for drones %s" % drones)

    @staticmethod
    def _cb(msg, pub):
        o = msg.pose.pose.orientation
        rpy = np.degrees(rpy_from_R(quat_to_R(np.array([o.x, o.y, o.z, o.w]))))
        out = Vector3Stamped()
        out.header = msg.header
        out.vector.x, out.vector.y, out.vector.z = [float(v) for v in rpy]
        pub.publish(out)


def main():
    rclpy.init()
    node = RpyNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
