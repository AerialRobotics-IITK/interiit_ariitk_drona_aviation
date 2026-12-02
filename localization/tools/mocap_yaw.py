#!/usr/bin/env python3
"""TEMPORARY helper (delete when done): is the yaw of the mocap right? Turns the quaternion of a mocap body into angles and publishes them.

  ROS_DOMAIN_ID=21 make run CMD='python3 localization/tools/mocap_yaw.py'                  body drone2, from /real/mocap/drone2/pose
  ROS_DOMAIN_ID=21 make run CMD='python3 localization/tools/mocap_yaw.py --body drone1'
  ROS_DOMAIN_ID=21 make run CMD='python3 localization/tools/mocap_yaw.py --source odom'     what the CONTROLLER sees: /drone2/odom (same quaternion)
  ROS_DOMAIN_ID=21 make run CMD='python3 localization/tools/mocap_yaw.py --topic /real/mocap/camera/pose'

Publishes (reliable, 50 Hz max), N = body name:
  /mocap_yaw/N/yaw_deg      std_msgs/Float64        yaw = heading of the body +x axis seen from above, deg, counter-clockwise positive, -180..180
  /mocap_yaw/N/yaw_rad      std_msgs/Float64
  /mocap_yaw/N/yaw_rel_deg  std_msgs/Float64        yaw minus the first reading, unwrapped: turn the drone by hand and read the turn
  /mocap_yaw/N/rpy_deg      geometry_msgs/Vector3Stamped   x roll, y pitch, z yaw (ZYX, deg)
and prints twice a second:  roll pitch yaw | heading of body +x, +y axes | body z up (+1 upright, -1 upside down)

HOW TO CHECK THE YAW:
  1. Put the drone LEVEL, nose along the mocap +x axis. Wanted: yaw ~ 0, roll ~ 0, pitch ~ 0, "body z up" +1.
     If the nose points along +x and "heading of body +x" is not ~0 but the heading of body +y is, then y is the nose axis, etc.
  2. Turn the drone counter-clockwise seen from above by 90 deg: yaw_rel_deg must go to +90 (clockwise: -90).
  3. Tilt the nose down / roll it right: pitch / roll must change, yaw must stay.
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64


def euler_zyx(x, y, z, w):
    """quaternion -> roll, pitch, yaw (rad), ZYX (yaw about world z first): the same yaw the controller uses (yawFromQuat)"""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def body_axes(x, y, z, w):
    """world coordinates of the body +x, +y, +z axes (columns of the rotation matrix)"""
    ex = (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))
    ey = (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x))
    ez = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return ex, ey, ez


class MocapYaw(Node):
    def __init__(self, a):
        super().__init__("mocap_yaw_%s" % a.body.replace("/", "_"))
        self.body = a.body
        self.pub_deg = self.create_publisher(Float64, "/mocap_yaw/%s/yaw_deg" % a.body, 10)
        self.pub_rad = self.create_publisher(Float64, "/mocap_yaw/%s/yaw_rad" % a.body, 10)
        self.pub_rel = self.create_publisher(Float64, "/mocap_yaw/%s/yaw_rel_deg" % a.body, 10)
        self.pub_rpy = self.create_publisher(Vector3Stamped, "/mocap_yaw/%s/rpy_deg" % a.body, 10)
        self.first = None
        self.prev = None
        self.unwrapped = 0.0
        self.last_print = 0.0
        self.last_pub = 0.0
        if a.source == "odom":
            topic = a.topic or "/%s/odom" % a.body
            self.create_subscription(Odometry, topic, lambda m: self.on_quat(m.header.stamp, m.pose.pose.orientation), qos_profile_sensor_data)
        else:
            topic = a.topic or "/real/mocap/%s/pose" % a.body
            self.create_subscription(PoseStamped, topic, lambda m: self.on_quat(m.header.stamp, m.pose.orientation), qos_profile_sensor_data)
        self.get_logger().info("reading %s, publishing /mocap_yaw/%s/{yaw_deg,yaw_rad,yaw_rel_deg,rpy_deg}" % (topic, a.body))

    def on_quat(self, stamp, q):
        n = math.sqrt(q.x ** 2 + q.y ** 2 + q.z ** 2 + q.w ** 2)
        if n < 1e-9 or not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
            return
        x, y, z, w = q.x / n, q.y / n, q.z / n, q.w / n
        roll, pitch, yaw = euler_zyx(x, y, z, w)
        # yaw turned since the first reading, unwrapped (so 350 -> 10 deg counts as +20)
        if self.prev is None:
            self.first = yaw
            self.unwrapped = 0.0
        else:
            d = (yaw - self.prev + math.pi) % (2 * math.pi) - math.pi
            self.unwrapped += d
        self.prev = yaw
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_pub >= 0.02:
            self.last_pub = now
            self.pub_deg.publish(Float64(data=math.degrees(yaw)))
            self.pub_rad.publish(Float64(data=yaw))
            self.pub_rel.publish(Float64(data=math.degrees(self.unwrapped)))
            v = Vector3Stamped()
            v.header.stamp = stamp
            v.vector.x, v.vector.y, v.vector.z = math.degrees(roll), math.degrees(pitch), math.degrees(yaw)
            self.pub_rpy.publish(v)
        if now - self.last_print >= 0.5:
            self.last_print = now
            ex, ey, ez = body_axes(x, y, z, w)
            hx = math.degrees(math.atan2(ex[1], ex[0]))
            hy = math.degrees(math.atan2(ey[1], ey[0]))
            print("%s: roll %+7.1f pitch %+7.1f yaw %+7.1f deg | heading of body +x %+7.1f, +y %+7.1f | body z up %+.2f | yaw turned since start %+7.1f deg" % (
                self.body, math.degrees(roll), math.degrees(pitch), math.degrees(yaw), hx, hy, ez[2], math.degrees(self.unwrapped)), flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--body", default="drone2", help="mocap body name (default drone2)")
    ap.add_argument("--source", choices=("pose", "odom"), default="pose", help="pose: /real/mocap/<body>/pose, odom: /<body>/odom")
    ap.add_argument("--topic", help="full topic name instead of the default")
    a = ap.parse_args()
    rclpy.init()
    node = MocapYaw(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown() if hasattr(rclpy, "try_shutdown") else rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
