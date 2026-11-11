"""camera_info_dump: save the REAL D435i's factory calibration (intrinsics) for the simulation.

The RealSense driver publishes the calibration stored in the device as camera_info. This reads one
message and stores it in config/d435i.yaml format, so the simulated camera then has the same
fx, fy, cx, cy as your own unit:

  make camera-dump                          # camera running (make apriltag), 1280x720 stream
"""
import os
import time

import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

from magis_apriltag import camera_config as cc


class Dump(Node):
    def __init__(self):
        super().__init__("camera_info_dump")
        self.declare_parameter("topic", "/ceiling_cam/color/camera_info")
        self.declare_parameter("output", "d435i.yaml")
        self.done = False
        self.create_subscription(CameraInfo, self.get_parameter("topic").value, self._on, 1)
        self.get_logger().info("waiting for %s ..." % self.get_parameter("topic").value)

    def _on(self, m):
        out = os.path.expanduser(self.get_parameter("output").value)
        data = {}
        if os.path.isfile(out):
            with open(out) as f:
                data = yaml.safe_load(f) or {}
        modes = data.setdefault("modes", {})
        modes["%dx%d" % (m.width, m.height)] = cc.mode_entry(
            m.k, m.d, m.distortion_model, "dumped from the device on %s" % time.strftime("%Y-%m-%d"))
        with open(out, "w") as f:
            yaml.safe_dump(data, f, sort_keys=False)
        self.get_logger().info("%dx%d: fx %.2f fy %.2f cx %.2f cy %.2f  -> %s" % (
            m.width, m.height, m.k[0], m.k[4], m.k[2], m.k[5], out))
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = Dump()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
