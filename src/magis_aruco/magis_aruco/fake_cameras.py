"""Fake cameras for testing the REAL software path without hardware or Gazebo.

Renders a marker flying a slow trajectory through the camera models of cameras_real.yaml and publishes
  /camK/image_raw/compressed (JPEG, like camera_node)   /droneK/gz/odom (the truth, for aruco_eval_node)
with wall-clock stamps. Run aruco_detect.launch.py (mode:=real) and aruco_eval_node next to it (make aruco_selftest).

  ros2 run magis_aruco aruco_fake_cameras --ros-args -p cameras_file:=<cameras_real.yaml> -p duration:=40
"""
import math
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

from .geometry import CameraModel, attitude_from_acc, load_cameras, quat_from_R
from .nodes_common import SENSOR_QOS, sec_to_stamp
from .synthetic import background, marker_texture, render_marker


def trajectory(t):
    """A Lissajous inside the flight envelope with a spinning yaw; returns position, velocity, yaw."""
    p = np.array([0.8 * math.sin(0.35 * t), 0.9 * math.sin(0.23 * t + 0.4), 1.0 + 0.3 * math.sin(0.5 * t)])
    v = np.array([0.8 * 0.35 * math.cos(0.35 * t), 0.9 * 0.23 * math.cos(0.23 * t + 0.4), 0.3 * 0.5 * math.cos(0.5 * t)])
    return p, v, 0.4 * t


class FakeCameras(Node):
    def __init__(self):
        super().__init__("fake_cameras")
        self.declare_parameter("cameras_file", "")
        self.declare_parameter("drone", 1)
        self.declare_parameter("marker_size", 0.05)
        self.declare_parameter("fps", 20.0)
        self.declare_parameter("duration", 0.0)
        self.declare_parameter("latency_s", 0.0)
        g = lambda n: self.get_parameter(n).value
        spec = load_cameras(g("cameras_file"))["cameras"]
        self.cams = [(c["index"], CameraModel(c["K"], c["R_wc"], c["c"]), c["width"], c["height"]) for c in spec]
        self.drone, self.size = int(g("drone")), float(g("marker_size"))
        self.duration, self.latency = float(g("duration")), float(g("latency_s"))
        self.tex = marker_texture(self.drone)
        self.pub = {i: self.create_publisher(CompressedImage, "/cam%d/image_raw/compressed" % i, SENSOR_QOS)
                    for i, *_ in self.cams}
        self.truth = self.create_publisher(Odometry, "/drone%d/gz/odom" % self.drone, SENSOR_QOS)
        self.t0 = time.time()
        self.done = False
        self.create_timer(1.0 / float(g("fps")), self._frame)
        self.create_timer(0.01, self._truth)
        self.get_logger().info("publishing %d fake cameras, drone %d, marker %.0f mm" % (
            len(self.cams), self.drone, 1e3 * self.size))

    def _pose(self, t):
        p, v, yaw = trajectory(t)
        return p, v, attitude_from_acc([0, 0, 0], yaw)

    def _truth(self):
        t = time.time() - self.t0
        if self.duration and t > self.duration:
            self.done = True
        p, v, R = self._pose(t)
        m = Odometry()
        sec_to_stamp(m.header.stamp, time.time())
        m.header.frame_id = "world"
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = [float(x) for x in p]
        (m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
         m.pose.pose.orientation.w) = quat_from_R(R)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = [float(x) for x in v]
        self.truth.publish(m)

    def _frame(self):
        t_exp = time.time() - self.t0
        p, _, R = self._pose(t_exp)
        for idx, cam, w, h in self.cams:
            img = background(w, h)
            render_marker(img, cam, p, R, self.drone, self.size, tex=self.tex)
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])
            m = CompressedImage()
            sec_to_stamp(m.header.stamp, self.t0 + t_exp)       # mid-exposure; delivered latency_s later in real life
            m.header.frame_id = "cam%d_optical" % idx
            m.format, m.data = "jpeg", jpg.tobytes()
            self.pub[idx].publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = FakeCameras()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
