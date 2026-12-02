"""raw_pose_node: the raw detection as odometry, /raw_aruco_detection/droneK/odom (K = the ArUco id of the marker).

Reads the corner pixels of the detector (/real/camera/markers or /gazebo/camera/markers), solves the pose of every marker with a
single-frame PnP (pnp.py) and publishes it as nav_msgs/Odometry in the WORLD frame of the camera pose file (the same frame as
/ekf2/droneK/odom, so the two plot on top of each other), for the drone's base_link:
  header.stamp   = the exposure stamp of the frame          child_frame_id = droneK/base_link
  pose           = the single-frame PnP, no filter, no IMU
  twist.linear   = difference of two consecutive detections of that marker (noisy; covariance[0] = -1 when there is no previous one)
  twist.angular  = body rates from the difference of the two rotations
This topic is the "before the EKF" curve of the evaluation (localization_eval).
"""
import math
import os

import numpy as np
import rclpy
from aruco_detection_msgs.msg import MarkerDetections
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from .geometry import load_cameras, quat_from_R
from .pnp import raw_pose


def log_so3(R):
    """Rotation vector of a rotation matrix."""
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    return a / (2.0 * math.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


class RawPoseNode(Node):
    def __init__(self):
        super().__init__("raw_pose_node")
        self.declare_parameter("markers_topic", "/real/camera/markers")
        self.declare_parameter("cameras_file", "")
        self.declare_parameter("marker_size", 0.06)
        self.declare_parameter("prefix", "/raw_aruco_detection")
        self.declare_parameter("frame_id", "world")
        self.declare_parameter("max_diff_dt", 0.5)          # s: no velocity from two detections further apart than this
        path = os.path.expanduser(self.get_parameter("cameras_file").value)
        if not os.path.isfile(path):
            raise RuntimeError("raw_pose_node: cameras_file not found: '%s'" % path)
        self.cams = {c["index"]: c for c in load_cameras(path)["cameras"]}
        self.size = float(self.get_parameter("marker_size").value)
        self.prefix = self.get_parameter("prefix").value.rstrip("/")
        self.frame = self.get_parameter("frame_id").value
        self.max_dt = float(self.get_parameter("max_diff_dt").value)
        self.pubs, self.prev = {}, {}
        topic = self.get_parameter("markers_topic").value
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(MarkerDetections, topic, self.on_markers, qos)
        self.get_logger().info("raw detection: %s (camera pose %s, marker %.0f mm) -> %s/droneK/odom, world frame '%s'" % (
            topic, path, self.size * 1000, self.prefix, self.frame))

    def on_markers(self, msg):
        cam = self.cams.get(int(msg.camera_index))
        if cam is None:
            return
        K = np.array([[msg.k[0], 0, msg.k[2]], [0, msg.k[1], msg.k[3]], [0, 0, 1.0]])
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for mk in msg.markers:
            res = raw_pose(np.array(mk.corners, float).reshape(4, 2), K, self.size, cam["R_wc"], cam["c"])
            if res is None:
                continue
            R, p, err = res
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = self.frame
            out.child_frame_id = "drone%d/base_link" % mk.id
            out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = (float(v) for v in p)
            q = quat_from_R(R)
            out.pose.pose.orientation.x, out.pose.pose.orientation.y = float(q[0]), float(q[1])
            out.pose.pose.orientation.z, out.pose.pose.orientation.w = float(q[2]), float(q[3])
            prev = self.prev.get(mk.id)
            if prev is not None and 0.0 < t - prev[0] <= self.max_dt:
                dt = t - prev[0]
                v = (p - prev[1]) / dt
                w = log_so3(prev[2].T @ R) / dt                       # body rates
                out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (float(x) for x in v)
                out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = (float(x) for x in w)
            else:
                out.twist.covariance[0] = -1.0                        # no velocity yet (ROS convention: unknown)
            self.prev[mk.id] = (t, p, R)
            pub = self.pubs.get(mk.id)
            if pub is None:
                pub = self.pubs[mk.id] = self.create_publisher(Odometry, "%s/drone%d/odom" % (self.prefix, mk.id), 20)
                self.get_logger().info("marker %d -> %s/drone%d/odom" % (mk.id, self.prefix, mk.id))
            pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(RawPoseNode())
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
