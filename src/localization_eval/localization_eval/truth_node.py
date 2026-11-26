"""truth_node: the mocap truth of every drone as one Odometry, /eval/truth/droneK/odom, for the drone's base_link.

mocap_drone source (profile real-vision-test, the default): the mocap body of the DRONE (/real/mocap/drone<K>/{pose,velocity}, inertial frame)
is the truth of drone K, each drone with its own body (never mixed); the body origin is base_link unless `body_to_base_m` says otherwise.
The stamp is put on the camera clock with the time offset of the extrinsics file. The aruco_marker1 body of the stand is not used.
mocap source (the OLD way): the mocap body of the ArUco plate (/real/mocap/aruco_marker<K>/{pose,velocity}, inertial
frame) is moved to base_link with T_BM from the extrinsics file (make mocap_extrinsics: where the plate is on its mocap body, and the
camera pose in the mocap frame). The velocity of the base_link point is the body velocity plus w x r. The stamp is put on the camera
clock with the time offset of the extrinsics file. The mocap camera body is only watched: a warning says if the camera moved.
gazebo source: the Gazebo ground truth /droneK/gz/odom, ONLY for a dry run of this tool (the drones need truth:=true).
"""
import os

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from . import config
from .core import base_link_truth, drone_body_truth

BEST_EFFORT = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=20)


def stamp_of(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def set_stamp(h, t):
    h.stamp.sec = int(np.floor(t))
    h.stamp.nanosec = int(round((t - np.floor(t)) * 1e9)) % 1000000000


class TruthNode(Node):
    def __init__(self):
        super().__init__("truth_node")
        self.declare_parameter("config", "")
        self.declare_parameter("drones", [1])
        self.declare_parameter("source", "")
        self.declare_parameter("extrinsics_file", "")
        cfg = config.load(self.get_parameter("config").value)
        tc = cfg["truth"]
        self.tc = tc
        self.source = self.get_parameter("source").value or tc["source"]
        self.drones = [int(d) for d in self.get_parameter("drones").value]
        self.out_pattern = cfg["topics"]["truth"]
        self.R_BM, self.t_BM, self.dt = np.eye(3), np.zeros(3), 0.0
        self.pubs, self.vel, self.cam0, self.cam_warned = {}, {}, None, False
        self.offset_b = np.array(tc.get("body_to_base_m", [0.0, 0.0, 0.0]), float)
        if self.source in ("mocap", "mocap_drone"):
            self._load_extrinsics(self.get_parameter("extrinsics_file").value or tc["extrinsics_file"])
        for k in self.drones:
            self.pubs[k] = self.create_publisher(Odometry, config.topic(self.out_pattern, k), 50)
            if self.source in ("mocap", "mocap_drone"):
                body = config.topic(tc["drone_body"] if self.source == "mocap_drone" else tc["body"], k)
                self.create_subscription(TwistStamped, config.topic(tc["velocity_topic"], k, body=body),
                                         lambda m, k=k: self._on_velocity(k, m), BEST_EFFORT)
                self.create_subscription(PoseStamped, config.topic(tc["pose_topic"], k, body=body),
                                         lambda m, k=k: self._on_pose(k, m), BEST_EFFORT)
                self.get_logger().info("drone%d: mocap body '%s' -> %s" % (k, body, config.topic(self.out_pattern, k)))
            else:
                self.create_subscription(Odometry, config.topic(tc["gazebo_topic"], k), lambda m, k=k: self._on_gazebo(k, m), BEST_EFFORT)
                self.get_logger().warn("drone%d: truth from GAZEBO %s (dry run only)" % (k, config.topic(tc["gazebo_topic"], k)))
        if self.source in ("mocap", "mocap_drone") and tc["camera_body"] not in ("", "-"):
            self.create_subscription(PoseStamped, tc["pose_topic"].format(body=tc["camera_body"]), self._on_camera, BEST_EFFORT)

    def _load_extrinsics(self, path):
        path = config.resolve_path(path)
        if not os.path.isfile(path):
            self.get_logger().warn("extrinsics file not found: %s. T_BM = identity, time offset 0: the truth is only as good as that "
                                   "(make record NAME=calib, then make mocap_extrinsics RUN=calib_...)" % path)
            return
        from magis_mocap_udp.common import load_extrinsics
        ex = load_extrinsics(path)
        self.R_BM, self.t_BM = ex["R_BM"], ex["t_BM"]
        self.dt = ex["dt"] if self.tc["use_time_offset"] else 0.0
        if self.source == "mocap_drone":
            self.get_logger().info("extrinsics %s: only the time offset %.1f ms is used (the truth is the drone's own mocap body)" % (path, 1e3 * self.dt))
        else:
            self.get_logger().info("extrinsics %s: plate offset %s m, time offset %.1f ms" % (path, np.round(self.t_BM, 4), 1e3 * self.dt))

    # ---- mocap
    def _on_velocity(self, k, m):
        self.vel[k] = (stamp_of(m.header), np.array([m.twist.linear.x, m.twist.linear.y, m.twist.linear.z]),
                       np.array([m.twist.angular.x, m.twist.angular.y, m.twist.angular.z]))

    def _on_pose(self, k, m):
        t = stamp_of(m.header)
        p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        q = np.array([m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w])
        v = w = None
        vel = self.vel.get(k)
        if vel is not None and abs(t - vel[0]) <= self.tc["velocity_timeout"]:
            v, w = vel[1], vel[2]
        if self.source == "mocap_drone":
            pb, qb, vb, wb = drone_body_truth(p, q, v, w, self.offset_b)
        else:
            pb, qb, vb, wb = base_link_truth(p, q, v, w, self.R_BM, self.t_BM, self.tc["marker_dz"])
        self._publish(k, t - self.dt, pb, qb, vb, wb, "mocap")

    def _on_camera(self, m):
        p = np.array([m.pose.position.x, m.pose.position.y, m.pose.position.z])
        if self.cam0 is None:
            self.cam0 = p
        elif not self.cam_warned and np.linalg.norm(p - self.cam0) > self.tc["camera_motion_warn_m"]:
            self.cam_warned = True
            self.get_logger().warn("the mocap camera body moved %.0f mm since the start: the test assumes a fixed camera, the errors "
                                   "include that motion" % (1e3 * np.linalg.norm(p - self.cam0)))

    # ---- gazebo (dry run)
    def _on_gazebo(self, k, m):
        o = m.pose.pose
        v = m.twist.twist.linear
        self._publish(k, stamp_of(m.header), np.array([o.position.x, o.position.y, o.position.z]),
                      np.array([o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w]),
                      np.array([v.x, v.y, v.z]), None, "gazebo")

    def _publish(self, k, t, p, q, v, w, source):
        out = Odometry()
        set_stamp(out.header, t)
        out.header.frame_id = "world"
        out.child_frame_id = "drone%d/base_link" % k
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = (float(x) for x in p)
        out.pose.pose.orientation.x, out.pose.pose.orientation.y, out.pose.pose.orientation.z, out.pose.pose.orientation.w = (
            float(x) for x in q)
        if v is None:
            out.twist.covariance[0] = -1.0
        else:
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (float(x) for x in v)
        if w is not None:
            out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = (float(x) for x in w)
        self.pubs[k].publish(out)


def main(args=None):
    rclpy.init(args=args)
    try:
        rclpy.spin(TruthNode())
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
