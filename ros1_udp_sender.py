#!/usr/bin/env python
"""ROS1 UDP sender for two-body qualisys data and heave prediction."""

import socket
import struct
import threading

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float32MultiArray


class Ros1UdpSender(object):
    BODY_FMT = struct.Struct("!I30d")  # seq + (2 x 15 doubles)

    def __init__(self):
        self.target_ip = rospy.get_param("~target_ip", "192.168.1.85")
        self.body_port = int(rospy.get_param("~body_port", 5555))
        self.heave_port = int(rospy.get_param("~heave_port", 5556))
        self.heave_len = int(rospy.get_param("~heave_len", 121))
        self.heave_fmt = struct.Struct("!Id{}f".format(self.heave_len))

        self.mf_pose_topic = rospy.get_param(
            "~mf_pose_topic", "/qualisys/millennium_falcon/pose"
        )
        self.mf_vel_topic = rospy.get_param(
            "~mf_vel_topic", "/qualisys/millennium_falcon/velocity"
        )
        self.ship_pose_topic = rospy.get_param(
            "~ship_pose_topic", "/qualisys/ship_deck_platform/pose"
        )
        self.ship_vel_topic = rospy.get_param(
            "~ship_vel_topic", "/qualisys/ship_deck_platform/velocity"
        )
        self.heave_topic = rospy.get_param("~heave_topic", "/heave_true_predicted")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.body_target = (self.target_ip, self.body_port)
        self.heave_target = (self.target_ip, self.heave_port)

        self.lock = threading.Lock()
        self.mf_pose = None
        self.mf_vel = None
        self.ship_pose = None
        self.ship_vel = None
        self.body_seq = 0
        self.heave_seq = 0

        rospy.Subscriber(self.mf_pose_topic, PoseStamped, self._cb_mf_pose, queue_size=1)
        rospy.Subscriber(self.mf_vel_topic, TwistStamped, self._cb_mf_vel, queue_size=1)
        rospy.Subscriber(self.ship_pose_topic, PoseStamped, self._cb_ship_pose, queue_size=1)
        rospy.Subscriber(self.ship_vel_topic, TwistStamped, self._cb_ship_vel, queue_size=1)
        rospy.Subscriber(self.heave_topic, Float32MultiArray, self._cb_heave, queue_size=10)

        self.timer_100hz = rospy.Timer(rospy.Duration(0.01), self._send_body_packet)
        rospy.on_shutdown(self._shutdown)

        rospy.loginfo(
            "ros1_udp_sender started: bodies->%s:%d heave->%s:%d",
            self.target_ip,
            self.body_port,
            self.target_ip,
            self.heave_port,
        )

    def _cb_mf_pose(self, msg):
        with self.lock:
            self.mf_pose = msg

    def _cb_mf_vel(self, msg):
        with self.lock:
            self.mf_vel = msg

    def _cb_ship_pose(self, msg):
        with self.lock:
            self.ship_pose = msg

    def _cb_ship_vel(self, msg):
        with self.lock:
            self.ship_vel = msg

    def _cb_heave(self, msg):
        data = list(msg.data)
        if len(data) != self.heave_len:
            rospy.logwarn_throttle(
                2.0,
                "heave_predicted length=%d expected=%d. Padding/truncating.",
                len(data),
                self.heave_len,
            )
            if len(data) < self.heave_len:
                data.extend([0.0] * (self.heave_len - len(data)))
            else:
                data = data[:self.heave_len]

        with self.lock:
            seq = self.heave_seq
            self.heave_seq += 1

        stamp = rospy.Time.now().to_sec()
        packet = self.heave_fmt.pack(seq, stamp, *data)
        self._send(packet, self.heave_target, "heave")

    def _send_body_packet(self, _event):
        with self.lock:
            mf_pose = self.mf_pose
            mf_vel = self.mf_vel
            ship_pose = self.ship_pose
            ship_vel = self.ship_vel
            seq = self.body_seq
            self.body_seq += 1

        if mf_pose is None or mf_vel is None or ship_pose is None or ship_vel is None:
            rospy.logwarn_throttle(2.0, "Waiting for all 4 body topics before sending.")
            return

        packet = self.BODY_FMT.pack(
            seq,
            # millennium_falcon (15 doubles)
            mf_pose.header.stamp.to_sec(),
            mf_pose.pose.position.x,
            mf_pose.pose.position.y,
            mf_pose.pose.position.z,
            mf_pose.pose.orientation.x,
            mf_pose.pose.orientation.y,
            mf_pose.pose.orientation.z,
            mf_pose.pose.orientation.w,
            mf_vel.header.stamp.to_sec(),
            mf_vel.twist.linear.x,
            mf_vel.twist.linear.y,
            mf_vel.twist.linear.z,
            mf_vel.twist.angular.x,
            mf_vel.twist.angular.y,
            mf_vel.twist.angular.z,
            # ship_deck_platform (15 doubles)
            ship_pose.header.stamp.to_sec(),
            ship_pose.pose.position.x,
            ship_pose.pose.position.y,
            ship_pose.pose.position.z,
            ship_pose.pose.orientation.x,
            ship_pose.pose.orientation.y,
            ship_pose.pose.orientation.z,
            ship_pose.pose.orientation.w,
            ship_vel.header.stamp.to_sec(),
            ship_vel.twist.linear.x,
            ship_vel.twist.linear.y,
            ship_vel.twist.linear.z,
            ship_vel.twist.angular.x,
            ship_vel.twist.angular.y,
            ship_vel.twist.angular.z,
        )
        self._send(packet, self.body_target, "bodies")

    def _send(self, packet, target, stream_name):
        try:
            self.sock.sendto(packet, target)
        except socket.error as exc:
            rospy.logerr_throttle(1.0, "UDP send failed (%s): %s", stream_name, str(exc))

    def _shutdown(self):
        try:
            self.timer_100hz.shutdown()
        except Exception:
            pass
        try:
            self.sock.close()
        except Exception:
            pass


def main():
    rospy.init_node("ros1_udp_sender")
    Ros1UdpSender()
    rospy.spin()


if __name__ == "__main__":
    main()
