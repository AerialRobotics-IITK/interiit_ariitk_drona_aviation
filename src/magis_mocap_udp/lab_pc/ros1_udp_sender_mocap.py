#!/usr/bin/env python
"""ROS 1 -> UDP sender for the mocap ground truth (runs on the LAB PC; Python 2.7 or 3, Melodic / Noetic).

Same packet as the lab's ros1_udp_sender.py ("!I30d": seq + 2 x [pose stamp, p, q, vel stamp, v, w]), so the lab's
ros2_udp_receiver.py and our mocap_udp_receiver both read it. Differences from the lab sender:
  * sends as soon as body 1's POSE arrives - body 2 and the velocity topics are optional (the lab sender waits for all
    four topics and sends nothing until then)
  * one packet per NEW pose (no 100 Hz timer re-sending stale poses)
  * says what it is doing: rate, which topics are alive, and warns when nothing arrives

  python ros1_udp_sender_mocap.py _target_ip:=192.168.1.219 _plate_pose:=/qualisys/<plate>/pose \
                                  _camera_pose:=/qualisys/<camera>/pose
  optional: _port:=5555 _plate_vel:=/qualisys/<plate>/velocity _camera_vel:=/qualisys/<camera>/velocity
Same layout as the lab sender: packet body 1 = camera, body 2 = plate (receiver defaults MOCAP_PLATE=2 MOCAP_CAMERA=1).

Find the topic with:  rostopic list | grep -i pose   and check it moves:  rostopic echo -n 1 <topic>
"""
import math
import socket
import struct
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped

FMT = struct.Struct("!I30d")
NAN = float("nan")


class Sender(object):
    def __init__(self):
        self.target_ip = rospy.get_param("~target_ip", "")
        self.port = int(rospy.get_param("~port", 5555))
        g = rospy.get_param
        topics = dict(b1p=g("~plate_pose", ""), b1v=g("~plate_vel", ""),             # b1 = plate, b2 = camera
                      b2p=g("~camera_pose", ""), b2v=g("~camera_vel", ""))
        if not self.target_ip or not topics["b1p"]:
            raise SystemExit("usage: ros1_udp_sender_mocap.py _target_ip:=<ROS 2 PC IP> _plate_pose:=/qualisys/<plate>/pose "
                             "[_camera_pose:=/qualisys/<camera>/pose]\n"
                             "pose topics now: %s" % ", ".join(sorted(t for t, ty in rospy.get_published_topics()
                                                                       if ty.endswith("PoseStamped"))))
        if topics["b1p"] and topics["b1p"] == topics["b2p"]:
            raise SystemExit("plate and camera are the same topic (%s): give each its own mocap body" % topics["b1p"])
        self.topics = topics
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.latest = dict(b1p=None, b1v=None, b2p=None, b2v=None)
        self.count = dict(b1p=0, b1v=0, b2p=0, b2v=0)
        self.seq = 0
        self.sent = 0
        self.errors = 0
        for key, topic in topics.items():
            if topic:
                typ = PoseStamped if key.endswith("p") else TwistStamped
                rospy.Subscriber(topic, typ, self._cb, callback_args=key, queue_size=50, tcp_nodelay=True)
        rospy.Timer(rospy.Duration(5.0), self._report)
        rospy.loginfo("ros1_udp_sender_mocap: plate %s, camera %s -> udp://%s:%d", topics["b1p"], topics["b2p"] or "(none)",
                      self.target_ip, self.port)

    def _cb(self, msg, key):
        with self.lock:
            self.latest[key] = msg
            self.count[key] += 1
            if key != "b1p":                              # one packet per new PLATE pose
                return
            vals = self._block(self.latest["b2p"], self.latest["b2v"]) + self._block(msg, self.latest["b1v"])
            seq = self.seq
            self.seq = (self.seq + 1) % 4294967296
        try:
            self.sock.sendto(FMT.pack(seq, *vals), (self.target_ip, self.port))
            self.sent += 1
        except socket.error as exc:
            self.errors += 1
            rospy.logerr_throttle(2.0, "UDP send to %s:%d failed: %s" % (self.target_ip, self.port, exc))

    @staticmethod
    def _block(pose, vel):
        if pose is None:
            return [NAN] * 15
        p, q = pose.pose.position, pose.pose.orientation
        out = [pose.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if vel is None:
            out += [NAN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        else:
            l, a = vel.twist.linear, vel.twist.angular
            out += [vel.header.stamp.to_sec(), l.x, l.y, l.z, a.x, a.y, a.z]
        return out

    def _report(self, _evt):
        with self.lock:
            c = dict(self.count)
            for k in self.count:
                self.count[k] = 0
            sent, self.sent = self.sent, 0
            last = self.latest["b1p"]
        if c["b1p"] == 0:
            rospy.logwarn("NO messages on %s in 5 s - nothing is sent. Is the mocap tracking the body? "
                          "rostopic hz %s" % (self.topics["b1p"], self.topics["b1p"]))
            return
        p = last.pose.position
        bad = not all(math.isfinite(v) for v in (p.x, p.y, p.z))
        rospy.loginfo("sent %.0f Hz to %s:%d (%s %.0f Hz, at %.3f %.3f %.3f%s)%s%s" % (
            sent / 5.0, self.target_ip, self.port, self.topics["b1p"], c["b1p"] / 5.0, p.x, p.y, p.z,
            "  NaN = body lost" if bad else "",
            "".join(", %s %.0f Hz" % (self.topics[k], c[k] / 5.0) for k in ("b1v", "b2p", "b2v") if self.topics[k]),
            ", %d send errors" % self.errors if self.errors else ""))


def main():
    rospy.init_node("ros1_udp_sender_mocap", anonymous=True)
    Sender()
    rospy.spin()


if __name__ == "__main__":
    main()
