#!/usr/bin/env python
"""ROS 1 -> UDP sender of the mocap: the POSE and the VELOCITY of up to six rigid bodies, both in the inertial frame.

Runs on the LAB PC (ROS 1, Python 2 or 3, Melodic / Noetic) next to the mocap driver (mocap_qualisys). For every body it reads
two topics of the driver:

    /qualisys/<body>/pose       geometry_msgs/PoseStamped    position + orientation in the mocap (inertial) frame
    /qualisys/<body>/velocity   geometry_msgs/TwistStamped   linear + angular velocity in the inertial frame

It does NOT use /qualisys/<body>/odom: the twist of that message is in the body frame.

Packet (one UDP datagram, 100 Hz, network byte order, "!I45d" = 364 bytes for up to 3 bodies, "!I90d" = 724 bytes for 4 to 6),
read by magis_mocap_udp's receiver:
    seq (uint32), then 3 (or 6) body blocks of 15 doubles:
    pose_stamp, px, py, pz, qx, qy, qz, qw, velocity_stamp, vx, vy, vz, wx, wy, wz
Slot k of the packet is the k-th name of `bodies`. A body that has not published its pose yet is a block of NaN; a body without a
velocity yet has NaN in the velocity part (the receiver then publishes only its pose). The pose and the velocity keep their own
stamps. The datagram goes out every 10 ms once ANY pose arrived; the receiver drops repeated stamps.

Parameters (private, ~name):
    target_ip      IP of the ROS 2 PC (the one running  make mocap)
    body_port      UDP port (5555)
    drones         the drones of this experiment, e.g. 1,2,3 (1 to 4; default 1,2,3,4): drone K is the rigid body droneK, packet slot K+1
    camera, marker  true / false: send the camera body (slot 1, "cam") / the plate on its stand (slot 6, "marker_1")      (default true)
    camera_body, drone_prefix, marker_body   the QTM names (default cam, drone, marker_1)
    bodies         OLD way: an explicit list of rigid body names, slot 1 to 6 ("-" = unused slot); overrides the four lines above
    pose_topic     topic pattern, {body} is replaced by the name   (default /qualisys/{body}/pose)
    velocity_topic topic pattern                                   (default /qualisys/{body}/velocity)

  roslaunch mocap_qualisys localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch target_ip:=192.168.1.23 drones:=1,2,3
"""
import socket
import struct
import threading

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped

NAN = float("nan")
MAX_BODIES = 6                          # packet "!I45d" (3 bodies, 364 B) for up to 3 names, "!I90d" (6 bodies, 724 B) for 4 to 6


def as_list(value):
    """A launch value -> list of ints: 1,2,3 (string), 3 (int) or [1, 2] (list)."""
    if isinstance(value, (list, tuple)):
        return [int(v) for v in value]
    if isinstance(value, int):
        return [value]
    return [int(v) for v in str(value).replace("[", "").replace("]", "").split(",") if v.strip()]


def plan_bodies(drones, camera=True, marker=True, camera_body="cam", drone_prefix="drone", marker_body="marker_1"):
    """The six FIXED packet slots: camera, drone 1 to 4, the plate on its stand. A slot that is not used is "-" (an empty block: nothing is
    published for it on the receiver). The drone K always has the same slot, whichever drones you list, so the names on the receiving PC
    (camera, drone1 .. drone4, charuco: body_names in config/real.yaml) never shift."""
    drones = as_list(drones)
    if any(not 1 <= k <= 4 for k in drones) or len(set(drones)) != len(drones):
        raise ValueError("drones: 1 to 4, each once (got %s)" % drones)
    return ([camera_body if camera else "-"] + [("%s%d" % (drone_prefix, k)) if k in drones else "-" for k in (1, 2, 3, 4)] +
            [marker_body if marker else "-"])


def flag(value):
    return value if isinstance(value, bool) else str(value).lower() in ("1", "true", "yes", "on")


class UdpSender(object):
    def __init__(self):
        self.target = (rospy.get_param("~target_ip", "192.168.1.85"), int(rospy.get_param("~body_port", 5555)))
        listed = rospy.get_param("~bodies", None)
        if listed:           # an explicit list of names wins ("-" = a slot that is not used)
            self.bodies = [str(b) for b in listed]
        else:                # the normal way: which drones, and camera / marker yes or no (launch arguments of localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch)
            self.bodies = plan_bodies(rospy.get_param("~drones", "1,2,3,4"), flag(rospy.get_param("~camera", True)),
                                      flag(rospy.get_param("~marker", True)), str(rospy.get_param("~camera_body", "cam")),
                                      str(rospy.get_param("~drone_prefix", "drone")), str(rospy.get_param("~marker_body", "marker_1")))
        if not 1 <= len(self.bodies) <= MAX_BODIES:
            raise ValueError("bodies must list 1 to %d names, got %s" % (MAX_BODIES, self.bodies))
        self.slots = 3 if len(self.bodies) <= 3 else 6
        self.fmt = struct.Struct("!I%dd" % (15 * self.slots))
        pose_pattern = rospy.get_param("~pose_topic", "/qualisys/{body}/pose")
        vel_pattern = rospy.get_param("~velocity_topic", "/qualisys/{body}/velocity")

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.pose = [None] * len(self.bodies)
        self.vel = [None] * len(self.bodies)
        self.seq = 0
        self.vel_frame_warned = set()

        for k, name in enumerate(self.bodies):
            if name == "-":
                rospy.loginfo("slot %d: not used", k + 1)
                continue
            rospy.Subscriber(pose_pattern.format(body=name), PoseStamped, self._on_pose, callback_args=k, queue_size=1)
            rospy.Subscriber(vel_pattern.format(body=name), TwistStamped, self._on_velocity, callback_args=k, queue_size=1)
            rospy.loginfo("slot %d = %s: %s + %s", k + 1, name, pose_pattern.format(body=name), vel_pattern.format(body=name))

        self.timer = rospy.Timer(rospy.Duration(0.01), self._send)
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo("ros1_udp_sender_pose_velocity: %d bodies -> %s:%d (pose + inertial velocity)", len(self.bodies),
                      self.target[0], self.target[1])

    def _on_pose(self, msg, k):
        with self.lock:
            self.pose[k] = msg

    def _on_velocity(self, msg, k):
        # the velocity must be in the inertial frame: a body frame (".../base_link") would be a wrong velocity downstream
        if k not in self.vel_frame_warned:
            self.vel_frame_warned.add(k)
            if "base_link" in msg.header.frame_id or msg.header.frame_id == self.bodies[k]:
                rospy.logwarn("velocity of %s has frame_id '%s': it looks like a BODY frame, the receiver expects the "
                              "inertial frame", self.bodies[k], msg.header.frame_id)
            else:
                rospy.loginfo("velocity of %s: frame_id '%s' (taken as the inertial frame)", self.bodies[k], msg.header.frame_id)
        with self.lock:
            self.vel[k] = msg

    @staticmethod
    def _block(pose, vel):
        """15 doubles of one body; NaN where the pose / the velocity has not arrived."""
        if pose is None:
            return [NAN] * 15
        p, q = pose.pose.position, pose.pose.orientation
        block = [pose.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if vel is None:
            return block + [NAN] * 7
        l, a = vel.twist.linear, vel.twist.angular
        return block + [vel.header.stamp.to_sec(), l.x, l.y, l.z, a.x, a.y, a.z]

    def _send(self, _event):
        with self.lock:
            poses, vels = list(self.pose), list(self.vel)
            if all(p is None for p in poses):
                rospy.logwarn_throttle(2.0, "No pose received yet on any body topic.")
                return
            seq = self.seq
            self.seq += 1
        values = []
        for k in range(self.slots):
            if k < len(self.bodies):
                values.extend(self._block(poses[k], vels[k]))
            else:
                values.extend([NAN] * 15)
        try:
            self.sock.sendto(self.fmt.pack(seq % 4294967296, *values), self.target)
        except socket.error as exc:
            rospy.logerr_throttle(1.0, "UDP send failed: %s", str(exc))

    def _shutdown(self):
        try:
            self.timer.shutdown()
            self.sock.close()
        except Exception:
            pass


def main():
    rospy.init_node("ros1_udp_sender")
    UdpSender()
    rospy.spin()


if __name__ == "__main__":
    main()
