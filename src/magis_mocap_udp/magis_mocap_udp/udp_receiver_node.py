"""ROS 2 receiver for the lab's mocap UDP bridge: TWO topics per mocap body, both in the INERTIAL (world) frame, nothing else.

  <topic_prefix>/<body>/pose      geometry_msgs/PoseStamped    position + orientation of the body in the world
  <topic_prefix>/<body>/velocity  geometry_msgs/TwistStamped   linear + angular velocity of the body in the world frame

  /real/mocap/camera/pose,        /real/mocap/camera/velocity         packet body 1   (the mocap body on the camera)
  /real/mocap/drone1/pose,        /real/mocap/drone1/velocity         packet body 2   (drone 1 = ArUco id 1; QTM name pluto_1)
  /real/mocap/drone2/...  drone3  drone4                              packet body 3, 4, 5   (the other drones, same pattern)
  /real/mocap/aruco_marker1/pose, /real/mocap/aruco_marker1/velocity  packet body 6   (the ArUco plate on its stand, not on a drone)

`body_names` (default "camera,drone1,drone2,drone3,drone4,aruco_marker1") names packet slot 1 to 6; "" or "-" skips a slot. A body the packet
doesn't carry (NaN / zero quaternion, or a 1/2-body packet) is not published; a body without a velocity (velocity stamp NaN)
gets only its pose topic.
The sender must send the INERTIAL velocity (the mocap driver's /velocity topic, TwistStamped), NOT the twist of the mocap
`odom` message: that one is in the body frame. Pose and velocity have their own stamps in the packet and are published
independently, each only when it is new (`dedup`).
  header.frame_id = `frame_id` (default mocap)
World frame = the mocap frame, optionally moved onto the room frame (ENU, origin at the floor centre) by a fixed
`world_offset` [x, y, z] m and `world_yaw_deg` (applied after `y_up`): p_world = Rz(yaw) p_mocap + offset; the
orientation and both velocities are rotated by Rz(yaw). Default: identity (the QTM origin/axes ARE the room frame).

Packet formats: protocol.py (the 3-body "!I45d": per body pose stamp, p, q, velocity stamp, v, w). The lab sender sends at a fixed
100 Hz and repeats the last data when nothing is new: repeated stamps are dropped (`dedup`).

Time stamps (`stamp`):
  auto     (default) the sender's stamp moved onto this PC's clock: offset = running minimum of (receive - send) with a
           small drift allowance. Keeps the mocap's own timing, needs no NTP; the minimum network delay (~1 ms) stays in.
  receive  this PC's clock when the packet arrived (adds network + sender-timer jitter, up to 10 ms with the lab sender)
  sender   the sender's stamp unchanged (only if both PCs are synchronised with chrony / NTP)

Parameters: port 5555, bind_ip 0.0.0.0, body_names "camera,drone1,drone2,drone3,drone4,aruco_marker1", frame_id mocap, topic_prefix /real/mocap,
stamp auto, dedup true, y_up false (true: mocap is Y-up, convert to Z-up: x, y, z -> x, -z, y), world_offset [0, 0, 0],
world_yaw_deg 0, drift_ppm 100.
"""
import math
import socket
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from rclpy.node import Node

from .protocol import BY_SIZE, decode
from .se3 import R_to_quat, quat_to_R

Y_UP_TO_Z_UP = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def to_stamp(msg_stamp, t):
    sec = int(t)
    ns = int(round((t - sec) * 1e9))
    if ns >= 1000000000:
        sec, ns = sec + 1, ns - 1000000000
    msg_stamp.sec, msg_stamp.nanosec = sec, ns


class Body(object):
    """One mocap body (packet slot `index`): its pose and velocity publishers and counters."""

    def __init__(self, node, name, index, prefix):
        self.name, self.index = name, index
        self.topic = "%s/%s" % (prefix, name)
        self.pose_topic, self.vel_topic = self.topic + "/pose", self.topic + "/velocity"
        self.pub_pose = node.create_publisher(PoseStamped, self.pose_topic, 50)
        self.pub_vel = node.create_publisher(TwistStamped, self.vel_topic, 50)
        self.last_stamp = None          # newest pose stamp / velocity stamp seen (dedup)
        self.last_vel_stamp = None
        self.last_new = None            # arrival time of the newest new pose / velocity
        self.last_vel_new = None
        self.last_p = None
        self.window = 0                 # poses / velocities published since the last report
        self.vwindow = 0


class UdpReceiver(Node):
    def __init__(self):
        super().__init__("mocap_udp_receiver")
        self.port = int(self.declare_parameter("port", 5555).value)
        self.bind_ip = self.declare_parameter("bind_ip", "0.0.0.0").value
        body_names = self.declare_parameter("body_names", "camera,drone1,drone2,drone3,drone4,aruco_marker1").value
        self.frame_id = self.declare_parameter("frame_id", "mocap").value
        prefix = self.declare_parameter("topic_prefix", "/real/mocap").value.rstrip("/")
        self.stamp_mode = self.declare_parameter("stamp", "auto").value
        self.dedup = bool(self.declare_parameter("dedup", True).value)
        self.y_up = bool(self.declare_parameter("y_up", False).value)
        off = [float(x) for x in self.declare_parameter("world_offset", [0.0, 0.0, 0.0]).value]
        if len(off) != 3:
            raise ValueError("world_offset must be [x, y, z]")
        self.world_t = np.array(off)
        yaw = np.radians(float(self.declare_parameter("world_yaw_deg", 0.0).value))
        self.world_R = np.array([[np.cos(yaw), -np.sin(yaw), 0.0], [np.sin(yaw), np.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
        self.world_moved = bool(np.any(self.world_t != 0.0) or yaw != 0.0)
        self.drift = float(self.declare_parameter("drift_ppm", 100.0).value) * 1e-6
        if self.stamp_mode not in ("auto", "receive", "sender"):
            raise ValueError("stamp must be auto, receive or sender")
        max_bodies = max(f[3] for f in BY_SIZE.values())
        names = [n.strip().strip("/") for n in body_names.split(",")]
        if len(names) > max_bodies:
            raise ValueError("body_names has %d names, packets carry at most %d bodies" % (len(names), max_bodies))
        self.bodies = {k: Body(self, n, k, prefix) for k, n in enumerate(names, 1) if n and n != "-"}
        if not self.bodies:
            raise ValueError("body_names names no body")
        if len({b.name for b in self.bodies.values()}) != len(self.bodies):
            raise ValueError("body_names has a name twice: %s" % body_names)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            self.sock.bind((self.bind_ip, self.port))
        except OSError as ex:
            raise RuntimeError("cannot listen on udp port %d (%s): is another receiver running? make stop" % (self.port, ex))
        self.sock.settimeout(0.5)

        self.offset = None              # local - sender clock [s] (auto mode)
        self.last_local = None
        self.last_seq = None
        self.c = dict(packets=0, lost=0, bad=0, identical=0, multi=0)
        self.fmt = None
        self.bad_len = None
        self.sources = set()
        self.last_rx = None
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.create_timer(5.0, self._report)
        self.get_logger().info("listening on udp://%s:%d: %s (frame %s, stamp %s%s)" % (
            self.bind_ip, self.port, ", ".join("body %d -> %s/{pose,velocity}" % (k, b.topic) for k, b in sorted(self.bodies.items())),
            self.frame_id, self.stamp_mode, ", Y-up -> Z-up" if self.y_up else "")
            + (", mocap -> world: offset %s m, yaw %.2f deg" % (self.world_t.tolist(), np.degrees(yaw)) if self.world_moved else "")
            + ", pose and velocity in the inertial frame")

    # ------------------------------------------------------------------------------
    def _loop(self):
        while self.running and rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.time()
            name, seq, bodies = decode(data)
            with self.lock:
                self.c["packets"] += 1
                self.last_rx = now
                self.sources.add(addr[0])
                if name is None:
                    self.c["bad"] += 1
                    self.bad_len = len(data)
                    continue
                self.fmt = name
                if seq is not None:
                    if self.last_seq is not None:
                        gap = (seq - self.last_seq) % 4294967296
                        if 1 < gap < 100000:
                            self.c["lost"] += gap - 1
                    self.last_seq = seq
                present = [b for b in bodies if b]
                if len(present) >= 2:
                    self.c["multi"] += 1
                    if any(a["p"] == b["p"] and a["q"] == b["q"] for i, a in enumerate(present) for b in present[i + 1:]):
                        self.c["identical"] += 1
            clock_done = False          # the first new body of the packet drives the clock-offset estimate
            for k in sorted(self.bodies):
                body = self.bodies[k]
                b = bodies[k - 1] if k <= len(bodies) else None
                if b is None:
                    continue
                new_pose = not (self.dedup and b["stamp"] == body.last_stamp)
                vs = b["vel_stamp"]
                has_vel = math.isfinite(vs) and all(math.isfinite(x) for x in tuple(b["v"]) + tuple(b["w"]))
                new_vel = has_vel and not (self.dedup and vs == body.last_vel_stamp)
                if new_pose:
                    body.last_stamp = b["stamp"]
                    body.last_new = now
                    t = self._map(b["stamp"], now) if clock_done else self._stamp(b["stamp"], now)
                    clock_done = True
                    self._publish_pose(body, t, b)
                if new_vel:
                    body.last_vel_stamp = vs
                    body.last_vel_new = now
                    t = self._map(vs, now) if clock_done else self._stamp(vs, now)
                    clock_done = True
                    self._publish_velocity(body, t, b)

    def _map(self, t_send, now):
        """Stamp with the current clock mapping (no update)."""
        if self.stamp_mode == "receive":
            return now
        if self.stamp_mode == "sender" or self.offset is None:
            return t_send
        return t_send + self.offset

    def _stamp(self, t_send, now):
        if self.stamp_mode != "auto":
            return self._map(t_send, now)
        off = now - t_send
        if self.offset is None or abs(off - self.offset) > 1.0:     # first packet or a clock jump: restart
            self.offset = off
        else:
            self.offset = min(self.offset + self.drift * (now - self.last_local), off)
        self.last_local = now
        return t_send + self.offset

    def _world(self, v):
        """A vector (velocity) from the mocap frame to the world frame: Y-up -> Z-up, then the room rotation."""
        if self.y_up:
            v = Y_UP_TO_Z_UP @ v
        if self.world_moved:
            v = self.world_R @ v
        return v

    def _publish_pose(self, body, t, b):
        p, R = np.array(b["p"]), quat_to_R(np.array(b["q"]))
        if self.y_up:
            p, R = Y_UP_TO_Z_UP @ p, Y_UP_TO_Z_UP @ R
        if self.world_moved:     # mocap frame -> room (world) frame
            p, R = self.world_R @ p + self.world_t, self.world_R @ R
        q = R_to_quat(R) if (self.y_up or self.world_moved) else np.array(b["q"])
        m = PoseStamped()
        to_stamp(m.header.stamp, t)
        m.header.frame_id = self.frame_id
        m.pose.position.x, m.pose.position.y, m.pose.position.z = [float(x) for x in p]
        o = m.pose.orientation
        o.x, o.y, o.z, o.w = [float(x) for x in q]
        body.pub_pose.publish(m)
        body.window += 1
        body.last_p = p

    def _publish_velocity(self, body, t, b):
        v, w = self._world(np.array(b["v"])), self._world(np.array(b["w"]))
        m = TwistStamped()
        to_stamp(m.header.stamp, t)
        m.header.frame_id = self.frame_id
        m.twist.linear.x, m.twist.linear.y, m.twist.linear.z = [float(x) for x in v]
        m.twist.angular.x, m.twist.angular.y, m.twist.angular.z = [float(x) for x in w]
        body.pub_vel.publish(m)
        body.vwindow += 1

    def _report(self):
        log = self.get_logger()
        now = time.time()
        with self.lock:
            c = dict(self.c)
            self.c["identical"] = self.c["multi"] = 0
            last = self.last_rx
            win = {k: b.window for k, b in self.bodies.items()}
            vwin = {k: b.vwindow for k, b in self.bodies.items()}
            for b in self.bodies.values():
                b.window = b.vwindow = 0
        if last is None:
            log.warn("NOTHING received on udp port %d. Lab PC: target_ip must be this PC (hostname -I), port %d; "
                     "the sender stays silent until a pose topic publishes. "
                     "Check with: make mocap_probe" % (self.port, self.port))
            return
        if now - last > 2.0:
            log.warn("packets stopped %.1f s ago (sender stopped? network?)" % (now - last))
            return
        if c["bad"] and self.fmt is None:
            log.warn("packets arrive but have an unknown size (%d bytes; known: %s)" % (self.bad_len, sorted(BY_SIZE)))
            return
        parts = []
        stale = []
        no_vel = []
        for k in sorted(self.bodies):
            b = self.bodies[k]
            if b.last_new is None or now - b.last_new > 1.0:
                state = "NOT UPDATING" if b.last_p is not None else "absent"
                stale.append(b.name)
            else:
                state = "pose %.0f Hz" % (win[k] / 5.0)
                if b.last_vel_new is None or now - b.last_vel_new > 1.0:
                    state += ", NO VELOCITY"
                    no_vel.append(b.name)
                else:
                    state += ", velocity %.0f Hz" % (vwin[k] / 5.0)
            at = " at (%.3f, %.3f, %.3f)" % tuple(b.last_p) if b.last_p is not None else ""
            parts.append("%s = body %d: %s%s" % (b.name, k, state, at))
        msg = "%s from %s | %s | packets %d, lost %d" % (self.fmt, ",".join(sorted(self.sources)), " | ".join(parts),
                                                        c["packets"], c["lost"])
        if self.stamp_mode == "auto" and self.offset is not None:
            msg += ", clock offset %.3f s" % self.offset
        problems = []
        if c["multi"] and c["identical"] >= 0.9 * c["multi"]:
            problems.append("two bodies are IDENTICAL in the packets: on the lab PC two of the sender's body topics point "
                            "at the same mocap body. On the lab PC: rosnode info /ros1_udp_sender (which topics it reads), "
                            "rosparam get /ros1_udp_sender (old _param:= values stay on the parameter server and override "
                            "the defaults in the code: rosparam delete /ros1_udp_sender), and rostopic echo -n 1 on its "
                            "/qualisys/*/pose topics (must differ)")
        if stale:
            problems.append("%s not updating: the mocap lost it, the sender doesn't send it, or body_names has the wrong "
                            "slot order (make mocap_probe shows what each slot carries)" % ", ".join(stale))
        if no_vel:
            problems.append("no velocity for %s: the sender has no /qualisys/<body>/velocity for that slot, or the mocap driver does "
                            "not publish it (the velocity must be the inertial TwistStamped, not the odom twist)" % ", ".join(no_vel))
        if problems:
            log.warn(msg + "\n  PROBLEM: " + "\n  PROBLEM: ".join(problems))
        else:
            log.info(msg)

    def destroy_node(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    try:
        node = UdpReceiver()
    except (RuntimeError, ValueError) as ex:
        print("ERROR: %s" % ex)
        rclpy.shutdown()
        raise SystemExit(1)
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
