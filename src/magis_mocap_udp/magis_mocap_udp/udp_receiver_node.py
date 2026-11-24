"""ROS 2 receiver for the lab's mocap UDP bridge.

The lab packet ("!I30d", ros1_udp_sender.py / our ros1_udp_sender_mocap.py) carries TWO mocap bodies (pose + velocity each).
Each one gets a role and its own topics:

  /mocap/plate/pose       PoseStamped     the ArUco plate / drone (packet body `plate_body`, default 2)
  /mocap/plate/velocity   TwistStamped
  /mocap/plate/rpy_deg    Vector3Stamped  roll, pitch, yaw [deg] (ZYX)
  /mocap/camera/pose      PoseStamped     the mocap body on the camera (packet body `camera_body`, default 1; 0 = none)
  /mocap/camera/velocity, /mocap/camera/rpy_deg
and with `extrinsics_file` (calibration/output/cameras_mocap.yaml) the plate expressed like magis_aruco's /droneK/odom_in
(base_link: marker centre - 32 mm, FLU, nose = marker top):
  /mocap/plate/drone_pose, /mocap/plate/drone_rpy_deg

Also reads the 1-body / legacy / old pose-only packets (protocol.py); a body the packet doesn't carry is not published.
The lab sender sends at a fixed 100 Hz and repeats the last pose when nothing is new: repeated stamps are dropped
(`dedup`). If both bodies in the packets are IDENTICAL the sender has the same topic for both (a lab-PC setting): logged.

Time stamps (`stamp`):
  auto     (default) the sender's stamp moved onto this PC's clock: offset = running minimum of (receive - send) with a
           small drift allowance. Keeps the mocap's own timing, needs no NTP; the minimum network delay (~1 ms) stays in.
  receive  this PC's clock when the packet arrived (adds network + sender-timer jitter, up to 10 ms with the lab sender)
  sender   the sender's stamp unchanged (only if both PCs are synchronised with chrony / NTP)

The defaults follow the lab sender (rishabh_ros1_udp_sender.py): body 1 = "mf" slot = /qualisys/cam,
body 2 = "ship" slot = /qualisys/marker_1 (the plate).

Parameters: port 5555, bind_ip 0.0.0.0, plate_body 2, camera_body 1, frame_id mocap, topic_prefix /mocap, stamp auto,
dedup true, y_up false (true: mocap is Y-up, convert to Z-up: x, y, z -> x, -z, y), extrinsics_file "", drift_ppm 100.
"""
import socket
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3Stamped
from rclpy.node import Node

from .protocol import BY_SIZE, decode
from .se3 import R_to_quat, quat_to_R, rpy_from_R

Y_UP_TO_Z_UP = np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def to_stamp(msg_stamp, t):
    sec = int(t)
    ns = int(round((t - sec) * 1e9))
    if ns >= 1000000000:
        sec, ns = sec + 1, ns - 1000000000
    msg_stamp.sec, msg_stamp.nanosec = sec, ns


class Role(object):
    """One mocap body with a role (plate / camera): its publishers and counters."""

    def __init__(self, node, name, index, prefix):
        self.name, self.index = name, index
        base = "%s/%s" % (prefix, name)
        self.pose = node.create_publisher(PoseStamped, base + "/pose", 50)
        self.vel = node.create_publisher(TwistStamped, base + "/velocity", 50)
        self.rpy = node.create_publisher(Vector3Stamped, base + "/rpy_deg", 50)
        self.last_stamp = None
        self.last_new = None
        self.last_p = None
        self.n = self.window = self.repeated = self.absent = 0


class UdpReceiver(Node):
    def __init__(self):
        super().__init__("mocap_udp_receiver")
        self.port = int(self.declare_parameter("port", 5555).value)
        self.bind_ip = self.declare_parameter("bind_ip", "0.0.0.0").value
        plate_body = int(self.declare_parameter("plate_body", 2).value)
        camera_body = int(self.declare_parameter("camera_body", 1).value)
        self.frame_id = self.declare_parameter("frame_id", "mocap").value
        prefix = self.declare_parameter("topic_prefix", "/mocap").value.rstrip("/")
        self.stamp_mode = self.declare_parameter("stamp", "auto").value
        self.dedup = bool(self.declare_parameter("dedup", True).value)
        self.y_up = bool(self.declare_parameter("y_up", False).value)
        self.drift = float(self.declare_parameter("drift_ppm", 100.0).value) * 1e-6
        extr = self.declare_parameter("extrinsics_file", "").value
        if self.stamp_mode not in ("auto", "receive", "sender"):
            raise ValueError("stamp must be auto, receive or sender")
        if plate_body not in (1, 2) or camera_body not in (0, 1, 2) or plate_body == camera_body:
            raise ValueError("plate_body must be 1 or 2, camera_body 0 (none), 1 or 2, and different")

        self.roles = {plate_body: Role(self, "plate", plate_body, prefix)}
        if camera_body:
            self.roles[camera_body] = Role(self, "camera", camera_body, prefix)
        self.plate = self.roles[plate_body]
        self.R_BM = None
        if extr:
            from .common import load_extrinsics
            e = load_extrinsics(extr)
            self.R_BM, self.t_BM = e["R_BM"], e["t_BM"]
            self.pub_dpose = self.create_publisher(PoseStamped, prefix + "/plate/drone_pose", 50)
            self.pub_drpy = self.create_publisher(Vector3Stamped, prefix + "/plate/drone_rpy_deg", 50)
            self.get_logger().info("extrinsics %s: also publishing %s/plate/drone_pose (body -> marker t=%s mm)"
                                   % (extr, prefix, np.round(1e3 * self.t_BM, 1).tolist()))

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
        self.c = dict(packets=0, lost=0, bad=0, identical=0, two_body=0)
        self.fmt = None
        self.bad_len = None
        self.sources = set()
        self.last_rx = None
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()
        self.create_timer(5.0, self._report)
        self.get_logger().info("listening on udp://%s:%d: packet body %d -> %s/plate/*, %s (frame %s, stamp %s%s)" % (
            self.bind_ip, self.port, plate_body, prefix,
            "body %d -> %s/camera/*" % (camera_body, prefix) if camera_body else "no camera body",
            self.frame_id, self.stamp_mode, ", Y-up -> Z-up" if self.y_up else ""))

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
                if len(bodies) == 2 and bodies[0] and bodies[1]:
                    self.c["two_body"] += 1
                    if bodies[0]["p"] == bodies[1]["p"] and bodies[0]["q"] == bodies[1]["q"]:
                        self.c["identical"] += 1
            # the plate first: it drives the clock-offset estimate
            order = [self.plate.index] + [k for k in self.roles if k != self.plate.index]
            for k in order:
                role = self.roles[k]
                b = bodies[k - 1] if k <= len(bodies) else None
                if b is None:
                    role.absent += 1
                    continue
                if self.dedup and b["stamp"] == role.last_stamp:
                    role.repeated += 1
                    continue
                role.last_stamp = b["stamp"]
                role.last_new = now
                t = self._stamp(b["stamp"], now) if role is self.plate else self._map(b["stamp"], now)
                self._publish(role, t, b)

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

    def _publish(self, role, t, b):
        p, q = np.array(b["p"]), np.array(b["q"])
        v, w = np.array(b["v"]), np.array(b["w"])
        R = quat_to_R(q)
        if self.y_up:
            p, R, v, w = Y_UP_TO_Z_UP @ p, Y_UP_TO_Z_UP @ R, Y_UP_TO_Z_UP @ v, Y_UP_TO_Z_UP @ w
            q = R_to_quat(R)
        role.pose.publish(self._pose_msg(t, p, q))
        role.vel.publish(self._twist_msg(t, v, w))
        role.rpy.publish(self._rpy_msg(t, R))
        role.n += 1
        role.window += 1
        role.last_p = p
        if role is self.plate and self.R_BM is not None:
            from .common import body_to_drone
            Rd, pd = body_to_drone(R, p, self.R_BM, self.t_BM)
            self.pub_dpose.publish(self._pose_msg(t, pd, R_to_quat(Rd)))
            self.pub_drpy.publish(self._rpy_msg(t, Rd))

    def _pose_msg(self, t, p, q):
        m = PoseStamped()
        to_stamp(m.header.stamp, t)
        m.header.frame_id = self.frame_id
        m.pose.position.x, m.pose.position.y, m.pose.position.z = [float(x) for x in p]
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = [float(x) for x in q]
        return m

    def _twist_msg(self, t, v, w):
        m = TwistStamped()
        to_stamp(m.header.stamp, t)
        m.header.frame_id = self.frame_id
        m.twist.linear.x, m.twist.linear.y, m.twist.linear.z = [float(x) for x in v]
        m.twist.angular.x, m.twist.angular.y, m.twist.angular.z = [float(x) for x in w]
        return m

    def _rpy_msg(self, t, R):
        m = Vector3Stamped()
        to_stamp(m.header.stamp, t)
        m.header.frame_id = self.frame_id
        m.vector.x, m.vector.y, m.vector.z = [float(x) for x in np.degrees(rpy_from_R(R))]
        return m

    def _report(self):
        log = self.get_logger()
        now = time.time()
        with self.lock:
            c = dict(self.c)
            self.c["identical"] = self.c["two_body"] = 0
            last = self.last_rx
            win = {k: r.window for k, r in self.roles.items()}
            for r in self.roles.values():
                r.window = 0
        if last is None:
            log.warn("NOTHING received on udp port %d. Lab PC: target_ip must be this PC (hostname -I), port %d; "
                     "the lab sender stays silent until ALL its topics publish (use ros1_udp_sender_mocap.py). "
                     "Check with: make mocap_probe" % (self.port, self.port))
            return
        if now - last > 2.0:
            log.warn("packets stopped %.1f s ago (sender stopped? network?)" % (now - last))
            return
        if c["bad"] and self.fmt is None:
            log.warn("packets arrive but have an unknown size (%d bytes; known: %s)" % (self.bad_len, sorted(BY_SIZE)))
            return
        parts = []
        for k in sorted(self.roles):
            r = self.roles[k]
            if r.last_new is None or now - r.last_new > 1.0:
                state = "NOT UPDATING" if r.last_p is not None else "absent"
            else:
                state = "%.0f Hz" % (win[k] / 5.0)
            at = " at (%.3f, %.3f, %.3f)" % tuple(r.last_p) if r.last_p is not None else ""
            parts.append("%s = body %d: %s%s" % (r.name, k, state, at))
        msg = "%s from %s | %s | packets %d, lost %d" % (self.fmt, ",".join(sorted(self.sources)), " | ".join(parts),
                                                        c["packets"], c["lost"])
        if self.stamp_mode == "auto" and self.offset is not None:
            msg += ", clock offset %.3f s" % self.offset
        problems = []
        if c["two_body"] and c["identical"] >= 0.9 * c["two_body"]:
            problems.append("body 1 and body 2 are IDENTICAL in the packets: on the lab PC both of the sender's body "
                            "topics point at the same mocap body. On the lab PC: rosnode info /ros1_udp_sender (which topics it reads), "
                            "rosparam get /ros1_udp_sender (old _param:= values stay on the parameter server and override "
                            "the defaults in the code: rosparam delete /ros1_udp_sender), and rostopic echo -n 1 on "
                            "/qualisys/cam/pose and /qualisys/marker_1/pose (must differ)")
        if self.plate.last_new is None or now - self.plate.last_new > 1.0:
            problems.append("plate pose not updating: mocap lost it, or it is the other body (swap with MOCAP_PLATE=1 MOCAP_CAMERA=2)")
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
