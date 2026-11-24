"""drone_odom_publisher: world-frame odometry for every drone, the same topics in sim and on hardware.

Output contract (per drone <name>, e.g. drone1):
  /<name>/odom   nav_msgs/Odometry  header.frame_id = <world_frame> (ENU, z up)
                                    child_frame_id  = <name>/base_link (FLU)
                                    pose: world pose of the body
                                    twist: linear + angular velocity in the WORLD frame (mocap style)
  /<name>/pose   geometry_msgs/PoseStamped (same pose)
  TF             <world_frame> -> <name>/base_link

Sources (param `source`):
  gazebo  nav_msgs/Odometry ground truth from the Gazebo p3d plugin,   input_topic default /{name}/gz/odom
  pose    geometry_msgs/PoseStamped from a mocap system (OptiTrack / Vicon via vrpn_mocap, mocap4r2, ...),
          input_topic default /vrpn_mocap/{name}/pose ; velocity is estimated by differencing + low-pass
  odom    nav_msgs/Odometry from any estimator (magis_fusion, UWB, VIO), re-framed only; input_topic default /{name}/ekf2/px4/odom
  pose_velocity  the lab mocap (Qualisys): TWO topics per rigid body, both in the INERTIAL (world) frame:
          input_topic    geometry_msgs/PoseStamped   default /real/mocap/{name}/pose
          velocity_topic geometry_msgs/TwistStamped  default /real/mocap/{name}/velocity   (linear + angular, world frame)
          The two are combined into one Odometry: on every pose, the newest velocity is attached. The mocap `odom` is NOT
          used for this: its twist is in the body frame. If no velocity arrived for `velocity_timeout` seconds nothing is
          published (so the controller's odometry timeout lands the drone) and a warning says so.

  ros2 run magisros drone_odom_publisher --ros-args -p count:=4 -p source:=gazebo
  ros2 run magisros drone_odom_publisher --ros-args -p drones:="[drone1, drone2]" -p source:=pose \
      -p input_topic:="/vrpn_mocap/{name}/pose"
  ros2 run magisros drone_odom_publisher --ros-args -p count:=1 -p source:=pose_velocity \
      -p input_topic:="/real/mocap/{name}/pose" -p velocity_topic:="/real/mocap/{name}/velocity"

The mocap rigid body must be defined with x forward, y left, z up on the drone
(FLU), and its origin at the drone centre. Use /<name>/odom as feedback for your controllers.
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from tf2_ros import TransformBroadcaster

DEFAULT_INPUT = {"gazebo": "/{name}/gz/odom", "pose": "/vrpn_mocap/{name}/pose", "odom": "/{name}/ekf2/px4/odom",
                 "pose_velocity": "/real/mocap/{name}/pose"}
DEFAULT_VELOCITY = "/real/mocap/{name}/velocity"          # source pose_velocity


def _quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


class _Track:
    """Per drone state for the pose source: differencing velocity estimate."""

    def __init__(self):
        self.t = None
        self.p = None
        self.q = None
        self.v = [0.0, 0.0, 0.0]
        self.w = [0.0, 0.0, 0.0]


class MocapNode(Node):
    def __init__(self):
        super().__init__("drone_odom_publisher")
        self.declare_parameter("count", 1)
        self.declare_parameter("drones", [""])
        self.declare_parameter("source", "gazebo")
        self.declare_parameter("input_topic", "")
        self.declare_parameter("velocity_topic", "")        # pose_velocity source only
        self.declare_parameter("velocity_timeout", 0.2)     # pose_velocity source only: s, older velocity = no odom
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("velocity_lpf_hz", 15.0)     # pose source only
        self.declare_parameter("timeout", 0.5)              # warn when a drone's input stops

        names = [n for n in self.get_parameter("drones").value if n]
        if not names:
            names = ["drone%d" % (i + 1) for i in range(int(self.get_parameter("count").value))]
        self.source = self.get_parameter("source").value
        if self.source not in DEFAULT_INPUT:
            raise ValueError("source must be one of %s" % ", ".join(DEFAULT_INPUT))
        tmpl = self.get_parameter("input_topic").value or DEFAULT_INPUT[self.source]
        self.world = self.get_parameter("world_frame").value
        self.tf = TransformBroadcaster(self) if self.get_parameter("publish_tf").value else None
        self.lpf_hz = float(self.get_parameter("velocity_lpf_hz").value)
        self.timeout = float(self.get_parameter("timeout").value)
        vtmpl = self.get_parameter("velocity_topic").value or DEFAULT_VELOCITY
        self.vel_timeout = float(self.get_parameter("velocity_timeout").value)
        self.vel = {}                                         # name -> (arrival time [s, monotonic], TwistStamped)

        # mocap streams are best-effort at high rate; Gazebo p3d is reliable. Best effort subscriber reads both.
        qos_in = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.out = {}
        self.last_rx = {}
        self.tracks = {}
        for name in names:
            topic = tmpl.format(name=name)
            self.out[name] = (self.create_publisher(Odometry, "/%s/odom" % name, 10),
                              self.create_publisher(PoseStamped, "/%s/pose" % name, 10))
            self.last_rx[name] = time.monotonic()     # wall clock (sim time jumps at start); grace period before the first "no input" warning
            if self.source == "pose":
                self.tracks[name] = _Track()
                self.create_subscription(PoseStamped, topic, lambda m, n=name: self._on_pose(n, m), qos_in)
            elif self.source == "pose_velocity":
                vtopic = vtmpl.format(name=name)
                self.create_subscription(TwistStamped, vtopic, lambda m, n=name: self._on_velocity(n, m), qos_in)
                self.create_subscription(PoseStamped, topic, lambda m, n=name: self._on_pose_velocity(n, m), qos_in)
                topic = "%s + %s" % (topic, vtopic)
            else:
                self.create_subscription(Odometry, topic, lambda m, n=name: self._on_odom(n, m), qos_in)
            self.get_logger().info("%s: %s %s -> /%s/odom, /%s/pose, tf %s->%s/base_link" % (
                name, self.source, topic, name, name, self.world, name))
        self._stale = set()
        self._seen = set()
        self.create_timer(1.0, self._check)

    # -- sources -------------------------------------------------------------------------
    def _on_odom(self, name, msg):
        self._publish(name, msg.header.stamp, msg.pose.pose, msg.twist.twist.linear, msg.twist.twist.angular)

    def _on_velocity(self, name, msg):
        self.vel[name] = (time.monotonic(), msg)

    def _on_pose_velocity(self, name, msg):
        """A pose (world frame) with the newest velocity (world frame) of the same body -> one Odometry."""
        got = self.vel.get(name)
        if got is None or time.monotonic() - got[0] > self.vel_timeout:
            self.get_logger().warn("%s: no fresh velocity (%s): no odom published" % (
                name, "none received yet" if got is None else "%.2f s old" % (time.monotonic() - got[0])),
                throttle_duration_sec=2.0)
            return
        v = got[1].twist
        self._publish(name, msg.header.stamp, msg.pose, v.linear, v.angular)

    def _on_pose(self, name, msg):
        tr = self.tracks[name]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.position
        o = msg.pose.orientation
        q = (o.w, o.x, o.y, o.z)
        if tr.t is not None and t > tr.t:
            dt = t - tr.t
            a = 1.0 - math.exp(-2.0 * math.pi * self.lpf_hz * dt) if self.lpf_hz > 0 else 1.0
            v = ((p.x - tr.p[0]) / dt, (p.y - tr.p[1]) / dt, (p.z - tr.p[2]) / dt)
            # world angular velocity from dq = q * q_prev^-1 (small angle)
            if sum(x * y for x, y in zip(q, tr.q)) < 0:
                q = tuple(-x for x in q)
            dq = _quat_mul(q, (tr.q[0], -tr.q[1], -tr.q[2], -tr.q[3]))
            w = (2.0 * dq[1] / dt, 2.0 * dq[2] / dt, 2.0 * dq[3] / dt)
            tr.v = [tr.v[i] + a * (v[i] - tr.v[i]) for i in range(3)]
            tr.w = [tr.w[i] + a * (w[i] - tr.w[i]) for i in range(3)]
        elif tr.t is not None:
            return          # duplicate / out of order stamp
        tr.t, tr.p, tr.q = t, (p.x, p.y, p.z), q
        odom = Odometry()
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = tr.v
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = tr.w
        self._publish(name, msg.header.stamp, msg.pose, odom.twist.twist.linear, odom.twist.twist.angular)

    # -- output --------------------------------------------------------------------------
    def _publish(self, name, stamp, pose, lin, ang):
        self.last_rx[name] = time.monotonic()
        self._seen.add(name)
        child = name + "/base_link"
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.world
        odom.child_frame_id = child
        odom.pose.pose = pose
        odom.twist.twist.linear = lin
        odom.twist.twist.angular = ang
        ps = PoseStamped()
        ps.header = odom.header
        ps.pose = pose
        pub_odom, pub_pose = self.out[name]
        pub_odom.publish(odom)
        pub_pose.publish(ps)
        if self.tf:
            tf = TransformStamped()
            tf.header = odom.header
            tf.child_frame_id = child
            tf.transform.translation.x = pose.position.x
            tf.transform.translation.y = pose.position.y
            tf.transform.translation.z = pose.position.z
            tf.transform.rotation = pose.orientation
            self.tf.sendTransform(tf)

    def _check(self):
        now = time.monotonic()
        for name, t in self.last_rx.items():
            stale = now - t > max(self.timeout, 3.0 if name not in self._seen else 0.0)
            if stale and name not in self._stale:
                self.get_logger().warn("%s: no %s input" % (name, self.source))
                self._stale.add(name)
            elif not stale and name in self._stale:
                self.get_logger().info("%s: %s input ok" % (name, self.source))
                self._stale.discard(name)


def main(args=None):
    rclpy.init(args=args)
    node = MocapNode()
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
