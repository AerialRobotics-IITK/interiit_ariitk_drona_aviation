"""ROS 2 node around the cascade core. One node per drone, run in the drone's namespace.

Inputs  (relative names, /droneK/...):
  cmd_vel   geometry_msgs/Twist  linear = velocity setpoint (m/s), angular.z = yaw rate (rad/s)
  cmd_pos   geometry_msgs/Twist  linear = position setpoint (m, world ENU), angular.z = yaw (rad)
  cmd_ref   geometry_msgs/Twist  optional, with cmd_vel: linear = the position (m, world ENU) and
                                 angular.z = the yaw (rad) the cmd_vel sender steers toward. Used only
                                 as the tracking-error reference (not for control); while fresh it
                                 replaces the integrated cmd_vel (magis_formation publishes it)
  odom      nav_msgs/Odometry    feedback (magis_mocap: world pose and velocity)
  magisros/state                 armed flag
The most recent of cmd_vel / cmd_pos selects the mode.
Output: rpty (magisros_msgs/Rpty), only while active; released (all 0) otherwise.

z_mode 'direct' (else 'althold', the throttle is a climb-rate request to the firmware altitude
hold): after take-off, once above z_direct_min_alt and steady for z_direct_delay s, it asks
magisros (magisros/set_mode ANGLE) for manual throttle and flies z itself (core: vertical velocity
PI -> throttle = motor power). The stick is held at 1500 during the switch: 1500 is "hold" in
altitude hold and ~hover power in manual, so neither mode sees a jump. Going idle releases rpty,
and magisros then reverts to ALTHOLD with centred sticks in the same frame (it holds, it does not
fall); magisros also reverts if rpty stops for manual_throttle_timeout (controller dead). If
magisros/state reports ALTHOLD while direct, the controller follows and retries later.

Tracking error (while active, world frame ENU, error = reference - measured, see core.Tracker):
  controller/reference/{position,velocity,acceleration}   geometry_msgs/Vector3Stamped
  controller/measured/acceleration                        geometry_msgs/Vector3Stamped
  controller/error/{position,velocity,acceleration}       geometry_msgs/Vector3Stamped
  controller/error/yaw                                    std_msgs/Float64 (rad)
  controller/tracking                                     std_msgs/Float64MultiArray, everything
                                                          above in one message per tick (layout:
                                                          core.TRACKING_FIELDS, also in layout.dim)
Measured position and velocity are odom itself. RMS / max are logged every tracking_log_period s
and when the controller goes idle.
"""
import math

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from magisros_msgs.msg import Rpty, State as FcuState
from magisros_msgs.srv import SetMode
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension
from std_srvs.srv import Trigger

from .core import (CENTRE, TRACKING_FIELDS, AccelEstimator, Cascade, Params, Setpoint, State, Tracker,
                   roll_pitch_from_quat, tracking_row, yaw_from_quat)

IDLE, ACTIVE = "idle", "active"
Z_ALT, Z_SWITCHING, Z_DIRECT = "althold", "switching", "direct"


class Controller(Node):
    def __init__(self):
        super().__init__("controller")
        self.rate = self.declare_parameter("rate", 50.0).value
        self.vel_frame = self.declare_parameter("velocity_frame", "world").value
        self.sp_timeout = self.declare_parameter("setpoint_timeout", 0.5).value
        self.odom_timeout = self.declare_parameter("odom_timeout", 0.3).value
        self.publish_tracking = self.declare_parameter("publish_tracking", True).value
        accel_lpf_hz = self.declare_parameter("accel_lpf_hz", 5.0).value
        self.track_log_period = self.declare_parameter("tracking_log_period", 5.0).value
        if self.vel_frame not in ("world", "body"):
            raise ValueError("velocity_frame must be 'world' or 'body'")
        defaults = Params()
        self.params = Params(**{k: self.declare_parameter(k, getattr(defaults, k)).value
                                for k in defaults.__dataclass_fields__})
        if self.params.z_mode not in ("althold", "direct"):
            raise ValueError("z_mode must be 'althold' or 'direct'")
        self.z_min_alt = self.declare_parameter("z_direct_min_alt", 0.4).value
        self.z_delay = self.declare_parameter("z_direct_delay", 1.5).value
        self.z_retry = self.declare_parameter("z_direct_retry", 5.0).value
        self.cascade = Cascade(self.params)
        self.z_state = Z_ALT           # althold -> switching -> direct
        self.t_z = 0.0                 # when z_state last changed / the controller became active
        self.t_z_retry = 0.0
        self.fcu_mode = ""
        self.althold_reports = 0
        self.set_mode = self.create_client(SetMode, "magisros/set_mode")
        self.accel_est = AccelEstimator(accel_lpf_hz)
        self.tracker = Tracker(accel_lpf_hz, self.params.drag_ff_xy)
        self.t_track_log = None

        self.state = None
        self.t_odom = None
        self.armed = False
        self.sp = None
        self.t_sp = None
        self.ref = None              # cmd_ref: ((x, y, z), yaw), tracking reference in velocity mode
        self.t_ref = None
        self.mode_state = IDLE

        self.pub = self.create_publisher(Rpty, "rpty", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Twist, "cmd_pos", self.on_cmd_pos, 10)
        self.create_subscription(Twist, "cmd_ref", self.on_cmd_ref, 10)
        self.create_subscription(FcuState, "magisros/state", self.on_state, 10)
        self.create_service(Trigger, "controller/release", self.on_release)
        if self.publish_tracking:
            v3 = lambda name: self.create_publisher(Vector3Stamped, "controller/" + name, 10)  # noqa: E731
            self.track_pubs = {k: v3(k) for k in (
                "reference/position", "reference/velocity", "reference/acceleration",
                "measured/acceleration",
                "error/position", "error/velocity", "error/acceleration")}
            self.yaw_err_pub = self.create_publisher(Float64, "controller/error/yaw", 10)
            self.tracking_pub = self.create_publisher(Float64MultiArray, "controller/tracking", 50)
        self.last = self.now()
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- inputs ------------------------------------------------------------------------------
    def on_odom(self, m: Odometry):
        q, p, v = m.pose.pose.orientation, m.pose.pose.position, m.twist.twist.linear
        roll, pitch = roll_pitch_from_quat(q.x, q.y, q.z, q.w)
        self.state = State((p.x, p.y, p.z), (v.x, v.y, v.z), yaw_from_quat(q.x, q.y, q.z, q.w), roll, pitch)
        self.t_odom = self.now()
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.accel_est.update(stamp if stamp > 0.0 else self.t_odom, self.state.vel)

    def on_state(self, m: FcuState):
        was = self.armed
        self.armed = bool(m.armed)
        self.fcu_mode = m.mode
        if was and not self.armed:
            self.go_idle("disarmed")
        # direct z, but the firmware says altitude hold (magisros reverted: stale rpty, ...):
        # follow it, the throttle stick means climb rate again
        if self.z_state == Z_DIRECT and self.now() - self.t_z > 1.0 and m.mode.startswith("ALTHOLD"):
            self.althold_reports += 1
            if self.althold_reports >= 2:
                self.z_to_althold("firmware reports ALTHOLD")
        else:
            self.althold_reports = 0

    def on_cmd_vel(self, m: Twist):
        if not self.accept():
            return
        v = (m.linear.x, m.linear.y, m.linear.z)
        if self.vel_frame == "body" and self.state is not None:
            c, s = math.cos(self.state.yaw), math.sin(self.state.yaw)
            v = (c * v[0] - s * v[1], s * v[0] + c * v[1], v[2])
        if not all(math.isfinite(x) for x in v + (m.angular.z,)):
            return
        self.sp = Setpoint(mode="velocity", vel=v, yaw_rate=m.angular.z)
        self.t_sp = self.now()
        self.activate()

    def on_cmd_pos(self, m: Twist):
        if not self.accept():
            return
        vals = (m.linear.x, m.linear.y, m.linear.z, m.angular.z)
        if not all(math.isfinite(x) for x in vals):
            return
        self.sp = Setpoint(mode="position", pos=vals[:3], yaw=vals[3])
        self.t_sp = self.now()
        self.activate()

    def on_cmd_ref(self, m: Twist):
        vals = (m.linear.x, m.linear.y, m.linear.z, m.angular.z)
        if all(math.isfinite(x) for x in vals):
            self.ref = (vals[:3], vals[3])
            self.t_ref = self.now()

    def accept(self):
        """Setpoints need fresh odometry and an armed drone, else they are ignored (with a hint)."""
        if self.state is None or self.t_odom is None or self.now() - self.t_odom > self.odom_timeout:
            self.get_logger().warn("setpoint ignored: no fresh odom", throttle_duration_sec=2.0)
            return False
        if not self.armed:
            self.get_logger().warn("setpoint ignored: not armed (call arm, then take_off)",
                                   throttle_duration_sec=2.0)
            return False
        return True

    def on_release(self, _req, resp):
        self.go_idle("release service")
        resp.success, resp.message = True, "rpty released"
        return resp

    # ---- state machine -----------------------------------------------------------------------
    # ---- z: altitude hold <-> direct ------------------------------------------------------
    def z_to_althold(self, why):
        if self.z_state != Z_ALT:
            self.get_logger().warn("z: back to the firmware altitude hold (%s)" % why)
        self.z_state, self.t_z = Z_ALT, self.now()
        self.t_z_retry = self.t_z + self.z_retry
        self.cascade.z_direct = False

    def z_update(self, t):
        """Ask for manual throttle once airborne and steady (z_mode direct)."""
        if self.params.z_mode != "direct" or self.z_state != Z_ALT or t < self.t_z_retry:
            return
        st = self.state
        if t - self.t_z < self.z_delay or st.pos[2] < self.z_min_alt or abs(st.vel[2]) > 0.3:
            return
        if not self.set_mode.service_is_ready():
            self.get_logger().warn("z: magisros/set_mode not available, staying in altitude hold",
                                   throttle_duration_sec=10.0)
            return
        self.z_state, self.t_z = Z_SWITCHING, t
        fut = self.set_mode.call_async(SetMode.Request(mode="ANGLE"))
        fut.add_done_callback(self.on_z_switched)
        self.get_logger().info("z: requesting manual throttle at %.2f m (stick held at 1500)" % st.pos[2])

    def on_z_switched(self, fut):
        if self.z_state != Z_SWITCHING:
            return                                          # went idle meanwhile
        try:
            res = fut.result()
        except Exception as e:                              # noqa: BLE001
            res = None
            self.get_logger().warn("z: set_mode failed: %r" % (e,))
        if res is None or not res.success:
            self.z_to_althold("manual throttle refused: %s" % (res.message if res else "no answer"))
            return
        self.cascade.start_direct(self.state, CENTRE)       # the firmware sees 1500 right now
        self.cascade.z_direct = True
        self.z_state, self.t_z = Z_DIRECT, self.now()
        self.get_logger().info("z: direct (manual throttle, this controller flies z)")

    def activate(self):
        if self.mode_state == IDLE:
            self.cascade.reset()
            self.z_state, self.t_z, self.t_z_retry = Z_ALT, self.now(), 0.0
            self.tracker.reset()
            self.mode_state = ACTIVE
            self.last = self.now()
            self.t_track_log = self.last
            self.get_logger().info("controller active (%s mode)" % self.sp.mode)

    def go_idle(self, why):
        if self.mode_state == ACTIVE:
            self.get_logger().info("controller idle: " + why)
            if self.tracker.last is not None:
                self.get_logger().info(self.tracker.summary())
        self.mode_state = IDLE
        self.sp = None
        # all 0: release. In altitude hold the firmware centres the sticks and holds altitude; in
        # direct z magisros reverts to ALTHOLD with centred sticks in the same frame
        self.pub.publish(Rpty())
        self.z_state = Z_ALT
        self.cascade.z_direct = False

    def tick(self):
        if self.mode_state != ACTIVE:
            return
        t = self.now()
        if self.t_odom is None or t - self.t_odom > self.odom_timeout:
            self.get_logger().error("odom lost: releasing rpty (firmware holds level + altitude)")
            self.go_idle("odom lost")
            return
        if self.sp.mode == "velocity" and t - self.t_sp > self.sp_timeout:
            # stale velocity command: brake and hold where we are
            s = self.state
            self.sp = Setpoint(mode="position", pos=s.pos, yaw=s.yaw)
            self.t_sp = t
            self.get_logger().info("cmd_vel timeout: holding position", throttle_duration_sec=2.0)
        dt = min(max(t - self.last, 1e-3), 0.1)
        self.last = t
        self.z_update(t)
        out = self.cascade.update(self.state, self.sp, dt)
        throttle = CENTRE if self.z_state == Z_SWITCHING else out.throttle   # bridge during the switch
        self.pub.publish(Rpty(roll=out.roll, pitch=out.pitch, throttle=throttle, yaw=out.yaw))
        self.track(out, dt, t)

    def track(self, out, dt, t):
        ref = self.ref if self.t_ref is not None and t - self.t_ref <= self.sp_timeout else None
        tr = self.tracker.update(self.state, self.sp, out, self.accel_est.accel, dt, ref)
        if self.publish_tracking:
            stamp = self.get_clock().now().to_msg()
            for name, v in (("reference/position", tr.pos_ref), ("reference/velocity", tr.vel_ref),
                            ("reference/acceleration", tr.acc_ref),
                            ("measured/acceleration", tr.acc_meas),
                            ("error/position", tr.pos_err), ("error/velocity", tr.vel_err),
                            ("error/acceleration", tr.acc_err)):
                m = Vector3Stamped()
                m.header.stamp, m.header.frame_id = stamp, "world"
                m.vector.x, m.vector.y, m.vector.z = (float(x) for x in v)
                self.track_pubs[name].publish(m)
            self.yaw_err_pub.publish(Float64(data=float(tr.yaw_err)))
            m = Float64MultiArray(data=tracking_row(t, self.sp.mode, tr))
            m.layout.dim = [MultiArrayDimension(label=",".join(TRACKING_FIELDS),
                                                size=len(TRACKING_FIELDS), stride=len(TRACKING_FIELDS))]
            self.tracking_pub.publish(m)
        if self.track_log_period > 0.0 and t - self.t_track_log >= self.track_log_period:
            self.t_track_log = t
            self.get_logger().info(self.tracker.summary())


def main(args=None):
    rclpy.init(args=args)
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.go_idle("shutdown")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
