"""ROS 2 node around the cascade core. One node per drone, run in the drone's namespace.

Inputs  (relative names, /droneK/...):
  cmd_vel   geometry_msgs/Twist  linear = velocity setpoint (m/s), angular.z = yaw rate (rad/s)
  cmd_pos   geometry_msgs/Twist  linear = position setpoint (m, world ENU), angular.z = yaw (rad)
  odom      nav_msgs/Odometry    feedback (magis_mocap: world pose and velocity)
  magisros/state                 armed flag
The most recent of cmd_vel / cmd_pos selects the mode.
Output: rpty (magisros_msgs/Rpty), only while active; released (all 0) otherwise.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.msg import Rpty, State as FcuState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import Trigger

from .core import Cascade, Params, Setpoint, State, yaw_from_quat

IDLE, ACTIVE = "idle", "active"


class Controller(Node):
    def __init__(self):
        super().__init__("controller")
        self.rate = self.declare_parameter("rate", 50.0).value
        self.vel_frame = self.declare_parameter("velocity_frame", "world").value
        self.sp_timeout = self.declare_parameter("setpoint_timeout", 0.5).value
        self.odom_timeout = self.declare_parameter("odom_timeout", 0.3).value
        if self.vel_frame not in ("world", "body"):
            raise ValueError("velocity_frame must be 'world' or 'body'")
        defaults = Params()
        self.params = Params(**{k: self.declare_parameter(k, getattr(defaults, k)).value
                                for k in defaults.__dataclass_fields__})
        self.cascade = Cascade(self.params)

        self.state = None
        self.t_odom = None
        self.armed = False
        self.sp = None
        self.t_sp = None
        self.mode_state = IDLE

        self.pub = self.create_publisher(Rpty, "rpty", 10)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Twist, "cmd_pos", self.on_cmd_pos, 10)
        self.create_subscription(FcuState, "magisros/state", self.on_state, 10)
        self.create_service(Trigger, "controller/release", self.on_release)
        self.last = self.now()
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- inputs ------------------------------------------------------------------------------
    def on_odom(self, m: Odometry):
        q, p, v = m.pose.pose.orientation, m.pose.pose.position, m.twist.twist.linear
        self.state = State((p.x, p.y, p.z), (v.x, v.y, v.z), yaw_from_quat(q.x, q.y, q.z, q.w))
        self.t_odom = self.now()

    def on_state(self, m: FcuState):
        was = self.armed
        self.armed = bool(m.armed)
        if was and not self.armed:
            self.go_idle("disarmed")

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
    def activate(self):
        if self.mode_state == IDLE:
            self.cascade.reset()
            self.mode_state = ACTIVE
            self.last = self.now()
            self.get_logger().info("controller active (%s mode)" % self.sp.mode)

    def go_idle(self, why):
        if self.mode_state == ACTIVE:
            self.get_logger().info("controller idle: " + why)
        self.mode_state = IDLE
        self.sp = None
        self.pub.publish(Rpty())   # all 0: release, firmware centres the sticks and holds altitude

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
        out = self.cascade.update(self.state, self.sp, dt)
        self.pub.publish(Rpty(roll=out.roll, pitch=out.pitch, throttle=out.throttle, yaw=out.yaw))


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
