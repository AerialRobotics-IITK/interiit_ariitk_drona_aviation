"""~/setpoint_velocity/cmd_vel (TwistStamped) and cmd_vel_unstamped (Twist).

The firmware takes sticks, not velocities, so this plugin closes the loop:
  horizontal: velocity PI (needs odometry) -> tilt -> roll/pitch sticks
              (stick_per_deg 14: measured MagisV2 angle-mode steady state, ~14 us per degree)
  yaw rate: yaw_stick_per_rad_s 370 (measured in SITL: 50 us of stick -> 0.135 rad/s)
  vertical:   alt hold is velocity mode, stick = 1500 + 400 * vz (m/s)
  yaw:        rate, stick = 1500 - yaw_stick_per_rad_s * wz   (stick right = clockwise)

Frames: world ENU (frame_id '', 'map', 'odom', 'world') or body FLU ('base_link').
Odometry: param odom_topic (nav_msgs/Odometry, world-frame twist), e.g. Gazebo
ground truth /droneN/odom in sim; mocap/UWB on hardware. Without odometry only
vertical and yaw commands are applied.
"""
import math
import time

from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry

from .base import Plugin

GRAVITY = 9.80665


class SetpointVelocityPlugin(Plugin):
    name = "setpoint_velocity"

    def __init__(self, node):
        super().__init__(node)
        for name, default in (("odom_topic", "odom"), ("vel_kp", 1.2), ("vel_ki", 0.3), ("max_tilt_deg", 12.0),
                              ("stick_per_deg", 14.0), ("yaw_stick_per_rad_s", 370.0), ("max_vz", 1.0)):
            node.declare_parameter(name, default)
        self.p = lambda n: node.get_parameter(n).value
        self.cmd = None          # (t, vx, vy, vz, wz, body)
        self.odom = None         # (t, vx, vy, yaw)
        self.integ = [0.0, 0.0]
        g = self.cb_group
        node.create_subscription(TwistStamped, "~/setpoint_velocity/cmd_vel", self._on_stamped, 10, callback_group=g)
        node.create_subscription(Twist, "~/setpoint_velocity/cmd_vel_unstamped", self._on_twist, 10, callback_group=g)
        node.create_subscription(Odometry, self.p("odom_topic"), self._on_odom, 10, callback_group=g)
        node.create_timer(0.02, self._control, callback_group=g)
        self._last = time.monotonic()
        self._warned = 0.0

    def _on_stamped(self, msg):
        self._set(msg.twist, msg.header.frame_id == "base_link")

    def _on_twist(self, msg):
        self._set(msg, False)

    def _set(self, t, body):
        self.cmd = (time.monotonic(), t.linear.x, t.linear.y, t.linear.z, t.angular.z, body)

    def _on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (time.monotonic(), msg.twist.twist.linear.x, msg.twist.twist.linear.y, yaw)

    def _control(self):
        now = time.monotonic()
        dt, self._last = now - self._last, now
        if not self.cmd or now - self.cmd[0] > self.node.rc_timeout or not self.node.armed:
            self.integ = [0.0, 0.0]
            return
        _, vx, vy, vz, wz, body = self.cmd

        roll_s = pitch_s = 1500
        odom_ok = self.odom is not None and now - self.odom[0] < 0.5
        if odom_ok:
            _, ox, oy, yaw = self.odom
            c, s = math.cos(yaw), math.sin(yaw)
            if body:   # body FLU -> world ENU
                vx, vy = c * vx - s * vy, s * vx + c * vy
            ex, ey = vx - ox, vy - oy
            ki = float(self.p("vel_ki"))
            self.integ = [max(-1.0, min(1.0, self.integ[0] + ex * dt * ki)),
                          max(-1.0, min(1.0, self.integ[1] + ey * dt * ki))]
            kp = float(self.p("vel_kp"))
            ax, ay = kp * ex + self.integ[0], kp * ey + self.integ[1]       # desired accel, world
            a_fwd, a_left = c * ax + s * ay, -s * ax + c * ay
            tmax = float(self.p("max_tilt_deg"))
            pitch_deg = max(-tmax, min(tmax, math.degrees(math.atan2(a_fwd, GRAVITY))))     # + nose down
            roll_deg = max(-tmax, min(tmax, math.degrees(math.atan2(-a_left, GRAVITY))))    # + right down
            k = float(self.p("stick_per_deg"))
            pitch_s, roll_s = int(1500 + k * pitch_deg), int(1500 + k * roll_deg)
        elif (vx or vy) and now - self._warned > 5.0:
            self.log.warn("setpoint_velocity: no odometry on '%s'; horizontal velocity ignored" % self.p("odom_topic"))
            self._warned = now

        vz = max(-float(self.p("max_vz")), min(float(self.p("max_vz")), vz))
        throttle = int(1500 + 400 * vz)
        yaw_s = int(max(1100, min(1900, 1500 - float(self.p("yaw_stick_per_rad_s")) * wz)))
        self.node.set_sticks("setpoint_velocity", roll_s, pitch_s, throttle, yaw_s)
