#!/usr/bin/env python3
"""
Example: your own position / velocity controller that flies MagisV2 with sticks only.

MagisV2 takes roll, pitch, yaw and throttle sticks (rc/override); this node closes the
outer loops itself and sends nothing else. Copy it to build your own controller.

  ros2 run magis_bringup example_stick_controller.py --drone drone1

Inputs (in the drone's namespace):
  /drone1/ctrl/setpoint   geometry_msgs/PoseStamped  go to a position (world frame, m) and yaw
  /drone1/ctrl/cmd_vel    geometry_msgs/Twist        fly a velocity (world frame, m/s, rad/s);
                                                     when it stops (0.5 s) the drone holds where it is
Feedback:
  /drone1/odom            nav_msgs/Odometry          position, velocity (world), attitude
Output:
  /drone1/magisros/rc/override  magisros_msgs/OverrideRCIn   [roll, pitch, throttle, yaw] in µs, 50 Hz

Stick map (MagisV2 angle + alt-hold mode, measured in SITL; see README "Write your own controller"):
  roll / pitch : tilt angle, ~14 µs per degree (linear to ~12°, saturates ~22°)
                 pitch > 1500 = nose down = accelerate forward; roll > 1500 = right side down
  yaw          : turn rate, ~375 µs per rad/s; yaw > 1500 = clockwise (ENU yaw rate negative)
  throttle     : climb rate in alt hold, ~430 µs per m/s, ±40 µs deadband; 1500 = hold altitude

The node is idle (sends nothing) until its first setpoint or cmd_vel, and goes idle again
when the drone disarms. Take off with magisros first, then command this node:
  ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from magisros_msgs.msg import OverrideRCIn, State
from nav_msgs.msg import Odometry
from rclpy.node import Node

G = 9.80665
US_PER_DEG = 14.0          # roll / pitch stick per degree of tilt
US_PER_RAD_S = 375.0       # yaw stick per rad/s of turn rate
US_PER_M_S = 430.0         # throttle stick per m/s of climb (alt hold)
THROTTLE_DEADBAND = 40.0   # µs around 1500 the firmware ignores
MAX_TILT_DEG = 12.0        # stay in the linear part of the stick map


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class StickController(Node):
    def __init__(self, drone):
        super().__init__("stick_controller", namespace=drone)
        # gains: position -> velocity, velocity -> acceleration (PI), yaw, altitude
        self.kp_pos, self.max_vel = 0.8, 0.5          # 1/s, m/s
        self.kp_vel, self.ki_vel = 1.5, 0.4           # 1/s, 1/s²
        self.kp_yaw, self.max_yaw_rate = 1.5, 1.0     # 1/s, rad/s
        self.kp_z, self.max_vz = 1.0, 0.5             # 1/s, m/s

        self.odom = None
        self.armed = False
        self.target = None          # (x, y, z, yaw) position mode; None = idle (sends nothing)
        self.vel_cmd = None         # (t, vx, vy, vz, wz) velocity mode
        self.integ = [0.0, 0.0]
        self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.create_subscription(PoseStamped, "ctrl/setpoint", self.on_setpoint, 10)
        self.create_subscription(Twist, "ctrl/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(State, "magisros/state", self.on_state, 10)
        self.rc = self.create_publisher(OverrideRCIn, "magisros/rc/override", 10)
        self.dt = 0.02
        self.create_timer(self.dt, self.step)    # 50 Hz
        self.get_logger().info("stick controller for /%s: send ctrl/setpoint (PoseStamped) or ctrl/cmd_vel (Twist)" % drone)

    # ---- inputs -----------------------------------------------------------------
    def on_odom(self, m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        self.odom = (p.x, p.y, p.z, v.x, v.y, v.z, yaw_of(m.pose.pose.orientation))

    def on_state(self, m):
        if self.armed and not m.armed:               # landed / disarmed: go passive again
            self.target, self.vel_cmd, self.integ = None, None, [0.0, 0.0]
            self.get_logger().info("disarmed: controller idle until the next setpoint / cmd_vel")
        self.armed = m.armed

    def on_setpoint(self, m):
        p = m.pose.position
        self.target = (p.x, p.y, p.z, yaw_of(m.pose.orientation))
        self.vel_cmd = None
        self.get_logger().info("setpoint x %.2f y %.2f z %.2f yaw %.0f deg" % (
            p.x, p.y, p.z, math.degrees(self.target[3])))

    def on_cmd_vel(self, m):
        self.vel_cmd = (time.monotonic(), m.linear.x, m.linear.y, m.linear.z, m.angular.z)
        if self.target is None and self.odom is not None:
            self.target = self.odom[0:3] + (self.odom[6],)

    # ---- control loop ---------------------------------------------------------------
    def step(self):
        if self.odom is None or self.target is None or not self.armed:
            return            # idle until the first setpoint / cmd_vel (and only while armed)
        x, y, z, vx, vy, vz, yaw = self.odom

        if self.vel_cmd and time.monotonic() - self.vel_cmd[0] < 0.5:
            # velocity mode: use the command; keep the target at the current pose so the
            # drone holds here when the commands stop
            _, vx_d, vy_d, vz_d, wz_d = self.vel_cmd
            self.target = (x, y, z, yaw)
        else:
            # position mode: P on position -> desired velocity, P on yaw -> turn rate
            tx, ty, tz, tyaw = self.target
            vx_d, vy_d = self.kp_pos * (tx - x), self.kp_pos * (ty - y)
            speed = math.hypot(vx_d, vy_d)
            if speed > self.max_vel:
                vx_d, vy_d = vx_d * self.max_vel / speed, vy_d * self.max_vel / speed
            vz_d = clamp(self.kp_z * (tz - z), -self.max_vz, self.max_vz)
            wz_d = clamp(self.kp_yaw * wrap(tyaw - yaw), -self.max_yaw_rate, self.max_yaw_rate)

        # velocity PI -> desired acceleration in the world frame
        ex, ey = vx_d - vx, vy_d - vy
        self.integ = [clamp(self.integ[0] + self.ki_vel * ex * self.dt, -1.0, 1.0),
                      clamp(self.integ[1] + self.ki_vel * ey * self.dt, -1.0, 1.0)]
        ax, ay = self.kp_vel * ex + self.integ[0], self.kp_vel * ey + self.integ[1]

        # world -> body (forward, left), then acceleration -> tilt angles
        a_fwd = math.cos(yaw) * ax + math.sin(yaw) * ay
        a_left = -math.sin(yaw) * ax + math.cos(yaw) * ay
        pitch_deg = clamp(math.degrees(math.atan2(a_fwd, G)), -MAX_TILT_DEG, MAX_TILT_DEG)    # + nose down
        roll_deg = clamp(math.degrees(math.atan2(-a_left, G)), -MAX_TILT_DEG, MAX_TILT_DEG)   # + right side down

        # angles / rates -> sticks (µs)
        roll_us = 1500 + US_PER_DEG * roll_deg
        pitch_us = 1500 + US_PER_DEG * pitch_deg
        yaw_us = 1500 - US_PER_RAD_S * wz_d                       # + rate (CCW) = stick left
        if abs(vz_d) < 0.03:
            thr_us = 1500                                         # hold altitude
        else:
            thr_us = 1500 + math.copysign(max(THROTTLE_DEADBAND + 10, US_PER_M_S * abs(vz_d)), vz_d)

        msg = OverrideRCIn()
        msg.channels = [int(clamp(roll_us, 1100, 1900)), int(clamp(pitch_us, 1100, 1900)),
                        int(clamp(thr_us, 1100, 1900)), int(clamp(yaw_us, 1100, 1900))]
        self.rc.publish(msg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drone", default="drone1")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = StickController(args.drone)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
