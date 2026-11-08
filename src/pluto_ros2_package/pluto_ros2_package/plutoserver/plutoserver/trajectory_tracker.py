#!/usr/bin/env python3
"""Multi-Drone Swarm Trajectory Controller.

Controls up to N drones (default 4) for Task 1 or Task 2.
Subscribes to /droneK/odom and publishes to /droneK/drone_command.
"""

import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from custom_msgs.msg import PlutoMsg
from geometry_msgs.msg import Quaternion


def quat_to_yaw(q: Quaternion) -> float:
    """Extract yaw angle (radians) from quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class DroneController:
    def __init__(self, node: Node, name: str, drone_idx: int):
        self.node = node
        self.name = name
        self.idx = drone_idx
        self.odom = None
        self.pos = None
        self.yaw = 0.0

        # Initial spawn locations (for 4 drones spaced 1.0m on grid)
        # 0: (-0.5, -0.5), 1: (0.5, -0.5), 2: (-0.5, 0.5), 3: (0.5, 0.5)
        cols = 2
        spacing = 1.0
        self.spawn_x = round(((drone_idx % cols) - 0.5) * spacing, 3)
        self.spawn_y = round(((drone_idx // cols) - 0.5) * spacing, 3)
        self.spawn_z = 1.2

        # Publishers & Subscribers
        self.cmd_pub = node.create_publisher(PlutoMsg, f"/{name}/drone_command", 10)
        node.create_subscription(Odometry, f"/{name}/odom", self._on_odom, 10)

        # PID state
        self.prev_ex = 0.0
        self.prev_ey = 0.0
        self.prev_ez = 0.0

    def _on_odom(self, msg: Odometry):
        self.odom = msg
        self.pos = msg.pose.pose.position
        self.yaw = quat_to_yaw(msg.pose.pose.orientation)

    def compute_control(self, target_x: float, target_y: float, target_z: float, dt: float):
        """Computes roll, pitch, yaw, throttle sticks from position error."""
        if self.pos is None:
            return

        # Position errors in world ENU frame
        ex = target_x - self.pos.x
        ey = target_y - self.pos.y
        ez = target_z - self.pos.z

        # Derivative terms
        dex = (ex - self.prev_ex) / dt if dt > 0 else 0.0
        dey = (ey - self.prev_ey) / dt if dt > 0 else 0.0
        dez = (ez - self.prev_ez) / dt if dt > 0 else 0.0

        self.prev_ex = ex
        self.prev_ey = ey
        self.prev_ez = ez

        # PD gains
        kp_xy = 3.2
        kd_xy = 1.6
        kp_z = 2.0
        kd_z = 0.8

        # Desired world acceleration / control effort
        ax_world = kp_xy * ex + kd_xy * dex
        ay_world = kp_xy * ey + kd_xy * dey
        climb_rate = kp_z * ez + kd_z * dez

        # Rotate world acceleration into drone heading frame
        cos_psi = math.cos(self.yaw)
        sin_psi = math.sin(self.yaw)
        a_fwd = ax_world * cos_psi + ay_world * sin_psi
        a_left = -ax_world * sin_psi + ay_world * cos_psi

        # Convert acceleration to tilt angles in degrees
        g = 9.81
        pitch_deg = math.atan2(a_fwd, g) * (180.0 / math.pi)
        roll_deg = -math.atan2(a_left, g) * (180.0 / math.pi)

        # Clamp max tilt to 12 degrees for stability
        max_tilt = 12.0
        pitch_deg = max(-max_tilt, min(max_tilt, pitch_deg))
        roll_deg = max(-max_tilt, min(max_tilt, roll_deg))

        # Build PlutoMsg
        # ~14 us per degree tilt, 1500 = neutral
        # ~430 us per m/s climb rate
        msg = PlutoMsg()
        msg.rc_roll = int(1500 + 14.0 * roll_deg)
        msg.rc_pitch = int(1500 + 14.0 * pitch_deg)
        msg.rc_yaw = 1500  # Maintain forward heading

        if abs(climb_rate) < 0.03:
            msg.rc_throttle = 1500
        else:
            throttle_offset = math.copysign(max(50.0, 430.0 * abs(climb_rate)), climb_rate)
            msg.rc_throttle = int(max(1100, min(1900, 1500 + throttle_offset)))

        # AUX channels:
        # aux1 = 1800 (normal heading relative to nose)
        # aux2 = 1000 (standard dev off)
        # aux3 = 1500 (altitude hold)
        # aux4 = 1500 (armed)
        msg.rc_aux1 = 1800
        msg.rc_aux2 = 1000
        msg.rc_aux3 = 1500
        msg.rc_aux4 = 1500
        msg.command_type = 0
        msg.pluto_index = self.idx

        self.cmd_pub.publish(msg)


class TrajectoryTracker(Node):
    def __init__(self):
        super().__init__("trajectory_tracker")

        self.declare_parameter("task", 1)
        self.declare_parameter("count", 4)
        self.declare_parameter("rate", 50.0)

        self.task = int(self.get_parameter("task").value)
        self.count = int(self.get_parameter("count").value)
        self.rate = float(self.get_parameter("rate").value)

        self.get_logger().info(f"Initializing TrajectoryTracker: Task {self.task}, {self.count} Drones")

        # Initialize individual drone controllers
        self.drones = [
            DroneController(self, f"drone{i + 1}", i)
            for i in range(self.count)
        ]

        self.start_time = None
        self.dt = 1.0 / self.rate
        self.timer = self.create_timer(self.dt, self._on_timer)

    def _get_target_state(self, drone_idx: int, t: float):
        """Generates target (x, y, z) for Task 1 or Task 2.
        
        CUSTOMIZE YOUR WAYPOINTS / TRAJECTORIES HERE.
        """
        drone = self.drones[drone_idx]
        sx = drone.spawn_x
        sy = drone.spawn_y
        sz = 1.2

        # -------------------------------------------------------------
        # Phase 0: Takeoff and Initial Hover (first 8 seconds)
        # -------------------------------------------------------------
        if t < 8.0:
            return sx, sy, sz

        rel_t = t - 8.0

        if self.task == 1:
            # ---------------------------------------------------------
            # TASK 1: Synchronized Formation Waypoint Box Patrol
            # Drones expand from 1m to 2.4m formation and patrol corners
            # ---------------------------------------------------------
            cycle_time = 24.0
            phase = (rel_t % cycle_time) / cycle_time

            # Sign offsets for the 4 quadrants
            quad_x = 1.0 if sx >= 0 else -1.0
            quad_y = 1.0 if sy >= 0 else -1.0
            box_r = 1.2  # radius of box

            # 4 Waypoints per drone in its quadrant
            if phase < 0.25:
                # Corner 1
                return quad_x * box_r, quad_y * box_r, sz
            elif phase < 0.50:
                # Corner 2
                return quad_x * box_r, quad_y * (box_r * 0.3), sz + 0.2
            elif phase < 0.75:
                # Corner 3
                return quad_x * (box_r * 0.3), quad_y * (box_r * 0.3), sz
            else:
                # Corner 4
                return quad_x * (box_r * 0.3), quad_y * box_r, sz - 0.1

        else:
            # ---------------------------------------------------------
            # TASK 2: Synchronized Swarm Orbit (Circular Trajectory)
            # Drones rotate in a circle with 90-degree phase separation
            # ---------------------------------------------------------
            radius = 1.3
            omega = 0.35  # angular speed in rad/s (approx 18 s per orbit)
            phase_offset = drone_idx * (math.pi / 2.0)  # 90 deg separation

            # Ramp radius smoothly over first 4 seconds of motion
            r = min(radius, 0.7 + 0.6 * (min(rel_t, 4.0) / 4.0))
            theta = omega * rel_t + phase_offset

            tx = r * math.cos(theta)
            ty = r * math.sin(theta)
            tz = sz + 0.15 * math.sin(theta * 2.0)  # gentle altitude undulation
            return tx, ty, tz

    def _on_timer(self):
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now_sec

        t = now_sec - self.start_time

        for i, drone in enumerate(self.drones):
            tx, ty, tz = self._get_target_state(i, t)
            drone.compute_control(tx, ty, tz, self.dt)


def main(args=None):
    rclpy.init(args=args)
    tracker = TrajectoryTracker()
    try:
        rclpy.spin(tracker)
    except KeyboardInterrupt:
        pass
    finally:
        tracker.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
