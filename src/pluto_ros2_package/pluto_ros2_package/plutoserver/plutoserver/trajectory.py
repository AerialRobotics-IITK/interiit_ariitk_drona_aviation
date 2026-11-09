#!/usr/bin/env python3
"""Trajectory node: minimum-jerk tracking, flatness mapping, CBF safety.

Consumes formation targets from ``/formation/targets`` (geometry_msgs/PoseArray,
one pose per drone) and flies every drone with:

  * a rest-to-rest minimum-jerk quintic from its current position to its slot,
  * differential-flatness mapping (acceleration -> roll/pitch, climb -> throttle),
  * a CBF velocity-safety filter shared with the rest of the swarm.

Run it alone if another node publishes /formation/targets:

    ros2 run plutoserver trajectory_node --ros-args -p count:=4
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseArray, Quaternion
from custom_msgs.msg import PlutoMsg

from plutoserver.safety import CbfVelocityFilter, minimum_pair_distance


WAIT_TARGET = "WAIT_TARGET"
TAKEOFF = "TAKEOFF"
EXECUTE = "EXECUTE"
HOVER = "HOVER"
LAND = "LAND"
DONE = "DONE"

G = 9.81


def quat_to_yaw(q: Quaternion) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class MinJerkTrajectory:
    """Rest-to-rest minimum-jerk quintic with velocity/acceleration limits.

    p(tau) = p0 + (p1 - p0) * s(tau),   tau = t / T
    s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5

    Peak |v| = 1.875 * d / T, peak |a| = 5.7735 * d / T^2.
    """

    PEAK_VEL = 1.875
    PEAK_ACC = 5.773502691896258  # 10 / sqrt(3)

    def __init__(self, p0, p1, v_max, a_max, duration_safety=1.3,
                 min_duration=1.5):
        self.p0 = [float(v) for v in p0]
        self.p1 = [float(v) for v in p1]
        self.delta = [self.p1[k] - self.p0[k] for k in range(3)]
        self.distance = math.sqrt(sum(c * c for c in self.delta))
        if self.distance < 1.0e-6:
            self.T = max(min_duration, 0.5)
        else:
            t_vel = self.PEAK_VEL * self.distance / max(v_max, 1.0e-3)
            t_acc = math.sqrt(self.PEAK_ACC * self.distance / max(a_max, 1.0e-3))
            self.T = max(min_duration, t_vel, t_acc) * duration_safety
        self.peak_speed = self.PEAK_VEL * self.distance / self.T
        self.peak_accel = self.PEAK_ACC * self.distance / (self.T * self.T)

    def sample(self, t):
        if self.T <= 0.0:
            return self.p1, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        tau = max(0.0, min(1.0, t / self.T))
        tau2 = tau * tau
        tau3 = tau2 * tau
        tau4 = tau3 * tau
        tau5 = tau4 * tau
        s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5
        sd = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / self.T
        sdd = (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (self.T * self.T)
        p = [self.p0[k] + self.delta[k] * s for k in range(3)]
        v = [self.delta[k] * sd for k in range(3)]
        a = [self.delta[k] * sdd for k in range(3)]
        return p, v, a


class TrajectoryDrone:
    """Per-drone odometry, target and command state."""

    def __init__(self, node, name, idx):
        self.node = node
        self.name = name
        self.idx = idx
        self.pos = None
        self.vel = None
        self.yaw = 0.0
        self.target = None
        self.base_target = None
        self.target_vel = [0.0, 0.0, 0.0]
        self.target_stamp = None
        self.traj = None
        self.phase = WAIT_TARGET
        self.takeoff_started = None
        self.plan_started = None
        self.hover_started = None
        self.land_started = None

        self.cmd_pub = node.create_publisher(PlutoMsg, "/%s/drone_command" % name, 10)
        node.create_subscription(Odometry, "/%s/odom" % name, self._on_odom, 10)

    def _on_odom(self, msg):
        self.pos = msg.pose.pose.position
        self.vel = msg.twist.twist.linear
        self.yaw = quat_to_yaw(msg.pose.pose.orientation)

    def publish_sticks(self, roll_deg, pitch_deg, climb_rate, command_type=0):
        msg = PlutoMsg()
        msg.rc_roll = int(1500 + 14.0 * roll_deg)
        msg.rc_pitch = int(1500 + 14.0 * pitch_deg)
        msg.rc_yaw = 1500
        if abs(climb_rate) < 0.03:
            msg.rc_throttle = 1500
        else:
            offset = math.copysign(max(50.0, 430.0 * abs(climb_rate)), climb_rate)
            msg.rc_throttle = int(max(1100, min(1900, 1500 + offset)))
        msg.rc_aux1 = 1800
        msg.rc_aux2 = 1000
        msg.rc_aux3 = 1500
        msg.rc_aux4 = 1500
        msg.command_type = command_type
        msg.pluto_index = self.idx
        self.cmd_pub.publish(msg)

    def publish_takeoff(self):
        self.publish_sticks(0.0, 0.0, 0.0, command_type=1)

    def publish_land(self):
        self.publish_sticks(0.0, 0.0, 0.0, command_type=2)


class TrajectoryNode(Node):
    """Minimum-jerk trajectory execution for a swarm."""

    def __init__(self, default_motion="formation"):
        super().__init__("trajectory_node")

        self.declare_parameter("count", 4)
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("target_topic", "/formation/targets")

        # "formation": fly to /formation/targets once, then hover.
        # "wave": also track the moving /formation/wave_targets stream.
        self.declare_parameter("motion", default_motion)
        self.declare_parameter("wave_topic", "/formation/wave_targets")
        self.declare_parameter("target_vel_alpha", 0.35)

        # Kinodynamic limits and minimum-jerk timing
        self.declare_parameter("v_max", 2.5)
        self.declare_parameter("a_max", 2.0)
        self.declare_parameter("duration_safety", 1.3)
        self.declare_parameter("min_duration", 1.5)

        # Take-off / landing
        self.declare_parameter("takeoff_done_z", 0.9)
        self.declare_parameter("takeoff_timeout", 30.0)
        self.declare_parameter("land_at_end", False)
        self.declare_parameter("hover_time", 5.0)

        # Cascaded position -> velocity -> acceleration control
        self.declare_parameter("kp_pos", 0.9)
        self.declare_parameter("kp_vel", 3.5)
        self.declare_parameter("hover_pos_tolerance", 0.20)
        self.declare_parameter("hover_vel_tolerance", 0.25)
        self.declare_parameter("max_tilt_deg", 12.0)
        self.declare_parameter("max_climb_rate", 1.0)

        # Layer B safety filter
        self.declare_parameter("safety_enabled", True)
        self.declare_parameter("d_safe", 1.0)
        self.declare_parameter("sensing_radius", 4.5)
        self.declare_parameter("cbf_gamma", 1.5)
        self.declare_parameter("cbf_iterations", 3)

        self.count = int(self.get_parameter("count").value)
        self.rate = float(self.get_parameter("rate").value)
        self.target_topic = str(self.get_parameter("target_topic").value)
        self.motion = str(self.get_parameter("motion").value).lower()
        self.wave_topic = str(self.get_parameter("wave_topic").value)
        self.target_vel_alpha = float(self.get_parameter("target_vel_alpha").value)
        self.v_max = float(self.get_parameter("v_max").value)
        self.a_max = float(self.get_parameter("a_max").value)
        self.duration_safety = float(self.get_parameter("duration_safety").value)
        self.min_duration = float(self.get_parameter("min_duration").value)
        self.takeoff_done_z = float(self.get_parameter("takeoff_done_z").value)
        self.takeoff_timeout = float(self.get_parameter("takeoff_timeout").value)
        self.land_at_end = bool(self.get_parameter("land_at_end").value)
        self.hover_time = float(self.get_parameter("hover_time").value)
        self.kp_pos = float(self.get_parameter("kp_pos").value)
        self.kp_vel = float(self.get_parameter("kp_vel").value)
        self.hover_pos_tol = float(self.get_parameter("hover_pos_tolerance").value)
        self.hover_vel_tol = float(self.get_parameter("hover_vel_tolerance").value)
        self.max_tilt_deg = float(self.get_parameter("max_tilt_deg").value)
        self.max_climb_rate = float(self.get_parameter("max_climb_rate").value)

        self.safety_enabled = bool(self.get_parameter("safety_enabled").value)
        self.safety = CbfVelocityFilter(
            d_safe=float(self.get_parameter("d_safe").value),
            sensing_radius=float(self.get_parameter("sensing_radius").value),
            gamma=float(self.get_parameter("cbf_gamma").value),
            iterations=int(self.get_parameter("cbf_iterations").value),
            v_max=self.v_max,
        )

        self.drones = [
            TrajectoryDrone(self, "drone%d" % (i + 1), i)
            for i in range(self.count)
        ]

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.create_subscription(PoseArray, self.target_topic, self._on_targets, qos)
        if self.motion == "wave":
            self.create_subscription(
                PoseArray, self.wave_topic, self._on_stream_targets, qos
            )

        self.targets_received = False
        self.mission_complete = False
        self.last_safety_log = 0.0
        self.last_wait_log = 0.0
        self.last_wave_log = 0.0
        self.dt = 1.0 / self.rate
        self.create_timer(self.dt, self._on_timer)

        self.get_logger().info(
            "trajectory_node ready: %d drones, v_max=%.1f m/s, a_max=%.1f m/s^2, "
            "motion=%s, safety=%s"
            % (self.count, self.v_max, self.a_max, self.motion, self.safety_enabled)
        )

    # ------------------------------------------------------------------
    def _on_targets(self, msg):
        if len(msg.poses) < self.count:
            self.get_logger().warn(
                "target message has %d poses for %d drones" % (len(msg.poses), self.count)
            )
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        for i, drone in enumerate(self.drones):
            pose = msg.poses[i]
            drone.target = (
                float(pose.position.x),
                float(pose.position.y),
                float(pose.position.z),
            )
            drone.base_target = drone.target
            drone.target_vel = [0.0, 0.0, 0.0]
            drone.target_stamp = now
        first = not self.targets_received
        self.targets_received = True
        if first:
            self.get_logger().info(
                "received %d formation targets (%s)" % (self.count, msg.header.frame_id)
            )

    def _on_stream_targets(self, msg):
        """Track a continuously moving target stream (wave mode)."""
        if self.motion != "wave" or len(msg.poses) < self.count:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        alpha = max(0.0, min(1.0, self.target_vel_alpha))
        for i, drone in enumerate(self.drones):
            pose = msg.poses[i]
            new_target = (
                float(pose.position.x),
                float(pose.position.y),
                float(pose.position.z),
            )
            if drone.target is not None and drone.target_stamp is not None:
                dt = now - drone.target_stamp
                if 1.0e-3 < dt < 0.5:
                    raw = [
                        (new_target[k] - drone.target[k]) / dt
                        for k in range(3)
                    ]
                    drone.target_vel = [
                        drone.target_vel[k] + alpha * (raw[k] - drone.target_vel[k])
                        for k in range(3)
                    ]
            drone.target = new_target
            drone.target_stamp = now

    def _desired_target(self, drone, now):
        """Current setpoint and feed-forward velocity.

        In wave mode, if the stream stops (wave node stopped, finished or
        crashed), fall back to the assigned formation slot so the swarm
        returns to the shape instead of holding the last wave offset.
        """
        if self.motion != "wave":
            return drone.target, (0.0, 0.0, 0.0)
        if drone.target_stamp is None or now - drone.target_stamp > 0.5:
            drone.target_vel = [0.0, 0.0, 0.0]
            if drone.base_target is not None:
                drone.target = drone.base_target
            return drone.target, (0.0, 0.0, 0.0)
        return drone.target, tuple(drone.target_vel)

    # ------------------------------------------------------------------
    def _on_timer(self):
        now = self.get_clock().now().nanoseconds * 1e-9

        if not self.targets_received:
            if now - self.last_wait_log > 5.0:
                self.last_wait_log = now
                self.get_logger().info("waiting for %s ..." % self.target_topic)
            return

        # 1. Advance phases and compute nominal velocities / feed-forward accel.
        nominal = {}
        feedforward = {}
        for i, drone in enumerate(self.drones):
            if drone.pos is None or drone.vel is None:
                continue
            command = self._step_phase(drone, now)
            if command is None:
                continue
            p_des, v_des, a_ff = command
            v_nom = [
                v_des[0] + self.kp_pos * (p_des[0] - drone.pos.x),
                v_des[1] + self.kp_pos * (p_des[1] - drone.pos.y),
                v_des[2] + self.kp_pos * (p_des[2] - drone.pos.z),
            ]
            speed = math.sqrt(sum(c * c for c in v_nom))
            if speed > self.v_max:
                scale = self.v_max / speed
                v_nom = [c * scale for c in v_nom]
            nominal[i] = v_nom
            feedforward[i] = a_ff

        if not nominal:
            return

        # 2. Apply the swarm safety filter to the nominal velocities.
        indices = [i for i, d in enumerate(self.drones) if d.pos is not None]
        positions = [
            [self.drones[i].pos.x, self.drones[i].pos.y, self.drones[i].pos.z]
            for i in indices
        ]
        velocities = [
            [self.drones[i].vel.x, self.drones[i].vel.y, self.drones[i].vel.z]
            for i in indices
        ]
        nominal_all = [nominal.get(i, [0.0, 0.0, 0.0]) for i in indices]

        if self.safety_enabled:
            safe_all = self.safety.filter(positions, velocities, nominal_all)
        else:
            safe_all = nominal_all
        safe = {indices[k]: safe_all[k] for k in range(len(indices))}
        current = {indices[k]: velocities[k] for k in range(len(indices))}

        # 3. Convert safe velocities + feed-forward acceleration to sticks.
        for i, v_nom_safe in safe.items():
            drone = self.drones[i]
            if i not in nominal:
                continue
            a_ff = feedforward[i]
            a_cmd = [
                a_ff[k] + self.kp_vel * (v_nom_safe[k] - current[i][k])
                for k in range(3)
            ]
            self._publish_command(drone, a_cmd, v_nom_safe[2])

        # 4. Safety diagnostics (1 Hz).
        if self.safety_enabled and now - self.last_safety_log > 1.0:
            self.last_safety_log = now
            min_dist = minimum_pair_distance(positions)
            if min_dist < self.safety.d_safe:
                self.get_logger().warn(
                    "minimum inter-drone distance %.2f m < d_safe %.2f m"
                    % (min_dist, self.safety.d_safe)
                )

        if not self.mission_complete and all(
            d.phase in (HOVER, LAND, DONE) for d in self.drones
        ):
            self.mission_complete = True
            self.get_logger().info("=== FORMATION COMPLETE: all drones at their slots ===")

        # Wave tracking diagnostics (every 2 s).
        if self.motion == "wave" and now - self.last_wave_log > 2.0:
            self.last_wave_log = now
            drone = self.drones[0]
            if drone.target is not None and drone.pos is not None:
                self.get_logger().info(
                    "wave track %s: target=(%+.2f, %+.2f, %.2f) "
                    "actual=(%+.2f, %+.2f, %.2f)"
                    % (drone.name, drone.target[0], drone.target[1], drone.target[2],
                       drone.pos.x, drone.pos.y, drone.pos.z)
                )

    # ------------------------------------------------------------------
    def _step_phase(self, drone, now):
        """Advance one drone's state; return (p_des, v_des, a_ff) or None."""
        if drone.phase == WAIT_TARGET:
            if drone.target is not None:
                drone.phase = TAKEOFF
                drone.takeoff_started = now
                self.get_logger().info("%s: taking off" % drone.name)
            return None

        if drone.phase == TAKEOFF:
            drone.publish_takeoff()
            if drone.pos.z >= self.takeoff_done_z:
                self._start_trajectory(drone, now)
            elif now - drone.takeoff_started > self.takeoff_timeout:
                self.get_logger().warn(
                    "%s: take-off timeout at z=%.2f m; planning anyway"
                    % (drone.name, drone.pos.z)
                )
                self._start_trajectory(drone, now)
            return None

        if drone.phase == EXECUTE:
            elapsed = now - drone.plan_started
            if elapsed >= drone.traj.T:
                p_des, v_des = self._desired_target(drone, now)
                a_ff = (0.0, 0.0, 0.0)
                err = math.sqrt(
                    (p_des[0] - drone.pos.x) ** 2
                    + (p_des[1] - drone.pos.y) ** 2
                    + (p_des[2] - drone.pos.z) ** 2
                )
                speed = math.sqrt(drone.vel.x ** 2 + drone.vel.y ** 2 + drone.vel.z ** 2)
                if err < self.hover_pos_tol and speed < self.hover_vel_tol:
                    drone.phase = HOVER
                    drone.hover_started = now
                    self.get_logger().info(
                        "%s: slot reached at (%+.2f, %+.2f, %.2f)"
                        % (drone.name, drone.pos.x, drone.pos.y, drone.pos.z)
                    )
            else:
                p_des, v_des, a_ff = drone.traj.sample(elapsed)
            return p_des, v_des, a_ff

        if drone.phase == HOVER:
            if self.land_at_end and now - drone.hover_started >= self.hover_time:
                drone.phase = LAND
                drone.land_started = now
                self.get_logger().info("%s: landing" % drone.name)
            p_des, v_des = self._desired_target(drone, now)
            return p_des, v_des, (0.0, 0.0, 0.0)

        if drone.phase == LAND:
            drone.publish_land()
            if drone.pos.z < 0.1 or now - drone.land_started > 20.0:
                drone.phase = DONE
            return None

        return None

    def _start_trajectory(self, drone, now):
        p0 = (drone.pos.x, drone.pos.y, drone.pos.z)
        drone.traj = MinJerkTrajectory(
            p0, drone.target, self.v_max, self.a_max,
            duration_safety=self.duration_safety,
            min_duration=self.min_duration,
        )
        drone.phase = EXECUTE
        drone.plan_started = now
        self.get_logger().info(
            "%s: minimum-jerk plan T=%.2f s, d=%.2f m, peak v=%.2f m/s, "
            "peak a=%.2f m/s^2 -> (%+.2f, %+.2f, %.2f)"
            % (drone.name, drone.traj.T, drone.traj.distance,
               drone.traj.peak_speed, drone.traj.peak_accel,
               drone.target[0], drone.target[1], drone.target[2])
        )

    def _publish_command(self, drone, a_cmd, climb_rate):
        a_xy = math.hypot(a_cmd[0], a_cmd[1])
        a_limit = min(self.a_max, G * math.tan(math.radians(self.max_tilt_deg)))
        if a_xy > a_limit:
            scale = a_limit / a_xy
            a_cmd[0] *= scale
            a_cmd[1] *= scale

        cos_psi = math.cos(drone.yaw)
        sin_psi = math.sin(drone.yaw)
        a_fwd = a_cmd[0] * cos_psi + a_cmd[1] * sin_psi
        a_left = -a_cmd[0] * sin_psi + a_cmd[1] * cos_psi

        pitch_deg = math.atan2(a_fwd, G) * (180.0 / math.pi)
        roll_deg = -math.atan2(a_left, G) * (180.0 / math.pi)
        pitch_deg = max(-self.max_tilt_deg, min(self.max_tilt_deg, pitch_deg))
        roll_deg = max(-self.max_tilt_deg, min(self.max_tilt_deg, roll_deg))

        climb = max(-self.max_climb_rate, min(self.max_climb_rate, climb_rate))
        drone.publish_sticks(roll_deg, pitch_deg, climb)


def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryNode(default_motion="formation")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
