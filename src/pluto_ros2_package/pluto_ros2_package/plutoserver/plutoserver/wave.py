#!/usr/bin/env python3
"""Wave node: stream a travelling-wave formation to the trajectory node.

The node waits until every drone has reached its formation slot, then publishes
a smooth sinusoidal offset for each drone on ``/formation/wave_targets``.  The
phase is shifted by ``phase_step`` per drone, so a crest travels along the
formation (a vertical "wave", plus optional lateral sway).

The trajectory node must run with ``motion:=wave`` to track this stream:

    ros2 run plutoserver trajectory_node --ros-args -p motion:=wave
    ros2 run plutoserver wave_node --ros-args -p wave_amplitude:=0.35 -p wave_frequency:=0.3

With the composed mission:

    ros2 launch plutoserver task1_mission.launch.py motion:=wave
    make task1 4 MOTION=wave
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, PoseArray
from std_srvs.srv import Trigger


TWO_PI = 2.0 * math.pi


def smoothstep(u):
    """C2 ramp from 0 to 1 on u in [0, 1]."""
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


def feasible_omega(amplitude, omega, v_max, a_max):
    """Reduce omega so |v| <= v_max and |a| <= a_max for a sinusoid."""
    if amplitude <= 1.0e-9:
        return max(0.0, omega)
    omega_v = max(0.0, v_max) / amplitude
    omega_a = math.sqrt(max(0.0, a_max) / amplitude)
    return min(omega, omega_v, omega_a)


def wave_offset(index, t, amplitude, omega, phase_step,
                ramp_time=3.0, lateral_amplitude=0.0):
    """Offset (dx, dy, dz) for one drone at wave time ``t``.

    ``dz = A * env(t) * sin(omega*t - index*phase_step)``
    ``dy = A_lat * env(t) * cos(omega*t - index*phase_step)``

    ``env`` starts at exactly 0 at t=0, so the wave leaves the formation
    without a position step.
    """
    env = 1.0 if ramp_time <= 0.0 else smoothstep(t / ramp_time)
    phase = omega * t - index * phase_step
    return (
        0.0,
        lateral_amplitude * env * math.cos(phase),
        amplitude * env * math.sin(phase),
    )


class WaveNode(Node):
    """Publish a travelling wave around the assigned formation slots."""

    def __init__(self, default_motion="wave"):
        super().__init__("wave_node")

        self.declare_parameter("motion", default_motion)
        self.declare_parameter("count", 4)
        self.declare_parameter("rate", 30.0)
        self.declare_parameter("target_topic", "/formation/targets")
        self.declare_parameter("wave_topic", "/formation/wave_targets")

        # Wave shape
        self.declare_parameter("wave_amplitude", 0.35)
        self.declare_parameter("wave_lateral_amplitude", 0.0)
        self.declare_parameter("wave_frequency", 0.30)
        self.declare_parameter("wave_phase_step", 0.0)  # 0 -> 2*pi/count
        self.declare_parameter("wave_ramp_time", 3.0)
        self.declare_parameter("wave_start_delay", 2.0)
        self.declare_parameter("wave_duration", 0.0)  # 0 -> run until stopped
        self.declare_parameter("wave_arrival_tolerance", 0.35)

        # Limits used to keep the wave inside the drone envelope
        self.declare_parameter("v_max", 2.5)
        self.declare_parameter("a_max", 2.0)

        self.motion = str(self.get_parameter("motion").value).lower()
        self.enabled = self.motion == "wave"
        self.count = int(self.get_parameter("count").value)
        self.rate = float(self.get_parameter("rate").value)
        self.target_topic = str(self.get_parameter("target_topic").value)
        self.wave_topic = str(self.get_parameter("wave_topic").value)

        self.amplitude = float(self.get_parameter("wave_amplitude").value)
        self.lateral_amplitude = float(self.get_parameter("wave_lateral_amplitude").value)
        self.frequency = float(self.get_parameter("wave_frequency").value)
        self.phase_step = float(self.get_parameter("wave_phase_step").value)
        self.ramp_time = float(self.get_parameter("wave_ramp_time").value)
        self.start_delay = float(self.get_parameter("wave_start_delay").value)
        self.duration = float(self.get_parameter("wave_duration").value)
        self.arrival_tolerance = float(self.get_parameter("wave_arrival_tolerance").value)
        self.v_max = float(self.get_parameter("v_max").value)
        self.a_max = float(self.get_parameter("a_max").value)

        if self.phase_step <= 0.0 and self.count > 1:
            self.phase_step = TWO_PI / float(self.count)

        requested_omega = TWO_PI * self.frequency
        total_amplitude = math.hypot(self.amplitude, self.lateral_amplitude)
        self.omega = feasible_omega(total_amplitude, requested_omega,
                                    self.v_max, self.a_max)
        self.frequency = self.omega / TWO_PI

        # Base formation slots from the formation node (one per drone).
        self.base = None
        self.odom = [None] * self.count

        # State machine
        self.arrived_since = None
        self.wave_t0 = None
        self.finished = False
        self.last_wait_log = 0.0

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.target_pub = self.create_publisher(PoseArray, self.wave_topic, qos)
        self.create_subscription(PoseArray, self.target_topic, self._on_targets, qos)
        self.stop_srv = self.create_service(Trigger, "/wave/stop", self._on_stop)
        for i in range(self.count):
            self.create_subscription(
                Odometry,
                "/drone%d/odom" % (i + 1),
                lambda msg, k=i: self._on_odom(msg, k),
                10,
            )

        if self.enabled:
            self.create_timer(1.0 / max(self.rate, 1.0), self._on_timer)
            if total_amplitude > 1.0e-9 and self.omega < requested_omega - 1.0e-9:
                self.get_logger().warn(
                    "wave frequency reduced from %.3f Hz to %.3f Hz to stay "
                    "within v_max=%.2f m/s and a_max=%.2f m/s^2"
                    % (self.get_parameter("wave_frequency").value, self.frequency,
                       self.v_max, self.a_max)
                )
            self.get_logger().info(
                "wave_node ready: A=%.2f m, f=%.2f Hz, phase_step=%.2f rad, "
                "ramp=%.1f s, start_delay=%.1f s; waiting for %s"
                % (self.amplitude, self.frequency, self.phase_step,
                   self.ramp_time, self.start_delay, self.target_topic)
            )
        else:
            self.get_logger().info(
                "wave_node idle (motion=%s; run with motion:=wave)" % self.motion
            )

    # ------------------------------------------------------------------
    def _on_targets(self, msg):
        if not self.enabled or self.base is not None:
            return
        if len(msg.poses) < self.count:
            self.get_logger().warn(
                "formation target message has %d poses for %d drones"
                % (len(msg.poses), self.count)
            )
            return
        self.base = [
            (float(pose.position.x), float(pose.position.y), float(pose.position.z))
            for pose in msg.poses[:self.count]
        ]
        self.get_logger().info(
            "wave_node: received %d formation slots; waiting for all drones to arrive"
            % self.count
        )

    def _on_stop(self, request, response):
        """Clean stop: return to the assigned formation and stop the wave."""
        if not self.enabled:
            response.success = False
            response.message = "wave disabled (run with motion:=wave)"
            return response
        if self.base is None:
            response.success = False
            response.message = "no formation slots received yet"
            return response
        if self.finished:
            response.success = True
            response.message = "wave already stopped"
            return response
        self.finished = True
        self._publish_base()
        self.get_logger().info("wave_node: stop requested; returning to formation")
        response.success = True
        response.message = "wave stopped; base formation republished"
        return response

    def _on_odom(self, msg, idx):
        self.odom[idx] = msg

    def _all_arrived(self):
        for i, slot in enumerate(self.base):
            msg = self.odom[i]
            if msg is None:
                return False
            p = msg.pose.pose.position
            distance = math.sqrt(
                (p.x - slot[0]) ** 2 + (p.y - slot[1]) ** 2 + (p.z - slot[2]) ** 2
            )
            if distance > self.arrival_tolerance:
                return False
        return True

    # ------------------------------------------------------------------
    def _on_timer(self):
        if not self.enabled or self.base is None or self.finished:
            return

        now = self.get_clock().now().nanoseconds * 1e-9

        if self.wave_t0 is None:
            if not self._all_arrived():
                self.arrived_since = None
                if now - self.last_wait_log > 5.0:
                    self.last_wait_log = now
                    self.get_logger().info("wave_node: waiting for drones to reach slots")
                return
            if self.arrived_since is None:
                self.arrived_since = now
                self.get_logger().info(
                    "wave_node: all drones at slots; wave starts in %.1f s"
                    % self.start_delay
                )
                return
            if now - self.arrived_since < self.start_delay:
                return
            self.wave_t0 = now
            self.get_logger().info(
                "wave_node: started (A=%.2f m, f=%.2f Hz)" % (self.amplitude, self.frequency)
            )

        t = now - self.wave_t0
        if self.duration > 0.0 and t >= self.duration:
            self.finished = True
            self._publish_base()
            self.get_logger().info("wave_node: finished after %.1f s" % self.duration)
            return

        msg = PoseArray()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        for i, slot in enumerate(self.base):
            dx, dy, dz = wave_offset(
                i, t, self.amplitude, self.omega, self.phase_step,
                self.ramp_time, self.lateral_amplitude,
            )
            pose = Pose()
            pose.position.x = slot[0] + dx
            pose.position.y = slot[1] + dy
            pose.position.z = slot[2] + dz
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.target_pub.publish(msg)

    def _publish_base(self):
        msg = PoseArray()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        for slot in self.base:
            pose = Pose()
            pose.position.x = slot[0]
            pose.position.y = slot[1]
            pose.position.z = slot[2]
            pose.orientation.w = 1.0
            msg.poses.append(pose)
        self.target_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = WaveNode(default_motion="wave")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
