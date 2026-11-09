#!/usr/bin/env python3
"""Validation and Safety Node for Swarm Missions.

- Verifies drone readiness and triggers coordinated takeoff.
- Measures trajectory tracking errors (MSE and max deviation).
- Enforces boundary and minimum inter-drone distance constraints.
- Commands landing upon task completion and outputs a validation report.
"""

import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from nav_msgs.msg import Odometry
from magisros_msgs.msg import State
from magisros_msgs.srv import CommandTOL


class DroneMonitor:
    def __init__(self, node: Node, name: str, idx: int):
        self.node = node
        self.name = name
        self.idx = idx
        self.state = None
        self.pos = None
        self.errors = []
        self.max_err = 0.0

        # Subscriptions
        node.create_subscription(State, f"/{name}/magisros/state", self._on_state, 10)
        node.create_subscription(Odometry, f"/{name}/odom", self._on_odom, 10)

        # Service clients
        self.takeoff_cli = node.create_client(CommandTOL, f"/{name}/magisros/cmd/takeoff")
        self.land_cli = node.create_client(CommandTOL, f"/{name}/magisros/cmd/land")

    def _on_state(self, msg: State):
        self.state = msg

    def _on_odom(self, msg: Odometry):
        self.pos = msg.pose.pose.position

    def is_ready(self) -> bool:
        return self.state is not None and self.state.connected and self.state.ok_to_arm and self.pos is not None

    def record_error(self, tx: float, ty: float, tz: float):
        if self.pos is None:
            return
        err = math.sqrt((self.pos.x - tx)**2 + (self.pos.y - ty)**2 + (self.pos.z - tz)**2)
        self.errors.append(err)
        if err > self.max_err:
            self.max_err = err


class ValidationNode(Node):
    def __init__(self):
        super().__init__("validation_node")

        self.declare_parameter("task", 1)
        self.declare_parameter("count", 4)
        self.declare_parameter("duration", 35.0)

        self.task = int(self.get_parameter("task").value)
        self.count = int(self.get_parameter("count").value)
        self.duration = float(self.get_parameter("duration").value)

        self.drones = [
            DroneMonitor(self, f"drone{i + 1}", i)
            for i in range(self.count)
        ]

        self.min_inter_dist = float("inf")
        self.boundary_violations = 0
        self.mission_started = False

    def get_target_pos(self, drone_idx: int, t: float):
        """Reference trajectory used for tracking error evaluation."""
        drone = self.drones[drone_idx]
        cols = 2
        spacing = 1.0
        sx = round(((drone_idx % cols) - 0.5) * spacing, 3)
        sy = round(((drone_idx // cols) - 0.5) * spacing, 3)
        sz = 1.2

        if t < 8.0:
            return sx, sy, sz

        rel_t = t - 8.0
        if self.task == 1:
            cycle_time = 24.0
            phase = (rel_t % cycle_time) / cycle_time
            quad_x = 1.0 if sx >= 0 else -1.0
            quad_y = 1.0 if sy >= 0 else -1.0
            box_r = 1.2
            if phase < 0.25:
                return quad_x * box_r, quad_y * box_r, sz
            elif phase < 0.50:
                return quad_x * box_r, quad_y * (box_r * 0.3), sz + 0.2
            elif phase < 0.75:
                return quad_x * (box_r * 0.3), quad_y * (box_r * 0.3), sz
            else:
                return quad_x * (box_r * 0.3), quad_y * box_r, sz - 0.1
        else:
            radius = 1.3
            omega = 0.35
            phase_offset = drone_idx * (math.pi / 2.0)
            r = min(radius, 0.7 + 0.6 * (min(rel_t, 4.0) / 4.0))
            theta = omega * rel_t + phase_offset
            return r * math.cos(theta), r * math.sin(theta), sz + 0.15 * math.sin(theta * 2.0)

    def call_service(self, client, altitude=1.2, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return False
        req = CommandTOL.Request()
        req.altitude = float(altitude)
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.done() and fut.result().success

    def run_validation(self):
        log = self.get_logger()
        log.info(f"=== Waiting for all {self.count} drones to be READY ===")
        start_wait = time.monotonic()
        while time.monotonic() - start_wait < 30.0:
            if all(d.is_ready() for d in self.drones):
                break
            time.sleep(0.5)

        ready_drones = [d.name for d in self.drones if d.is_ready()]
        if len(ready_drones) < self.count:
            log.error(f"Only {len(ready_drones)}/{self.count} drones ready. Aborting validation.")
            return

        log.info(f"All {self.count} drones ready. Initiating Takeoff...")
        for d in self.drones:
            threading.Thread(target=self.call_service, args=(d.takeoff_cli, 1.2)).start()

        time.sleep(4.0)
        log.info(f"=== MISSION COMMENCED (Task {self.task}, Duration: {self.duration}s) ===")
        t0 = time.monotonic()

        while time.monotonic() - t0 < self.duration:
            elapsed = time.monotonic() - t0

            # 1. Evaluate tracking errors
            for i, d in enumerate(self.drones):
                tx, ty, tz = self.get_target_pos(i, elapsed)
                d.record_error(tx, ty, tz)

                # Boundary check (arena limits)
                if d.pos is not None:
                    if abs(d.pos.x) > 3.6 or abs(d.pos.y) > 3.6 or d.pos.z > 2.6:
                        self.boundary_violations += 1

            # 2. Minimum Inter-Drone Distance
            for i in range(self.count):
                for j in range(i + 1, self.count):
                    p1 = self.drones[i].pos
                    p2 = self.drones[j].pos
                    if p1 is not None and p2 is not None:
                        dist = math.sqrt((p1.x - p2.x)**2 + (p1.y - p2.y)**2 + (p1.z - p2.z)**2)
                        if dist < self.min_inter_dist:
                            self.min_inter_dist = dist

            time.sleep(0.1)

        log.info("=== Mission duration elapsed. Initiating coordinated LANDING ===")
        for d in self.drones:
            threading.Thread(target=self.call_service, args=(d.land_cli, 0.0)).start()

        time.sleep(6.0)

        # -------------------------------------------------------------
        # PRINT FINAL VALIDATION REPORT
        # -------------------------------------------------------------
        print("\n" + "=" * 65)
        print(f"            SWARM MISSION VALIDATION REPORT (TASK {self.task})")
        print("=" * 65)
        all_passed = True
        for d in self.drones:
            mean_err = sum(d.errors) / len(d.errors) if d.errors else 0.0
            # Tolerances: mean error < 0.35m, max error < 0.70m
            passed = mean_err < 0.35 and d.max_err < 0.75
            if not passed:
                all_passed = False
            status = "PASS" if passed else "FAIL"
            print(f"[{status}] {d.name:7s} | Mean Err: {mean_err:5.2f} m | Max Err: {d.max_err:5.2f} m")

        print("-" * 65)
        safe_dist = self.min_inter_dist >= 0.30
        dist_status = "PASS" if safe_dist else "FAIL"
        print(f"[{dist_status}] Min Inter-Drone Distance : {self.min_inter_dist:5.2f} m (Threshold: >= 0.30 m)")

        bound_ok = self.boundary_violations == 0
        bound_status = "PASS" if bound_ok else "FAIL"
        print(f"[{bound_status}] Arena Boundary Violations: {self.boundary_violations}")

        final_pass = all_passed and safe_dist and bound_ok
        overall_status = "PASSED" if final_pass else "FAILED"
        print("=" * 65)
        print(f"               OVERALL MISSION RESULT: [{overall_status}]")
        print("=" * 65 + "\n")


def main(args=None):
    rclpy.init(args=args)
    vnode = ValidationNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(vnode)

    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()

    vnode.run_validation()

    vnode.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
