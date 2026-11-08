#!/usr/bin/env python3
"""Formation node: shapes, global assignment, and target publication.

This node is the "where should every drone go?" half of Task 1.  It:

1. places the drones at random positions inside the arena (Gazebo only),
2. reads their odometry,
3. generates the requested shape (line, circle, square, grid),
4. globally assigns drones to shape slots with the Hungarian algorithm
   (minimum sum of squared Euclidean distances),
5. publishes ``geometry_msgs/PoseArray`` on ``/formation/targets``.

The trajectory node consumes that topic and flies the drones.  This node can
also be run on its own to inspect the generated formation:

    ros2 run plutoserver formation_node --ros-args -p shape:=circle
"""

import math
import random
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import String

try:
    from gazebo_msgs.srv import SetEntityState
except ImportError:  # optional: only needed for Gazebo random starts
    SetEntityState = None


# ---------------------------------------------------------------------------
# Shape generation
# ---------------------------------------------------------------------------
def make_line(n, spacing, axis, cx, cy, z, z_spacing, half):
    """Evenly spaced points on a straight line."""
    warnings = []
    if n > 1:
        center_along = cx if axis == "x" else cy
        max_extent = max(0.0, half - abs(center_along))
        wanted_extent = 0.5 * (n - 1) * spacing
        if wanted_extent > max_extent:
            spacing = 2.0 * max_extent / (n - 1)
            warnings.append(
                "line does not fit in the arena; spacing reduced to %.2f m" % spacing
            )
    slots = []
    for i in range(n):
        offset = (i - (n - 1) / 2.0) * spacing
        z_i = z + (i - (n - 1) / 2.0) * z_spacing
        if axis == "x":
            slots.append((cx + offset, cy, z_i))
        else:
            slots.append((cx, cy + offset, z_i))
    return slots, warnings


def make_circle(n, radius, cx, cy, z, start_angle, min_spacing, half):
    """Evenly spaced points on a circle."""
    warnings = []
    if n == 1:
        return [(cx, cy, z)], warnings
    if radius <= 0.05:
        radius = 0.5
        warnings.append("circle_radius too small; using 0.5 m")
    # Keep at least min_spacing between neighbours around the circumference.
    min_radius = n * min_spacing / (2.0 * math.pi)
    if radius < min_radius:
        warnings.append(
            "circle radius increased from %.2f m to %.2f m to keep %.2f m spacing"
            % (radius, min_radius, min_spacing)
        )
        radius = min_radius
    # Keep the circle inside the arena.
    max_radius = min(half - abs(cx), half - abs(cy))
    if radius > max_radius:
        warnings.append(
            "circle does not fit in the arena; radius reduced from %.2f m to %.2f m"
            % (radius, max(0.05, max_radius))
        )
        radius = max(0.05, max_radius)
    slots = []
    for i in range(n):
        angle = start_angle + 2.0 * math.pi * i / n
        slots.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle), z))
    return slots, warnings


def make_square(n, spacing, cx, cy, z, half):
    """Square formation (four corners); falls back to a grid for n != 4."""
    if n != 4:
        slots, warnings = make_grid(n, spacing, cx, cy, z, half)
        warnings.insert(0, "square shape is defined for 4 drones; using a grid")
        return slots, warnings
    warnings = []
    half_side = 0.5 * spacing
    max_half = min(half - abs(cx), half - abs(cy))
    if half_side > max_half:
        half_side = max_half
        warnings.append(
            "square does not fit in the arena; spacing reduced to %.2f m" % (2.0 * half_side)
        )
    return [
        (cx - half_side, cy - half_side, z),
        (cx + half_side, cy - half_side, z),
        (cx + half_side, cy + half_side, z),
        (cx - half_side, cy + half_side, z),
    ], warnings


def make_grid(n, spacing, cx, cy, z, half):
    """Rectangular grid, filled row by row."""
    warnings = []
    cols = int(math.ceil(math.sqrt(n)))
    rows = int(math.ceil(n / float(cols)))
    if cols > 1:
        max_extent = max(0.0, half - abs(cx))
        wanted = 0.5 * (cols - 1) * spacing
        if wanted > max_extent:
            spacing = 2.0 * max_extent / (cols - 1)
            warnings.append("grid does not fit in the arena; spacing reduced to %.2f m" % spacing)
    slots = []
    for i in range(n):
        row = i // cols
        col = i % cols
        x = cx + (col - (cols - 1) / 2.0) * spacing
        y = cy + (row - (rows - 1) / 2.0) * spacing
        slots.append((x, y, z))
    return slots, warnings


SHAPES = ("line", "circle", "square", "grid")


def make_formation(shape, n, p, half):
    """Dispatch to a shape generator. ``p`` is a dict of shape parameters."""
    shape = shape.lower()
    if shape == "line":
        return make_line(
            n, p["line_spacing"], p["line_axis"], p["line_center_x"],
            p["line_center_y"], p["formation_z"], p["line_z_spacing"], half,
        )
    if shape == "circle":
        return make_circle(
            n, p["circle_radius"], p["circle_center_x"], p["circle_center_y"],
            p["formation_z"], p["circle_start_angle"], p["formation_min_spacing"], half,
        )
    if shape == "square":
        return make_square(
            n, p["square_spacing"], p["square_center_x"], p["square_center_y"],
            p["formation_z"], half,
        )
    if shape == "grid":
        return make_grid(
            n, p["grid_spacing"], p["grid_center_x"], p["grid_center_y"],
            p["formation_z"], half,
        )
    return make_line(
        n, p["line_spacing"], p["line_axis"], p["line_center_x"],
        p["line_center_y"], p["formation_z"], p["line_z_spacing"], half,
    )


# ---------------------------------------------------------------------------
# Hungarian algorithm (O(n^3), pure Python, no SciPy dependency)
# ---------------------------------------------------------------------------
def hungarian(cost):
    """Minimum-cost assignment for a square cost matrix.

    Returns ``assignment`` where ``assignment[row] = column``.
    """
    n = len(cost)
    if n == 0:
        return []
    if n == 1:
        return [0]
    u = [0.0] * (n + 1)
    v = [0.0] * (n + 1)
    p = [0] * (n + 1)
    way = [0] * (n + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [float("inf")] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float("inf")
            j1 = 0
            for j in range(1, n + 1):
                if not used[j]:
                    cur = cost[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    assignment = [0] * n
    for j in range(1, n + 1):
        if p[j] != 0:
            assignment[p[j] - 1] = j - 1
    return assignment


def squared_distance_cost(starts, targets):
    """||p_i - p_j||^2 for every start/target pair."""
    return [
        [
            (s[0] - t[0]) ** 2 + (s[1] - t[1]) ** 2 + (s[2] - t[2]) ** 2
            for t in targets
        ]
        for s in starts
    ]


class FormationNode(Node):
    """Generate the formation and publish one target per drone."""

    def __init__(self):
        super().__init__("formation_node")

        # ---- common parameters -----------------------------------------
        self.declare_parameter("count", 4)
        self.declare_parameter("seed", -1)
        self.declare_parameter("arena_size", 8.0)
        self.declare_parameter("arena_margin", 0.6)
        self.declare_parameter("min_start_separation", 0.8)
        self.declare_parameter("random_starts", True)
        self.declare_parameter("teleport", True)
        self.declare_parameter("settle_timeout", 6.0)
        self.declare_parameter("settle_tolerance", 0.4)

        # ---- shape parameters ------------------------------------------
        self.declare_parameter("shape", "line")
        self.declare_parameter("formation_z", 1.5)
        self.declare_parameter("formation_min_spacing", 1.0)

        self.declare_parameter("line_axis", "x")
        self.declare_parameter("line_spacing", 1.2)
        self.declare_parameter("line_center_x", 0.0)
        self.declare_parameter("line_center_y", 0.0)
        self.declare_parameter("line_z_spacing", 0.0)

        self.declare_parameter("circle_radius", 1.5)
        self.declare_parameter("circle_center_x", 0.0)
        self.declare_parameter("circle_center_y", 0.0)
        self.declare_parameter("circle_start_angle", 0.0)

        self.declare_parameter("square_spacing", 2.0)
        self.declare_parameter("square_center_x", 0.0)
        self.declare_parameter("square_center_y", 0.0)

        self.declare_parameter("grid_spacing", 1.2)
        self.declare_parameter("grid_center_x", 0.0)
        self.declare_parameter("grid_center_y", 0.0)

        self.count = int(self.get_parameter("count").value)
        self.seed = int(self.get_parameter("seed").value)
        self.arena_size = float(self.get_parameter("arena_size").value)
        self.arena_margin = float(self.get_parameter("arena_margin").value)
        self.min_start_separation = float(self.get_parameter("min_start_separation").value)
        self.random_starts = bool(self.get_parameter("random_starts").value)
        self.teleport = bool(self.get_parameter("teleport").value)
        self.settle_timeout = float(self.get_parameter("settle_timeout").value)
        self.settle_tolerance = float(self.get_parameter("settle_tolerance").value)
        self.shape = str(self.get_parameter("shape").value).lower()
        self.formation_z = float(self.get_parameter("formation_z").value)

        if self.shape not in SHAPES:
            self.get_logger().warn(
                "unknown shape '%s'; using 'line' (valid: %s)"
                % (self.shape, ", ".join(SHAPES))
            )
            self.shape = "line"

        self.shape_params = {
            "formation_z": self.formation_z,
            "formation_min_spacing": float(self.get_parameter("formation_min_spacing").value),
            "line_axis": str(self.get_parameter("line_axis").value).lower(),
            "line_spacing": float(self.get_parameter("line_spacing").value),
            "line_center_x": float(self.get_parameter("line_center_x").value),
            "line_center_y": float(self.get_parameter("line_center_y").value),
            "line_z_spacing": float(self.get_parameter("line_z_spacing").value),
            "circle_radius": float(self.get_parameter("circle_radius").value),
            "circle_center_x": float(self.get_parameter("circle_center_x").value),
            "circle_center_y": float(self.get_parameter("circle_center_y").value),
            "circle_start_angle": float(self.get_parameter("circle_start_angle").value),
            "square_spacing": float(self.get_parameter("square_spacing").value),
            "square_center_x": float(self.get_parameter("square_center_x").value),
            "square_center_y": float(self.get_parameter("square_center_y").value),
            "grid_spacing": float(self.get_parameter("grid_spacing").value),
            "grid_center_x": float(self.get_parameter("grid_center_x").value),
            "grid_center_y": float(self.get_parameter("grid_center_y").value),
        }
        if self.shape_params["line_axis"] not in ("x", "y"):
            self.get_logger().warn("line_axis must be 'x' or 'y'; using 'x'")
            self.shape_params["line_axis"] = "x"

        # ---- random starts ---------------------------------------------
        self.rng = random.Random(None if self.seed < 0 else self.seed)
        half = self.arena_size / 2.0 - self.arena_margin
        self.start_xy = []
        if self.random_starts:
            self.start_xy = self._sample_xy(self.count, half, self.min_start_separation)

        self.teleport_ok = False
        if self.random_starts and self.teleport:
            self.teleport_ok = self._teleport_to_start()

        # ---- ROS interfaces --------------------------------------------
        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.target_pub = self.create_publisher(PoseArray, "/formation/targets", qos)
        self.status_pub = self.create_publisher(String, "/formation/status", 10)

        self.odom = [None] * self.count
        for i in range(self.count):
            self.create_subscription(
                Odometry,
                "/drone%d/odom" % (i + 1),
                lambda msg, k=i: self._on_odom(msg, k),
                10,
            )

        self.first_odom_time = None
        self.plan_published = False
        self.create_timer(0.2, self._on_timer)

        self.get_logger().info(
            "formation_node ready: shape=%s, %d drones, arena %.1f x %.1f m"
            % (self.shape, self.count, self.arena_size, self.arena_size)
        )

    # ------------------------------------------------------------------
    def _on_odom(self, msg, idx):
        self.odom[idx] = msg
        if self.first_odom_time is None and all(m is not None for m in self.odom):
            self.first_odom_time = time.monotonic()

    def _sample_xy(self, n, half, min_sep):
        points = []
        attempts = 0
        while len(points) < n:
            attempts += 1
            if attempts > 5000:
                min_sep *= 0.9
                attempts = 0
            p = (self.rng.uniform(-half, half), self.rng.uniform(-half, half))
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) >= min_sep for q in points):
                points.append(p)
        return points

    # ------------------------------------------------------------------
    def _teleport_to_start(self):
        """Move the Gazebo models to the random start positions."""
        if SetEntityState is None:
            self.get_logger().warn("gazebo_msgs missing; skipping random start teleport")
            return False

        client = None
        service_name = None
        deadline = time.monotonic() + 5.0
        while client is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            for name, types in self.get_service_names_and_types():
                if (name.rstrip("/").endswith("set_entity_state")
                        and "gazebo_msgs/srv/SetEntityState" in types):
                    service_name = name
                    client = self.create_client(SetEntityState, name)
                    break
        if client is None:
            self.get_logger().warn("no set_entity_state service; using spawn positions")
            return False
        deadline = time.monotonic() + 2.0
        while not client.service_is_ready() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not client.service_is_ready():
            self.get_logger().warn("%s not ready; using spawn positions" % service_name)
            return False

        from geometry_msgs.msg import Pose, Twist

        for i, (x, y) in enumerate(self.start_xy):
            req = SetEntityState.Request()
            req.state.name = "drone%d" % (i + 1)
            req.state.pose = Pose()
            req.state.pose.position.x = x
            req.state.pose.position.y = y
            req.state.pose.position.z = 0.05
            req.state.pose.orientation.w = 1.0
            req.state.twist = Twist()
            req.state.reference_frame = "world"
            future = client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            ok = future.done() and future.result() is not None and future.result().success
            if ok:
                self.get_logger().info(
                    "drone%d: placed at (%+.2f, %+.2f, 0.05)" % (i + 1, x, y)
                )
            else:
                self.get_logger().warn("drone%d: set_entity_state failed" % (i + 1))
        return True

    # ------------------------------------------------------------------
    def _settled(self):
        if self.first_odom_time is None:
            return False
        elapsed = time.monotonic() - self.first_odom_time
        if not (self.random_starts and self.teleport_ok):
            return elapsed >= 1.0
        if elapsed >= self.settle_timeout:
            return True
        for i, (x, y) in enumerate(self.start_xy):
            msg = self.odom[i]
            if msg is None:
                return False
            p = msg.pose.pose.position
            if math.hypot(p.x - x, p.y - y) > self.settle_tolerance:
                return False
        return True

    def _on_timer(self):
        if self.plan_published or not self._settled():
            return

        half = self.arena_size / 2.0 - self.arena_margin
        slots, warnings = make_formation(self.shape, self.count, self.shape_params, half)
        for warning in warnings:
            self.get_logger().warn(warning)

        starts = []
        for i in range(self.count):
            p = self.odom[i].pose.pose.position
            starts.append((p.x, p.y, p.z))

        cost = squared_distance_cost(starts, slots)
        assignment = hungarian(cost)

        msg = PoseArray()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        total_cost = 0.0
        for i, slot_idx in enumerate(assignment):
            x, y, z = slots[slot_idx]
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            pose.orientation.w = 1.0
            msg.poses.append(pose)
            total_cost += cost[i][slot_idx]
            self.get_logger().info(
                "drone%d: (%+.2f, %+.2f) -> slot %d (%+.2f, %+.2f, %.2f)"
                % (i + 1, starts[i][0], starts[i][1], slot_idx, x, y, z)
            )

        self.target_pub.publish(msg)
        status = String()
        status.data = "%s assigned, cost=%.3f" % (self.shape, total_cost)
        self.status_pub.publish(status)
        self.plan_published = True
        self.get_logger().info(
            "published %d %s targets on /formation/targets (sum sq cost %.3f)"
            % (self.count, self.shape, total_cost)
        )


def main(args=None):
    rclpy.init(args=args)
    node = FormationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
