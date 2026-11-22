"""Headless formation flight: arm, take off, then LINE (along x) -> CIRCLE -> CIRCLE rotated 45 deg -> LINE (along y) -> LINE (along x), land.

Each drone keeps its own altitude layer (z0 + k * dz) so that transitions between shapes cannot collide. Measured against Gazebo truth
(/droneK/gz/odom) during the last 3 s of every hold, and over the whole flight:
  * formation error: distance between where a drone is and where its slot is (RMS over drones)
  * shape error: the shape's own geometry (circle: spread of the radii; line: spread across the line) independent of where the formation sits
  * camera odometry error: /droneK/odom (what the controllers flew on) against truth
  * minimum separation of any two drones (3D and horizontal)
Prints a table and exits 0 (PASS) / 2 (FAIL). Limits are parameters. Pattern centre = what the roof camera sees (center_x, center_y).

  ros2 run magis_aruco aruco_formation_check --ros-args -p use_sim_time:=true -p drones:="[1,2,3,4]" -p center_x:=-0.08 -p center_y:=0.23
"""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.srv import TakeOff
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger


class FormationCheck(Node):
    def __init__(self):
        super().__init__("aruco_formation_check")
        decl = self.declare_parameter
        decl("drones", [1, 2, 3, 4])
        decl("center_x", 0.0)
        decl("center_y", 0.0)
        decl("line_dx", 0.5)             # spacing along the x line [m]
        decl("line_dy", 0.3)             # spacing along the y line [m]
        decl("circle_r", 0.45)
        decl("z0", 0.8)
        decl("dz", 0.15)                 # altitude layer step
        decl("hold_s", 9.0)
        decl("settle_s", 6.0)            # the last (hold_s - settle_s) seconds of a hold are measured
        decl("ground_s", 8.0)
        decl("max_formation_rms", 0.12)
        decl("max_shape_error", 0.10)
        decl("max_odom_rms", 0.08)
        decl("min_separation", 0.12)
        decl("plan_speed", 0.2)          # speed assumed for the transition planning [m/s] (the controller limit)
        decl("clearance", 0.18)          # horizontal distance two drones must keep during a transition: the roof camera cannot see through a drone
        g = lambda n: self.get_parameter(n).value
        self.drones = [int(d) for d in g("drones")]
        self.n = len(self.drones)
        self.cx, self.cy = float(g("center_x")), float(g("center_y"))
        self.p = {k: float(g(k)) for k in ("line_dx", "line_dy", "circle_r", "z0", "dz", "hold_s", "settle_s", "ground_s", "max_formation_rms",
                                          "max_shape_error", "max_odom_rms", "min_separation", "plan_speed", "clearance")}
        self.truth, self.odom = {}, {}
        self.cmd = {d: self.create_publisher(Twist, "/drone%d/cmd_pos" % d, 1) for d in self.drones}
        for d in self.drones:
            self.create_subscription(Odometry, "/drone%d/gz/odom" % d, lambda m, d=d: self.truth.__setitem__(d, self._xyz(m)), 5)
            self.create_subscription(Odometry, "/drone%d/odom" % d, lambda m, d=d: self.odom.__setitem__(d, self._xyz(m)), 5)
        self.samples = []                # (phase, {d: truth}, {d: odom}, {d: target}) while measuring
        self.min_sep3 = self.min_sep2 = 9.0
        self.phase = None
        self.targets = {}
        self.measuring = False
        self.lost = 0
        self.clear_planned = {}

    @staticmethod
    def _xyz(m):
        q = m.pose.pose.position
        return np.array([q.x, q.y, q.z])

    # ---- shapes -------------------------------------------------------------------
    def z(self, k):
        return self.p["z0"] + k * self.p["dz"]

    def slots(self, name):
        """The n horizontal slots (x, y) of a shape."""
        n, cx, cy, out = self.n, self.cx, self.cy, []
        for k in range(n):
            if name == "line_x":
                out.append(np.array([cx + (k - (n - 1) / 2.0) * self.p["line_dx"], cy]))
            elif name == "line_y":
                out.append(np.array([cx, cy + (k - (n - 1) / 2.0) * self.p["line_dy"]]))
            else:
                a = math.radians(90.0 + (45.0 if name == "circle_45" else 0.0)) + 2 * math.pi * k / n
                out.append(np.array([cx + self.p["circle_r"] * math.cos(a), cy + self.p["circle_r"] * math.sin(a)]))
        return out

    def min_clearance(self, starts, ends):
        """Smallest horizontal distance between any two drones while each flies straight to its end at plan_speed."""
        v, n = self.p["plan_speed"], len(starts)
        L = [float(np.linalg.norm(e - s)) for s, e in zip(starts, ends)]
        T = max(max(L) / v, 1e-6)
        best = 9.0
        for t in np.linspace(0.0, T, 60):
            pos = [s + (e - s) * (min(v * t, l) / l if l > 1e-9 else 0.0) for s, e, l in zip(starts, ends, L)]
            for i in range(n):
                for j in range(i + 1, n):
                    best = min(best, float(np.linalg.norm(pos[i] - pos[j])))
        return best

    def assign(self, name):
        """{drone: target xyz}: the assignment of drones to slots whose straight-line transition keeps the drones furthest apart (each keeps its altitude layer)."""
        import itertools
        starts = [self.truth[d][:2] for d in self.drones]
        sl = self.slots(name)
        best, best_c = None, -1.0
        for perm in itertools.permutations(range(self.n)):
            c = self.min_clearance(starts, [sl[i] for i in perm])
            if c > best_c + 1e-9:
                best, best_c = perm, c
        self.clear_planned[name] = best_c
        if best_c < self.p["clearance"]:
            self.get_logger().warn("%s: no assignment keeps %.2f m of clearance (best %.2f m)" % (name, self.p["clearance"], best_c))
        return {d: np.array([sl[best[k]][0], sl[best[k]][1], self.z(k)]) for k, d in enumerate(self.drones)}

    # ---- helpers ------------------------------------------------------------------
    def spin_for(self, s):
        end = self.get_clock().now().nanoseconds + int(s * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            self._watch()

    def _watch(self):
        if len(self.truth) == self.n:
            P = np.array([self.truth[d] for d in self.drones])
            for i in range(self.n):
                for j in range(i + 1, self.n):
                    if P[i, 2] > 0.3 and P[j, 2] > 0.3:
                        self.min_sep3 = min(self.min_sep3, float(np.linalg.norm(P[i] - P[j])))
                        self.min_sep2 = min(self.min_sep2, float(np.linalg.norm(P[i, :2] - P[j, :2])))
        if self.measuring and len(self.truth) == self.n and len(self.odom) == self.n:
            self.samples.append((self.phase, dict(self.truth), dict(self.odom), dict(self.targets)))

    def call(self, srv_type, name, req, timeout=15.0):
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("service %s not available" % name)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if fut.result() is None:
            raise RuntimeError("service %s timed out" % name)
        return fut.result()

    def goto(self, targets):
        self.targets = targets
        for d, p in targets.items():
            m = Twist()
            m.linear.x, m.linear.y, m.linear.z = [float(v) for v in p]
            self.cmd[d].publish(m)

    def hold(self, name):
        self.phase = name
        self.goto(self.assign(name))
        self.get_logger().info("formation %s" % name)
        t, step = 0.0, 2.0
        while t < self.p["hold_s"] - 1e-6:
            self.measuring = t >= self.p["settle_s"] - 1e-6
            self.spin_for(step)
            t += step
            if len(self.truth) == self.n:                              # how far is every drone from its slot (settling, blocked drones show here)
                err = ["d%d %.2f" % (d, float(np.linalg.norm(self.truth[d] - self.targets[d]))) for d in self.drones]
                self.get_logger().info("  %s +%2.0f s distance to slot: %s" % (name, t, "  ".join(err)))
        self.measuring = False

    # ---- flight ---------------------------------------------------------------------
    def run(self):
        t0 = time.monotonic()
        while len(self.odom) < self.n and time.monotonic() - t0 < 90:
            self.spin_for(0.5)
        if len(self.odom) < self.n:
            raise RuntimeError("no /droneK/odom for %s" % [d for d in self.drones if d not in self.odom])
        self.spin_for(self.p["ground_s"])
        for d in self.drones:
            r = self.call(SetBool, "/drone%d/arm" % d, SetBool.Request(data=True))
            if not r.success:
                raise RuntimeError("drone%d arm: %s" % (d, r.message))
        for k, d in enumerate(self.drones):
            req = TakeOff.Request()
            req.altitude = self.z(k)
            r = self.call(TakeOff, "/drone%d/take_off" % d, req)
            self.get_logger().info("drone%d take_off to %.2f m: %s %s" % (d, self.z(k), r.success, r.message))
            if not r.success:
                raise RuntimeError("take_off failed")
        self.spin_for(9.0)
        for name in ("line_x", "circle", "circle_45", "line_y", "line_x"):
            self.hold(name)
        for d in self.drones:
            self.call(Trigger, "/drone%d/controller/release" % d, Trigger.Request())
            self.call(SetBool, "/drone%d/land" % d, SetBool.Request(data=True))
        self.spin_for(6.0)
        return self.report()

    # ---- verdict --------------------------------------------------------------------
    def report(self):
        ok = True
        blocks, cur = [], []                         # consecutive samples of one phase form a block (line_x appears twice, separated by others)
        for s in self.samples:
            if cur and s[0] != cur[-1][0]:
                blocks.append(cur)
                cur = []
            cur.append(s)
        if cur:
            blocks.append(cur)
        print("\n=== formation flight: %d drones, centre (%.2f, %.2f), layers z %.2f..%.2f ===" % (self.n, self.cx, self.cy, self.z(0), self.z(self.n - 1)))
        print("%-10s %8s %14s %14s %12s" % ("shape", "samples", "formation RMS", "shape error", "odom RMS"))   # + the worst drone
        for b in blocks:
            name = b[0][0]
            e_form, e_odom, shape_err = [], [], []
            for _, tr, od, tg in b:
                P = np.array([tr[d] for d in self.drones])
                T = np.array([tg[d] for d in self.drones])
                O = np.array([od[d] for d in self.drones])
                e_form.append(np.sum((P - T) ** 2, axis=1))
                e_odom.append(np.sum((O - P) ** 2, axis=1))
                if name.startswith("circle"):
                    c = P[:, :2].mean(axis=0)
                    r = np.linalg.norm(P[:, :2] - c, axis=1)
                    shape_err.append(float(np.sqrt(np.mean((r - self.p["circle_r"]) ** 2))))
                else:
                    ax = 0 if name == "line_x" else 1
                    other = 1 - ax
                    shape_err.append(float(np.sqrt(np.mean((P[:, other] - np.mean(P[:, other])) ** 2))))
            per_drone = np.sqrt(np.mean(np.array(e_form), axis=0))                  # RMS of each drone over the measured seconds
            worst = int(np.argmax(per_drone))
            rms_form = math.sqrt(float(np.mean(e_form)))
            rms_odom = math.sqrt(float(np.mean(e_odom)))
            sh = float(np.mean(shape_err))
            good = rms_form <= self.p["max_formation_rms"] and sh <= self.p["max_shape_error"] and rms_odom <= self.p["max_odom_rms"]
            ok &= good
            print("%-10s %8d %12.3f m %12.3f m %10.3f m  worst drone%d %.3f m  %s" % (name, len(b), rms_form, sh, rms_odom, self.drones[worst], per_drone[worst],
                                                                                     "ok" if good else "OUT OF LIMITS"))
        sep_ok = self.min_sep3 >= self.p["min_separation"]
        ok &= sep_ok and len(blocks) == 5
        print("planned clearance of the transitions (horizontal): %s" % ", ".join("%s %.2f m" % (k, v) for k, v in self.clear_planned.items()))
        print("minimum separation: 3D %.2f m, horizontal %.2f m (limit %.2f m 3D)  %s" % (self.min_sep3, self.min_sep2, self.p["min_separation"], "ok" if sep_ok else "TOO CLOSE"))
        if len(blocks) != 5:
            print("only %d of 5 holds were measured" % len(blocks))
        print("FORMATION %s" % ("PASS" if ok else "FAIL"))
        return ok


def main(args=None):
    rclpy.init(args=args)
    node = FormationCheck()
    ok = False
    try:
        ok = node.run()
    except Exception as e:  # noqa: BLE001
        node.get_logger().error(str(e))
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(0 if ok else 2)


if __name__ == "__main__":
    main()
