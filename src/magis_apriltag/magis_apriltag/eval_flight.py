"""eval_flight: a scripted flight for the evaluation: every drone arms, takes off, flies laps of a small square around
its spawn point (all drones at once), and lands. The controllers (magis_control) must be running, one per drone.

  ros2 run magis_apriltag eval_flight --ros-args -p count:=4 -p use_sim_time:=true -p laps:=2 -p amplitude:=0.35

Moving drones matter: the camera estimate lags a little, and the error grows with the speed and towards the edge of the
view, none of which a drone sitting on the ground shows. The square stays within the camera's view (keep amplitude
small enough for the spawn spacing: neighbours are 1 m apart). Transitions use Gazebo's truth, only to sequence the flight.
Exit code 0 when every drone landed, 1 otherwise.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.srv import TakeOff
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import SetBool, Trigger

from magis_apriltag.params import number


class Flight(Node):
    def __init__(self):
        super().__init__("eval_flight")
        self.declare_parameter("count", 1)
        self.alt = number(self, "altitude", 1.0)
        self.amp = number(self, "amplitude", 0.35)
        self.laps = int(number(self, "laps", 2))
        self.tol = number(self, "tol", 0.07)
        self.dwell = number(self, "dwell", 0.6)
        self.wp_timeout = number(self, "wp_timeout", 12.0)
        self.max_time = number(self, "max_time", 300.0)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.d = {}
        for i in range(int(self.get_parameter("count").value)):
            n = "drone%d" % (i + 1)
            s = {"state": "WAIT", "fut": None, "truth": None, "i": 0, "lap": 0, "wp": [], "msg": "",
                 "arm": self.create_client(SetBool, "/%s/arm" % n), "takeoff": self.create_client(TakeOff, "/%s/take_off" % n),
                 "release": self.create_client(Trigger, "/%s/controller/release" % n),
                 "land": self.create_client(SetBool, "/%s/land" % n), "pub": self.create_publisher(Twist, "/%s/cmd_pos" % n, 10)}
            self.create_subscription(Odometry, "/%s/gz/odom" % n, lambda m, s=s: s.__setitem__("truth", (
                m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z)), qos)
            self.d[n] = s
        self.t0 = None            # taken at the first tick with a valid clock (sim time reads 0 until the first /clock message)
        self.ok = None
        self.create_timer(0.1, self._tick)
        self.get_logger().info("flying %d drone(s): %d lap(s) of a %.2f m square at %.2f m" % (len(self.d), self.laps, 2 * self.amp, self.alt))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _fail(self, n, s, why):
        s["state"], s["msg"] = "FAILED", why
        self.get_logger().error("%s: %s" % (n, why))

    def _step(self, n, s, now):
        st = s["state"]
        tr = s["truth"]
        if st == "WAIT":
            if tr is not None and s["arm"].service_is_ready() and s["takeoff"].service_is_ready():
                s["x0"], s["y0"] = tr[0], tr[1]
                s["fut"] = s["arm"].call_async(SetBool.Request(data=True))
                s["state"] = "ARMING"
        elif st == "ARMING" and s["fut"].done():
            r = s["fut"].result()
            if not r.success:
                return self._fail(n, s, "arm refused: %s" % r.message)
            s["fut"] = s["takeoff"].call_async(TakeOff.Request(altitude=self.alt))
            s["state"] = "TAKEOFF"
        elif st == "TAKEOFF" and s["fut"].done():
            r = s["fut"].result()
            if not r.success:
                return self._fail(n, s, "take_off refused: %s" % r.message)
            s["t_start"], s["state"] = now, "CLIMB"
        elif st == "CLIMB":
            if tr[2] > 0.85 * self.alt:
                a = self.amp
                s["wp"] = [(s["x0"] + dx, s["y0"] + dy) for dx, dy in ((a, a), (a, -a), (-a, -a), (-a, a))]
                s["t_wp"], s["t_hold"], s["state"] = now, None, "FLY"
                self.get_logger().info("%s: at %.2f m, flying" % (n, tr[2]))
            elif now - s["t_start"] > 25.0:
                self._fail(n, s, "did not reach the altitude (z = %.2f m)" % tr[2])
        elif st == "FLY":
            wx, wy = s["wp"][s["i"]]
            m = Twist()
            m.linear.x, m.linear.y, m.linear.z = wx, wy, self.alt
            s["pub"].publish(m)
            near = math.hypot(tr[0] - wx, tr[1] - wy) < self.tol
            if near and s["t_hold"] is None:
                s["t_hold"] = now
            if not near:
                s["t_hold"] = None
            if now - s["t_wp"] > self.wp_timeout and not (s["t_hold"] is not None and now - s["t_hold"] >= self.dwell):
                # never report a flight that did not happen: the drone is not tracking its setpoints (controller released after
                # "odom lost", odometry not fresh, drone not armed ...)
                return self._fail(n, s, "did not reach waypoint %d within %.0f s (at %.2f, %.2f, target %.2f, %.2f): the controller is "
                                  "not tracking, see controller_%s.log" % (s["i"], self.wp_timeout, tr[0], tr[1], wx, wy, n))
            if s["t_hold"] is not None and now - s["t_hold"] >= self.dwell:
                s["i"] += 1
                s["t_wp"], s["t_hold"] = now, None
                if s["i"] >= len(s["wp"]):
                    s["i"] = 0
                    s["lap"] += 1
                    self.get_logger().info("%s: lap %d / %d" % (n, s["lap"], self.laps))
                    if s["lap"] >= self.laps:
                        s["fut"] = s["release"].call_async(Trigger.Request())
                        s["state"] = "RELEASE"
        elif st == "RELEASE" and s["fut"].done():
            s["fut"] = s["land"].call_async(SetBool.Request(data=True))
            s["state"], s["t_land"] = "LAND", now
        elif st == "LAND" and s["fut"].done():
            if tr[2] < 0.08:
                s["state"] = "DONE"
            elif now - s["t_land"] > 40.0:
                self._fail(n, s, "did not land (z = %.2f m)" % tr[2])

    def _tick(self):
        now = self._now()
        if self.t0 is None:
            if now > 0.0:
                self.t0 = now
            return
        for n, s in self.d.items():
            if s["state"] not in ("DONE", "FAILED"):
                self._step(n, s, now)
        states = [s["state"] for s in self.d.values()]
        if all(x in ("DONE", "FAILED") for x in states):
            self.ok = all(x == "DONE" for x in states)
        elif now - self.t0 > self.max_time:
            self.get_logger().error("time limit %.0f s: states %s" % (self.max_time, states))
            self.ok = False


def main(args=None):
    rclpy.init(args=args)
    node = Flight()
    try:
        while rclpy.ok() and node.ok is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.ok = False
    finally:
        ok = bool(node.ok)
        node.get_logger().info("flight %s" % ("finished" if ok else "FAILED: " + ", ".join(
            "%s %s %s" % (n, s["state"], s["msg"]) for n, s in node.d.items())))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
