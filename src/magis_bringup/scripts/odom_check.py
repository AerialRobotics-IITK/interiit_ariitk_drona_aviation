#!/usr/bin/env python3
"""
Check the mocap-style world-frame odometry of every drone (sim or real).

  ros2 run magis_bringup odom_check.py --count 4            # static checks
  ros2 run magis_bringup odom_check.py --count 4 --fly      # + takeoff, move drone1 +X, land

Static, per /droneK:
  /droneK/odom arrives at >= --min-rate Hz, frame_id 'world', child 'droneK/base_link'
  /droneK/pose arrives, TF world -> droneK/base_link matches the odom pose
  position matches the spawn position in <run_dir>/swarm.yaml (sim; skipped if absent)
  all drones at distinct positions (no two odom streams for the same body)
--fly: all take off to 1 m; drone --mover pitches forward (rc/override pitch 1530 for
  1 s; drones spawn facing +X), then coasts: ~0.6 m, less than the 1 m grid spacing so it
  cannot reach a neighbour; its odom must move along +X (world) by >= 0.3 m with little
  sideways motion, the others must stay put; then all land. With the drift model on
  (swarm.yaml drift: true) every drone wanders, so these motion checks are only reported.
"""
import argparse
import math
import os
import sys
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from magisros_msgs.msg import OverrideRCIn, State
from magisros_msgs.srv import CommandTOL
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class Drone:
    def __init__(self, node, name):
        self.name = name
        self.odom = None
        self.n_odom = 0
        self.pose = None
        self.state = None
        node.create_subscription(Odometry, "/%s/odom" % name, self._on_odom, 10)
        node.create_subscription(PoseStamped, "/%s/pose" % name, lambda m: setattr(self, "pose", m), 10)
        node.create_subscription(State, "/%s/magisros/state" % name, lambda m: setattr(self, "state", m), 10)
        self.takeoff = node.create_client(CommandTOL, "/%s/magisros/cmd/takeoff" % name)
        self.land = node.create_client(CommandTOL, "/%s/magisros/cmd/land" % name)
        self.rc = node.create_publisher(OverrideRCIn, "/%s/magisros/rc/override" % name, 10)

    def _on_odom(self, msg):
        self.odom = msg
        self.n_odom += 1

    def xyz(self):
        p = self.odom.pose.pose.position
        return (p.x, p.y, p.z)


def call(client, altitude, timeout=10.0):
    if not client.wait_for_service(timeout_sec=timeout):
        return False
    req = CommandTOL.Request()
    req.altitude = float(altitude)
    fut = client.call_async(req)
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.05)
    return fut.done() and fut.result().success


class Checker:
    def __init__(self, log):
        self.log = log
        self.failed = 0

    def check(self, ok, what):
        if ok:      # Foxy: one severity per call site
            self.log.info("ok   " + what)
        else:
            self.log.error("FAIL " + what)
        self.failed += 0 if ok else 1
        return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--count", type=int, default=4)
    ap.add_argument("--swarm-yaml", default=os.path.expanduser("~/.magis/sitl/swarm.yaml"))
    ap.add_argument("--min-rate", type=float, default=50.0)
    ap.add_argument("--spawn-tol", type=float, default=0.05)
    ap.add_argument("--fly", action="store_true")
    ap.add_argument("--mover", default="drone1")
    args = ap.parse_args()

    rclpy.init()
    node = Node("odom_check")
    log = node.get_logger()
    drones = {("drone%d" % (i + 1)): Drone(node, "drone%d" % (i + 1)) for i in range(args.count)}
    tf_buf = Buffer()
    TransformListener(tf_buf, node)
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    c = Checker(log)

    end = time.monotonic() + 30.0
    while time.monotonic() < end and not all(d.odom and d.pose for d in drones.values()):
        time.sleep(0.2)
    for d in drones.values():
        c.check(d.odom is not None and d.pose is not None, "%s: /%s/odom and /%s/pose received" % (d.name, d.name, d.name))
    if c.failed:
        print("ODOM FAIL: missing streams")
        return 1

    # rate (wall clock; sim RTF ~1)
    n0 = {k: d.n_odom for k, d in drones.items()}
    time.sleep(2.0)
    for k, d in drones.items():
        rate = (d.n_odom - n0[k]) / 2.0
        c.check(rate >= args.min_rate, "%s: odom rate %.0f Hz (>= %.0f)" % (k, rate, args.min_rate))

    spawn = {}
    drift = False
    if os.path.isfile(args.swarm_yaml):
        with open(args.swarm_yaml) as f:
            manifest = yaml.safe_load(f)
        spawn = {e["name"]: e["spawn"] for e in manifest["drones"]}
        drift = bool(manifest.get("drift", False))
    for k, d in drones.items():
        o = d.odom
        c.check(o.header.frame_id == "world" and o.child_frame_id == k + "/base_link",
                "%s: frames '%s' -> '%s'" % (k, o.header.frame_id, o.child_frame_id))
        x, y, z = d.xyz()
        try:
            t = tf_buf.lookup_transform("world", k + "/base_link", Time(), timeout=Duration(seconds=2.0)).transform
            err = math.dist((t.translation.x, t.translation.y, t.translation.z), (x, y, z))
            c.check(err < 0.05, "%s: TF world->%s/base_link matches odom (%.3f m)" % (k, k, err))
        except Exception as e:      # noqa: BLE001
            c.check(False, "%s: TF world->%s/base_link: %s" % (k, k, e))
        if k in spawn:
            sx, sy, _ = spawn[k]
            err = math.hypot(x - sx, y - sy)
            c.check(err < args.spawn_tol and z < 0.15,
                    "%s: at (%.2f, %.2f, %.2f), spawn (%.2f, %.2f), error %.3f m" % (k, x, y, z, sx, sy, err))
        else:
            log.info("%s: at (%.2f, %.2f, %.2f) (no swarm.yaml spawn to compare)" % (k, x, y, z))
    names = list(drones)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            dist = math.dist(drones[names[i]].xyz()[:2], drones[names[j]].xyz()[:2])
            if dist < 0.2:
                c.check(False, "%s and %s report the same position (%.2f m apart)" % (names[i], names[j], dist))

    if args.fly:
        end = time.monotonic() + 60.0
        while time.monotonic() < end and not all(d.state and d.state.connected and d.state.ok_to_arm
                                                 for d in drones.values()):
            time.sleep(0.2)
        oks = {}
        ths = [threading.Thread(target=lambda d=d: oks.__setitem__(d.name, call(d.takeoff, 1.0)))
               for d in drones.values()]
        [t.start() for t in ths]
        [t.join() for t in ths]
        c.check(all(oks.values()), "takeoff accepted by all")
        time.sleep(6.0)
        before = {k: d.xyz() for k, d in drones.items()}
        mover = drones[args.mover]
        t_end = time.monotonic() + 1.0
        while time.monotonic() < t_end:          # sticks only: pitch forward (nose down) ~2 deg
            m = OverrideRCIn()
            m.channels = [1500, 1530, 0, 1500]
            mover.rc.publish(m)
            time.sleep(0.05)
        time.sleep(3.0)         # sticks centre after 0.5 s: the drone levels and coasts to a stop
        after = {k: d.xyz() for k, d in drones.items()}
        if drift:
            log.info("drift model is on (make sim DRIFT=0 for the hold test): movement reported, not checked")
        for k in drones:
            dx, dy = after[k][0] - before[k][0], after[k][1] - before[k][1]
            if drift:
                log.info("info %s: moved dx %+.2f dy %+.2f m, height %.2f m" % (
                    k, dx, dy, after[k][2]))
                continue
            if k == args.mover:
                c.check(0.3 < dx < 0.9 and abs(dy) < 0.3 * dx,
                        "%s: pitched forward (facing +X), odom moved dx %.2f dy %.2f" % (k, dx, dy))
            else:
                c.check(math.hypot(dx, dy) < 0.2, "%s: held position while %s moved (%.2f m)" % (
                    k, args.mover, math.hypot(dx, dy)))
            c.check(abs(after[k][2] - 1.0) < 0.3, "%s: height %.2f m" % (k, after[k][2]))
        for d in drones.values():
            call(d.land, 0.0)
        end = time.monotonic() + 40.0
        while time.monotonic() < end and any(d.state.armed for d in drones.values()):
            time.sleep(0.2)
        c.check(not any(d.state.armed for d in drones.values()), "all landed and disarmed")

    time.sleep(0.5)
    rclpy.shutdown()
    print("ODOM %s: %d drones, %d failed checks" % ("PASS" if not c.failed else "FAIL", args.count, c.failed))
    return 1 if c.failed else 0


if __name__ == "__main__":
    sys.exit(main())
