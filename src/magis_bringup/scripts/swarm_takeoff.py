#!/usr/bin/env python3
"""
Swarm smoke test through magisros: take off N drones together, hover, land.

  ros2 run magis_bringup swarm_takeoff.py --count 4
  ros2 run magis_bringup swarm_takeoff.py --count 10 --altitude 1.5 --hover 15

For each /droneK: waits for ~/state connected and ok_to_arm, calls
~/cmd/takeoff, checks the ground-truth height on /droneK/odom during the hover,
then calls ~/cmd/land and waits for every drone to disarm. Exits 0 if every
drone reached and held its altitude and disarmed after landing.
"""
import argparse
import sys
import threading
import time

import rclpy
from magisros_msgs.msg import State
from magisros_msgs.srv import CommandTOL
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class Drone:
    def __init__(self, node, name):
        self.name = name
        self.state = None
        self.z = None
        self.z0 = None
        node.create_subscription(State, "/%s/magisros/state" % name, self._on_state, 10)
        node.create_subscription(Odometry, "/%s/odom" % name, self._on_odom, 10)
        self.takeoff = node.create_client(CommandTOL, "/%s/magisros/cmd/takeoff" % name)
        self.land = node.create_client(CommandTOL, "/%s/magisros/cmd/land" % name)

    def _on_state(self, msg):
        self.state = msg

    def _on_odom(self, msg):
        self.z = msg.pose.pose.position.z
        if self.z0 is None:
            self.z0 = self.z

    def ready(self):
        return self.state is not None and self.state.connected and self.state.ok_to_arm and self.z is not None


def call(client, altitude, timeout=10.0):
    if not client.wait_for_service(timeout_sec=timeout):
        return False, "service not available"
    req = CommandTOL.Request()
    req.altitude = float(altitude)
    fut = client.call_async(req)
    end = time.monotonic() + timeout
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.05)
    if not fut.done():
        return False, "timeout"
    res = fut.result()
    return res.success, res.message


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--count", type=int, default=4)
    ap.add_argument("--altitude", type=float, default=1.0)
    ap.add_argument("--hover", type=float, default=10.0, help="seconds to hover before landing")
    ap.add_argument("--tolerance", type=float, default=0.3, help="allowed |height - target| during hover, m")
    ap.add_argument("--ready-timeout", type=float, default=60.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("swarm_takeoff")
    drones = [Drone(node, "drone%d" % (i + 1)) for i in range(args.count)]
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    log = node.get_logger()

    end = time.monotonic() + args.ready_timeout
    while time.monotonic() < end and not all(d.ready() for d in drones):
        time.sleep(0.2)
    not_ready = [d.name for d in drones if not d.ready()]
    if not_ready:
        log.error("not ready after %.0f s: %s" % (args.ready_timeout, ", ".join(not_ready)))
        return 1
    log.info("all %d drones ready; taking off to %.1f m" % (args.count, args.altitude))

    results = {}
    threads = [threading.Thread(target=lambda d=d: results.__setitem__(d.name, call(d.takeoff, args.altitude)))
               for d in drones]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    for d in drones:
        ok, msg = results[d.name]
        log.info("%s takeoff: %s (%s)" % (d.name, "ok" if ok else "FAILED", msg))

    # climb time + hover; track worst deviation during the last part of the hover
    climb = args.altitude / 0.4 + 3.0
    time.sleep(climb)
    worst = {d.name: 0.0 for d in drones}
    t_end = time.monotonic() + args.hover
    while time.monotonic() < t_end:
        for d in drones:
            h = d.z - d.z0
            worst[d.name] = max(worst[d.name], abs(h - args.altitude))
        time.sleep(0.1)
    heights = {d.name: d.z - d.z0 for d in drones}

    for d in drones:
        call(d.land, 0.0)
    log.info("landing")
    end = time.monotonic() + 40.0
    while time.monotonic() < end and any(d.state.armed for d in drones):
        time.sleep(0.2)
    still_armed = [d.name for d in drones if d.state.armed]
    if still_armed:
        log.error("still armed 40 s after LAND: %s" % ", ".join(still_armed))
    else:
        log.info("all drones landed and disarmed")

    failed = []
    for d in drones:
        ok = results[d.name][0] and worst[d.name] <= args.tolerance and d.name not in still_armed
        if not ok:
            failed.append(d.name)
        log.info("%s: height %.2f m, worst deviation %.2f m over %.0f s hover -> %s" % (
            d.name, heights[d.name], worst[d.name], args.hover, "PASS" if ok else "FAIL"))
    time.sleep(1.0)
    rclpy.shutdown()
    print("SWARM %s: %d/%d drones held %.1f m" % ("PASS" if not failed else "FAIL", args.count - len(failed),
                                                 args.count, args.altitude))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
