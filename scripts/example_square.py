#!/usr/bin/env python3
"""
Example: take off, fly each drone around a 1 m square, land.

  ros2 run magis_bringup example_square.py --count 4
  ros2 run magis_bringup example_square.py --count 1 --side 1.5 --altitude 1.2

Works the same in simulation (make sim N) and on real drones with mocap (make real ...),
because it only uses the common magisros interface:
  /droneK/odom                                      where the drone is (world frame, m)
  /droneK/magisros/cmd/takeoff, cmd/land            services
  /droneK/magisros/setpoint_velocity/cmd_vel_unstamped   velocity command (world frame, m/s)

Copy this file to start your own controller.
"""
import argparse
import math
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.srv import CommandTOL
from nav_msgs.msg import Odometry
from rclpy.node import Node


class Drone:
    def __init__(self, node, name):
        self.name = name
        self.pos = None                     # (x, y, z) in the world frame
        node.create_subscription(Odometry, "/%s/odom" % name, self.on_odom, 10)
        self.cmd = node.create_publisher(Twist, "/%s/magisros/setpoint_velocity/cmd_vel_unstamped" % name, 10)
        self.takeoff_srv = node.create_client(CommandTOL, "/%s/magisros/cmd/takeoff" % name)
        self.land_srv = node.create_client(CommandTOL, "/%s/magisros/cmd/land" % name)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pos = (p.x, p.y, p.z)

    def call(self, client, altitude=0.0):
        client.wait_for_service(timeout_sec=10.0)
        req = CommandTOL.Request()
        req.altitude = float(altitude)
        client.call_async(req)              # the reply is not needed here

    def send_velocity(self, vx, vy, vz=0.0):
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = vx, vy, vz
        self.cmd.publish(t)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--count", type=int, default=1, help="number of drones (drone1..droneN)")
    ap.add_argument("--side", type=float, default=1.0, help="square side, m")
    ap.add_argument("--altitude", type=float, default=1.0, help="flight height, m")
    ap.add_argument("--speed", type=float, default=0.3, help="max horizontal speed, m/s")
    args = ap.parse_args()

    rclpy.init()
    node = Node("example_square")
    log = node.get_logger()
    drones = [Drone(node, "drone%d" % (i + 1)) for i in range(args.count)]
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    # 1. wait for odometry from every drone
    while any(d.pos is None for d in drones):
        log.info("waiting for /droneK/odom ...", throttle_duration_sec=2.0)
        time.sleep(0.2)

    # 2. take off and wait until every drone is near the flight height
    for d in drones:
        d.call(d.takeoff_srv, args.altitude)
    log.info("taking off to %.1f m" % args.altitude)
    while any(d.pos[2] < 0.8 * args.altitude for d in drones):
        time.sleep(0.2)
    time.sleep(2.0)

    # 3. square corners, relative to where each drone is now
    corners = {d.name: [(d.pos[0] + dx * args.side, d.pos[1] + dy * args.side)
                        for dx, dy in ((1, 0), (1, 1), (0, 1), (0, 0))] for d in drones}
    index = {d.name: 0 for d in drones}

    # 4. position -> velocity: fly toward the current corner, next corner within 0.15 m
    while any(index[d.name] < 4 for d in drones):
        for d in drones:
            if index[d.name] >= 4:
                d.send_velocity(0.0, 0.0)           # done: hold here
                continue
            tx, ty = corners[d.name][index[d.name]]
            ex, ey = tx - d.pos[0], ty - d.pos[1]
            dist = math.hypot(ex, ey)
            if dist < 0.15:
                index[d.name] += 1
                log.info("%s: corner %d reached" % (d.name, index[d.name]))
                continue
            speed = min(args.speed, 0.8 * dist)     # slow down near the corner
            d.send_velocity(speed * ex / dist, speed * ey / dist)
        time.sleep(0.05)                            # 20 Hz; magisros drops commands older than 0.5 s

    # 5. stop, land
    for d in drones:
        d.send_velocity(0.0, 0.0)
    time.sleep(2.0)
    for d in drones:
        d.call(d.land_srv)
    log.info("square done, landing")
    time.sleep(2.0)
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
