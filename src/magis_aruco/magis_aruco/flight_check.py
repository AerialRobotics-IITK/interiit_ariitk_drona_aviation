"""Fly one or more drones through a fixed pattern, for the simulation check (make sim_aruco_check).

arm -> take off -> waypoints (cmd_pos) -> release controller -> land. Needs magis_control running for
the drones. The camera-vs-truth comparison is done by aruco_eval_node in parallel.

  ros2 run magis_aruco aruco_flight_check --ros-args -p use_sim_time:=true -p drones:=[1]
"""
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from magisros_msgs.srv import TakeOff
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_srvs.srv import SetBool, Trigger

PATTERN = [(0.0, 0.0, 1.0), (1.0, 0.8, 1.2), (-1.0, 0.8, 0.8), (-1.0, -0.8, 1.2), (1.0, -0.8, 0.8),
           (0.0, 0.0, 1.0), (0.0, 1.2, 1.4), (0.0, -1.2, 0.6), (0.0, 0.0, 1.0)]


class FlightCheck(Node):
    def __init__(self):
        super().__init__("aruco_flight_check")
        self.declare_parameter("drones", [1])
        self.declare_parameter("hold_s", 7.0)
        self.declare_parameter("ground_s", 8.0)     # stationary on the floor before arming (tracking on the ground is checked)
        self.declare_parameter("takeoff_z", 1.0)
        self.declare_parameter("lateral_scale", 0.65)
        self.declare_parameter("drone_spacing", 0.4)   # m between drones in x (several drones: each flies the pattern shifted)
        self.declare_parameter("z_scale", 0.5)      # waypoint heights = takeoff_z + (z - 1) * z_scale
        self.declare_parameter("center_x", 0.0)     # centre of the flown pattern [m]: what the (tilted, calibrated) roof camera sees at flight height
        self.declare_parameter("center_y", 0.0)
        self.drones = [int(d) for d in self.get_parameter("drones").value]
        self.hold = float(self.get_parameter("hold_s").value)
        self.z0 = float(self.get_parameter("takeoff_z").value)
        self.scale = float(self.get_parameter("lateral_scale").value)
        self.odom = {}
        self.pos = {d: self.create_publisher(Twist, "/drone%d/cmd_pos" % d, 1) for d in self.drones}
        for d in self.drones:
            self.create_subscription(Odometry, "/drone%d/odom" % d, lambda m, d=d: self.odom.__setitem__(d, m), 5)

    def spin_for(self, s):
        end = self.get_clock().now().nanoseconds + int(s * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, srv_type, name, req, timeout=15.0):
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("service %s not available" % name)
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if fut.result() is None:
            raise RuntimeError("service %s timed out" % name)
        return fut.result()

    def wait_ready(self, timeout=90.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self.spin_for(0.5)
            if all(d in self.odom for d in self.drones):
                return
        raise RuntimeError("no /droneK/odom for %s after %.0f s" % ([d for d in self.drones if d not in self.odom], timeout))

    def goto(self, d, x, y, z):
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z = float(x), float(y), float(z)
        self.pos[d].publish(m)

    def run(self):
        self.get_logger().info("waiting for /droneK/odom ...")
        self.wait_ready()
        self.spin_for(float(self.get_parameter("ground_s").value))
        for d in self.drones:
            r = self.call(SetBool, "/drone%d/arm" % d, SetBool.Request(data=True))
            self.get_logger().info("drone%d arm: %s %s" % (d, r.success, r.message))
            if not r.success:
                return False
        for d in self.drones:
            req = TakeOff.Request()
            req.altitude = self.z0
            r = self.call(TakeOff, "/drone%d/take_off" % d, req)
            self.get_logger().info("drone%d take_off: %s %s" % (d, r.success, r.message))
            if not r.success:
                return False
        self.spin_for(8.0)
        zs = float(self.get_parameter("z_scale").value)
        for k, (x, y, z) in enumerate(PATTERN):
            z = self.z0 + (z - 1.0) * zs
            for n, d in enumerate(self.drones):
                # several drones: shift each one's pattern so they do not collide (1 m grid spacing)
                self.goto(d, float(self.get_parameter("center_x").value) + self.scale * x * 0.5 + (n - (len(self.drones) - 1) / 2.0) * float(self.get_parameter("drone_spacing").value),
                          float(self.get_parameter("center_y").value) + self.scale * y * 0.5, z)
            self.get_logger().info("waypoint %d/%d: (%.1f, %.1f, %.1f)" % (k + 1, len(PATTERN), x, y, z))
            self.spin_for(self.hold)
        for d in self.drones:
            self.call(Trigger, "/drone%d/controller/release" % d, Trigger.Request())
            r = self.call(SetBool, "/drone%d/land" % d, SetBool.Request(data=True))
            self.get_logger().info("drone%d land: %s %s" % (d, r.success, r.message))
        self.spin_for(6.0)
        return True


def main(args=None):
    rclpy.init(args=args)
    node = FlightCheck()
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
