#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from custom_msgs.msg import PlutoMsg
from nav_msgs.msg import Odometry

class SpiralFlightNode(Node):
    def __init__(self):
        super().__init__('spiral_flight')
        self.pub = self.create_publisher(PlutoMsg, '/drone1/drone_command', 10)
        self.sub = self.create_subscription(Odometry, '/drone1/odom', self.odom_callback, 10)
        
        self.current_z = 0.0
        self.state = 'TAKEOFF'
        self.state_start_time = time.time()
        
        # Publish commands at 20 Hz
        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info("Spiral flight node started. Initiating takeoff...")

    def odom_callback(self, msg: Odometry):
        self.current_z = msg.pose.pose.position.z

    def get_msg(self, roll=1500, pitch=1500, yaw=1500, throttle=1500, cmd_type=0):
        msg = PlutoMsg()
        msg.rc_roll = int(roll)
        msg.rc_pitch = int(pitch)
        msg.rc_yaw = int(yaw)
        msg.rc_throttle = int(throttle)
        msg.rc_aux1 = 1800  # Nose-relative mode (pitch/roll follow the drone's heading)
        msg.rc_aux2 = 1000  # Developer mode off
        msg.rc_aux3 = 1500  # Altitude hold mode enabled
        msg.rc_aux4 = 1500  # Armed
        msg.command_type = cmd_type
        return msg

    def control_loop(self):
        elapsed = time.time() - self.state_start_time

        if self.state == 'TAKEOFF':
            # command_type: 1 auto-climbs to ~1.2m from disarmed state
            self.pub.publish(self.get_msg(cmd_type=1))
            if elapsed > 4.0 and self.current_z >= 1.0:
                self.get_logger().info(f"Takeoff reached {self.current_z:.2f} m. Starting spiral ascent...")
                self.state = 'SPIRAL'
                self.state_start_time = time.time()

        elif self.state == 'SPIRAL':
            # Pitch forward (1540), Yaw clockwise (1650), Throttle up climb (1600)
            self.pub.publish(self.get_msg(
                pitch=1540,     # ~2.8 deg forward tilt
                yaw=1650,       # ~0.4 rad/s turn rate
                throttle=1600,  # ~0.22 m/s vertical climb rate
                cmd_type=0
            ))
            if elapsed > 7.0:
                self.get_logger().info(f"Spiral complete at {self.current_z:.2f} m. Entering hover...")
                self.state = 'HOVER'
                self.state_start_time = time.time()

        elif self.state == 'HOVER':
            # Neutral sticks (1500 holds altitude in rc_aux3: 1500)
            self.pub.publish(self.get_msg(
                roll=1500, pitch=1500, yaw=1500, throttle=1500, cmd_type=0
            ))
            if elapsed > 5.0:
                self.get_logger().info("Hover complete. Initiating landing...")
                self.state = 'LAND'
                self.state_start_time = time.time()

        elif self.state == 'LAND':
            # command_type: 2 commands descent, touchdown, and motor disarm
            self.pub.publish(self.get_msg(cmd_type=2))
            if elapsed > 4.0:
                self.get_logger().info("Landed and disarmed. Exiting.")
                rclpy.shutdown()

def main():
    rclpy.init()
    node = SpiralFlightNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

if __name__ == '__main__':
    main()
