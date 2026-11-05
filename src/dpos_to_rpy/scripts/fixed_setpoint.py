#!/usr/bin/env python3
"""Bench-test helper: publish one fixed setpoint for dpos_to_rpy, freshly stamped.

All values are required parameters, e.g.:
  python3 fixed_setpoint.py --ros-args -p x:=0.0 -p y:=0.0 -p z:=1.0 -p yaw_deg:=0.0 \
      -p topic:=/drone1/setpoint -p frame:=world -p rate_hz:=20.0 -p use_sim_time:=true
"""
import math
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Transform, Twist
from trajectory_msgs.msg import MultiDOFJointTrajectory, MultiDOFJointTrajectoryPoint


class FixedSetpoint(Node):
    def __init__(self):
        super().__init__('fixed_setpoint')
        self.x = float(self.require('x'))
        self.y = float(self.require('y'))
        self.z = float(self.require('z'))
        self.yaw = math.radians(float(self.require('yaw_deg')))
        self.frame = str(self.require('frame'))
        topic = str(self.require('topic'))
        rate = float(self.require('rate_hz'))
        self.pub = self.create_publisher(MultiDOFJointTrajectory, topic, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f'publishing ({self.x}, {self.y}, {self.z}) yaw {math.degrees(self.yaw):.0f} deg '
            f'in "{self.frame}" on {topic}')

    def require(self, name):
        p = self.declare_parameter(name)
        if p.type_ == Parameter.Type.NOT_SET:
            self.get_logger().fatal(f'missing required parameter: -p {name}:=...')
            sys.exit(1)
        return p.value

    def tick(self):
        tf = Transform()
        tf.translation.x, tf.translation.y, tf.translation.z = self.x, self.y, self.z
        tf.rotation.z = math.sin(self.yaw / 2.0)
        tf.rotation.w = math.cos(self.yaw / 2.0)
        pt = MultiDOFJointTrajectoryPoint()
        pt.transforms = [tf]
        pt.velocities = [Twist()]
        pt.accelerations = [Twist()]
        msg = MultiDOFJointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame
        msg.joint_names = ['base_link']
        msg.points = [pt]
        self.pub.publish(msg)


def main():
    rclpy.init(args=sys.argv)
    node = FixedSetpoint()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
