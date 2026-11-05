"""se3_controller + pluto_stick_adapter for drone1 in the Magis Gazebo simulation.

Start the simulation first (make sim), then in a dev shell (make dev):
  ros2 launch dpos_to_rpy magis_sim_drone1.launch.py
  ros2 run dpos_to_rpy fixed_setpoint.py --ros-args -p x:=0.0 -p y:=0.0 -p z:=1.0 \
      -p yaw_deg:=0.0 -p topic:=/drone1/setpoint -p frame:=world -p rate_hz:=20.0 \
      -p use_sim_time:=true

Both nodes read the same YAML (one section each). No values are set here.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('dpos_to_rpy'), 'config', 'magis_sim_drone1.yaml']),
            description='YAML with ALL parameters for both nodes (neither node has defaults)'),
        Node(package='dpos_to_rpy', executable='se3_controller_node',
             name='se3_controller', parameters=[config], output='screen'),
        Node(package='dpos_to_rpy', executable='pluto_stick_adapter_node',
             name='pluto_stick_adapter', parameters=[config], output='screen'),
    ])
