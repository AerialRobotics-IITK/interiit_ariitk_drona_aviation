"""Kept for existing scripts: same as `ros2 launch dpos_to_rpty magis_sim.launch.py drones:=drone1`.

  ros2 launch dpos_to_rpty magis_sim_drone1.launch.py
  ros2 run dpos_to_rpty send_setpoint.py --ros-args -p x:=0.0 -p y:=0.0 -p z:=1.0 \
      -p yaw_deg:=0.0 -p topic:=/drone1/setpoint -p frame:=world -p rate_hz:=20.0 \
      -p use_sim_time:=true
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('dpos_to_rpty'), 'launch', 'magis_sim.launch.py'])),
            launch_arguments={'drones': 'drone1'}.items()),
    ])
