"""Position / velocity controller for one drone.

  ros2 launch magis_control control.launch.py namespace:=drone1
  ros2 launch magis_control control.launch.py namespace:=drone1 max_tilt_deg:=8.0 vel_kp_xy:=1.5
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Any parameter of config/default.yaml can be given on the command line.
OVERRIDES = ["rate", "velocity_frame", "setpoint_timeout", "odom_timeout", "pos_kp_xy", "pos_kp_z",
             "max_vel_xy", "max_vel_z", "vel_kp_xy", "vel_ki_xy", "vel_kd_xy", "vel_i_max",
             "max_accel_xy", "max_tilt_deg", "stick_per_deg", "yaw_kp", "max_yaw_rate"]


def _spawn(context):
    params = [os.path.join(get_package_share_directory("magis_control"), "config", "default.yaml")]
    extra = {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"}
    for name in OVERRIDES:
        value = LaunchConfiguration(name).perform(context)
        if value != "":
            extra[name] = value if name == "velocity_frame" else float(value)
    params.append(extra)
    return [Node(package="magis_control", executable="controller", name="controller",
                 namespace=LaunchConfiguration("namespace"), output="screen", parameters=params)]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument("namespace", default_value=""),
         DeclareLaunchArgument("use_sim_time", default_value="false")]
        + [DeclareLaunchArgument(n, default_value="") for n in OVERRIDES]
        + [OpaqueFunction(function=_spawn)])
