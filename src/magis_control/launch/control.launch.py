"""Position / velocity controller for one drone.

  ros2 launch magis_control control.launch.py namespace:=drone1
  ros2 launch magis_control control.launch.py namespace:=drone1 max_tilt_deg:=8.0 vel_kp_xy:=1.5
  ros2 launch magis_control control.launch.py namespace:=drone1 plot:=false   # no error plot window
"""
import os

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def yaml_params(path):
    """The ros__parameters of a parameter YAML (first node entry), as a dict.

    Foxy: when a node gets a YAML whose entry is a wildcard (/** or /**/controller) and a dict
    (launch writes it under the exact node name), only the exact entry is applied and the whole YAML
    is silently ignored. So the launch files merge YAML + overrides into one dict instead."""
    with open(path) as f:
        data = yaml.safe_load(f) or {}
    for entry in data.values():
        return dict(entry.get("ros__parameters", {}))
    return {}


# Any parameter of config/default.yaml can be given on the command line.
OVERRIDES = ["rate", "velocity_frame", "setpoint_timeout", "odom_timeout", "pos_kp_xy", "pos_kp_z",
             "max_vel_xy", "max_vel_z", "vel_kp_xy", "vel_ki_xy", "vel_kd_xy", "vel_i_max",
             "max_accel_xy", "max_tilt_deg", "stick_per_deg", "yaw_kp", "max_yaw_rate", "accel_lpf_hz",
             "max_accel_slew", "drag_ff_xy", "vel_pos_kp", "vel_pos_max",
             "tracking_log_period", "throttle_deadband", "z_hold_deadband", "z_pulse_period",
             "z_mode", "hover_stick", "vel_kp_z", "vel_ki_z"]
STRINGS = ("velocity_frame", "z_mode")


def _spawn(context):
    params = yaml_params(os.path.join(get_package_share_directory("magis_control"), "config", "default.yaml"))
    extra = {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"}
    for name in OVERRIDES:
        value = LaunchConfiguration(name).perform(context)
        if value != "":
            extra[name] = value if name in STRINGS else float(value)
    params.update(extra)
    nodes = [Node(package="magis_control", executable="controller", name="controller",
                  namespace=LaunchConfiguration("namespace"), output="screen", parameters=[params])]
    if LaunchConfiguration("plot").perform(context).lower() == "true":
        # opens a live tracking-error window when the first cmd_pos / cmd_vel arrives
        nodes.append(Node(package="magis_control", executable="error_plot", name="error_plot",
                          namespace=LaunchConfiguration("namespace"), output="screen",
                          parameters=[{"use_sim_time": extra["use_sim_time"],
                                       "window_sec": float(LaunchConfiguration("plot_window").perform(context))}]))
    return nodes


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument("namespace", default_value=""),
         DeclareLaunchArgument("use_sim_time", default_value="false"),
         DeclareLaunchArgument("plot", default_value="true",
                               description="live tracking-error window on the first command"),
         DeclareLaunchArgument("plot_window", default_value="20.0", description="seconds shown")]
        + [DeclareLaunchArgument(n, default_value="") for n in OVERRIDES]
        + [OpaqueFunction(function=_spawn)])
