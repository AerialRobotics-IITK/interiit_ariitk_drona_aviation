"""Formation for N drones: one magis_control controller per drone + the formation executor.

  ros2 launch magis_formation formation.launch.py                       # 4 drones, real time
  ros2 launch magis_formation formation.launch.py use_sim_time:=true    # with make sim 4
  ros2 launch magis_formation formation.launch.py use_sim_time:=true auto_start:=true formation:=line

Needs magisros + magis_mocap running for /drone1../droneN (make sim N, or make real).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    count = int(arg("count"))
    sim = arg("use_sim_time").lower() == "true"
    names = ["drone%d" % (k + 1) for k in range(count)]
    ctrl_yaml = os.path.join(get_package_share_directory("magis_control"), "config", "default.yaml")
    form_yaml = arg("config") or os.path.join(
        get_package_share_directory("magis_formation"), "config", "formation.yaml")

    actions = []
    if arg("controllers").lower() == "true":
        for n in names:
            actions.append(Node(package="magis_control", executable="controller", name="controller", namespace=n,
                                output="screen", parameters=[ctrl_yaml, {"use_sim_time": sim}]))
    over = {"use_sim_time": sim, "drones": names, "auto_start": arg("auto_start").lower() == "true"}
    if arg("takeoff_together") != "":
        over["takeoff_together"] = arg("takeoff_together").lower() == "true"
    for key in ("formation", "centre_x", "centre_y", "theta", "h", "speed", "accel", "W_max"):
        v = arg(key)
        if v != "":
            over[key] = v if key == "formation" else (int(v) if key == "W_max" else float(v))
    actions.append(Node(package="magis_formation", executable="formation_node", name="formation", output="screen",
                        parameters=[form_yaml, over]))
    if arg("record").lower() == "true":          # desired vs actual -> results/<time>/ (report + plots on Ctrl+C)
        actions.append(Node(package="magis_formation", executable="trajectory_recorder", name="trajectory_recorder",
                            output="screen", sigterm_timeout="30", parameters=[{
                                "use_sim_time": sim, "drones": names,
                                "actual_topic": arg("actual_topic") or ("gz/odom" if sim else "odom")}]))
    return actions


def generate_launch_description():
    args = [DeclareLaunchArgument("count", default_value="4"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("takeoff_together", default_value="",
                                  description="true: all take off at once, false: one by one"),
            DeclareLaunchArgument("controllers", default_value="true",
                                  description="also start one magis_control controller per drone"),
            DeclareLaunchArgument("config", default_value="", description="formation parameter YAML"),
            DeclareLaunchArgument("record", default_value="false",
                                  description="true: record desired vs actual trajectory (trajectory_recorder)"),
            DeclareLaunchArgument("actual_topic", default_value="",
                                  description="actual trajectory topic under /<drone>/ (default gz/odom in sim)")]
    args += [DeclareLaunchArgument(k, default_value="") for k in
             ("formation", "centre_x", "centre_y", "theta", "h", "speed", "accel", "W_max")]
    return LaunchDescription(args + [OpaqueFunction(function=_spawn)])
