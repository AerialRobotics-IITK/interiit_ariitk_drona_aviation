"""Formation for N drones: one magis_control controller per drone + the formation executor.

  ros2 launch magis_formation formation.launch.py                       # 4 drones, real time
  ros2 launch magis_formation formation.launch.py use_sim_time:=true    # with make sim 4
  ros2 launch magis_formation formation.launch.py use_sim_time:=true auto_start:=true formation:=line
  ros2 launch magis_formation formation.launch.py error_plot:=both     # + one magis_control window per drone

error_plot: swarm (default) one window, every drone: formation command (cmd_ref, cmd_vel) vs drone
(odom), opens at the first lift-off | drone: one magis_control error window per drone | both | none.

Needs magisros + magis_mocap running for /drone1../droneN (make sim N, or make real).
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


def parse_kv(text):
    """'a=1,b=2.5' -> {'a': 1.0, 'b': 2.5} (parameter overrides given on the command line)."""
    out = {}
    for item in text.replace(";", ",").split(","):
        if item.strip():
            key, _, val = item.partition("=")
            out[key.strip()] = float(val)
    return out


def _spawn(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    count = int(arg("count"))
    sim = arg("use_sim_time").lower() == "true"
    names = ["drone%d" % (k + 1) for k in range(count)]
    ctrl_yaml = os.path.join(get_package_share_directory("magis_control"), "config", "default.yaml")
    form_yaml = arg("config") or os.path.join(
        get_package_share_directory("magis_formation"), "config", "formation.yaml")

    plot = arg("error_plot").lower()
    if plot not in ("swarm", "drone", "both", "none"):
        raise RuntimeError("error_plot must be swarm, drone, both or none (got '%s')" % plot)
    actions = []
    if arg("controllers").lower() == "true":
        for n in names:
            # the formation sends world-frame (ENU) velocities: force velocity_frame whatever the yaml says
            ctrl = dict(yaml_params(ctrl_yaml), use_sim_time=sim, velocity_frame="world")
            if arg("z_mode"):
                ctrl["z_mode"] = arg("z_mode")
            ctrl.update(parse_kv(arg("ctrl_params")))      # e.g. vel_kp_xy=4,vel_ki_xy=2
            actions.append(Node(package="magis_control", executable="controller", name="controller", namespace=n,
                                output="screen", parameters=[ctrl]))
            if plot in ("drone", "both"):
                actions.append(Node(package="magis_control", executable="error_plot", name="error_plot",
                                    namespace=n, output="screen", parameters=[{"use_sim_time": sim}]))
    over = {"use_sim_time": sim, "drones": names, "auto_start": arg("auto_start").lower() == "true"}
    if arg("takeoff_together") != "":
        over["takeoff_together"] = arg("takeoff_together").lower() == "true"
    for key in ("formation", "centre_x", "centre_y", "theta", "h", "speed", "accel", "W_max"):
        v = arg(key)
        if v != "":
            over[key] = v if key == "formation" else (int(v) if key == "W_max" else float(v))
    over.update(parse_kv(arg("form_params")))               # e.g. kp=1.5 (the formation tracker)
    if plot in ("swarm", "both"):   # same yaml + overrides as formation_node: it draws the same slots
        actions.append(Node(package="magis_formation", executable="swarm_plot", name="swarm_plot",
                            output="screen", parameters=[dict(yaml_params(form_yaml), **over)]))
    actions.append(Node(package="magis_formation", executable="formation_node", name="formation", output="screen",
                        parameters=[dict(yaml_params(form_yaml), **over)]))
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
            DeclareLaunchArgument("error_plot", default_value="swarm",
                                  description="swarm: one window, formation command vs every drone | "
                                              "drone: one magis_control window per drone | both | none"),
            DeclareLaunchArgument("z_mode", default_value="",
                                  description="controllers' z: althold (firmware altitude hold) | direct "
                                              "(magis_control flies z); empty = magis_control default.yaml"),
            DeclareLaunchArgument("config", default_value="", description="formation parameter YAML"),
            DeclareLaunchArgument("record", default_value="false",
                                  description="true: record desired vs actual trajectory (trajectory_recorder)"),
            DeclareLaunchArgument("actual_topic", default_value="",
                                  description="actual trajectory topic under /<drone>/ (default gz/odom in sim)")]
    args += [DeclareLaunchArgument(k, default_value="") for k in
             ("formation", "centre_x", "centre_y", "theta", "h", "speed", "accel", "W_max")]
    return LaunchDescription(args + [OpaqueFunction(function=_spawn)])
