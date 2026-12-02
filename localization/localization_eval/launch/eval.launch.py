"""The evaluation: truth_node (mocap -> /eval/truth/droneK/odom) + eval_node (raw vs EKF vs truth: live window, error topics, CSV).

  ros2 launch localization_eval eval.launch.py drones:=1 run_dir:=logs/hardware/vision_tests/static_01_... plot_drone:=1   (make eval)

drones        ArUco ids = drone numbers, comma separated          plot_drones  drones that get a live window (one window each, comma separated); plot_drone: one drone, 0 = no window
run_dir       where the CSVs of the run go (empty = nothing saved)   source     mocap_drone | mocap | gazebo (default: config truth.source)
extrinsics_file  T_BM + time offset of the mocap (default: config truth.extrinsics_file)
use_sim_time  true for the gazebo profile and for make replay
Every other setting is config/eval.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _nodes(context):
    cfg = LC("config").perform(context) or os.path.join(get_package_share_directory("magis_config"), "localization", "localization_eval", "eval.yaml")
    drones = [int(d) for d in LC("drones").perform(context).split(",") if d.strip()]
    if not drones:
        raise RuntimeError("drones must list the ArUco ids, e.g. drones:=1,2")
    sim = LC("use_sim_time").perform(context).lower() == "true"
    truth = {"config": cfg, "drones": drones, "use_sim_time": sim}
    if LC("source").perform(context):
        truth["source"] = LC("source").perform(context)
    if LC("extrinsics_file").perform(context):
        truth["extrinsics_file"] = LC("extrinsics_file").perform(context)
    ev = {"config": cfg, "drones": drones, "use_sim_time": sim, "run_dir": os.path.expanduser(LC("run_dir").perform(context)),
          "plot_drone": int(LC("plot_drone").perform(context))}
    plotted = [int(d) for d in LC("plot_drones").perform(context).split(",") if d.strip()]
    if plotted:                      # an empty list is not a valid ROS parameter value
        ev["plot_drones"] = plotted
    return [Node(package="localization_eval", executable="truth_node", name="truth_node", output="screen", parameters=[truth]),
            Node(package="localization_eval", executable="eval_node", name="eval_node", output="screen", emulate_tty=True,
                 parameters=[ev])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="config/eval.yaml (default: the installed one)"),
        DeclareLaunchArgument("drones", default_value="1"),
        DeclareLaunchArgument("run_dir", default_value=""),
        DeclareLaunchArgument("plot_drone", default_value="0"),
        DeclareLaunchArgument("plot_drones", default_value=""),
        DeclareLaunchArgument("source", default_value=""),
        DeclareLaunchArgument("extrinsics_file", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_nodes),
    ])
