"""Replay a recorded run through the whole estimation chain again, offline (make replay RUN=... [SET="camera.pos_noise_xy=0.003"]).

Plays <run>/bag (the INPUTS: markers, camera_info, IMU, attitude, altitude, ToF, mocap) with bag_player_node (it publishes /clock too) and starts, on simulation time,
raw_pose_node, ekf_fusion (env replay, the settings of the run, plus the overrides SET), truth_node and eval_node, which writes the
CSVs into a NEW run folder (<run>_replay_<time>), so the original run stays as it was. Ends when the bag has been played.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _actions(context):
    run = os.path.expanduser(LC("run").perform(context))
    out = os.path.expanduser(LC("out_dir").perform(context))
    bag = os.path.join(run, "bag")
    if not os.path.isdir(bag):
        raise RuntimeError("%s has no bag/: record it with make record NAME=..." % run)
    with open(os.path.join(run, "meta.yaml")) as f:
        meta = yaml.safe_load(f) or {}
    drones = LC("drones").perform(context) or str(meta.get("drones", "1"))
    gz = str(meta.get("env", "real")) == "gazebo"          # a run recorded in the simulation (topics /gazebo/camera/...)
    cams = os.path.join(run, "cameras_runtime.yaml")
    if not os.path.isfile(cams):
        cams = os.path.expanduser(str(meta.get("cameras_file", "")))
    if not os.path.isfile(cams) and gz:
        cams = os.path.join(get_package_share_directory("magis_config"), "localization", "aruco_detection", "cameras_sim.yaml")
    if not os.path.isfile(cams):
        raise RuntimeError("no camera pose file for this run (cameras_runtime.yaml / meta cameras_file)")
    markers = "/gazebo/camera/markers" if gz else "/real/camera/markers"
    ext = os.path.join(run, "extrinsics_runtime.yaml")
    sets = [s for s in LC("set").perform(context).split() if "=" in s]
    override = ""
    if sets or gz:
        override = os.path.join(out, "ekf_override.yaml")
        os.makedirs(out, exist_ok=True)
        params = {"node.markers_topic": markers} if gz else {}
        for kv in sets:
            k, v = kv.split("=", 1)
            params[k] = yaml.safe_load(v)
        with open(override, "w") as f:
            yaml.safe_dump({"ekf2_node": {"ros__parameters": params}}, f)
    print("[replay] run %s, drones %s, camera pose %s, overrides %s -> %s" % (run, drones, cams, sets or "none", out))
    size = float(LC("marker_size").perform(context) or meta.get("marker_size", 0.06))
    aruco = Node(package="aruco_detection", executable="raw_pose_node", name="raw_pose_node", output="screen",
                 parameters=[{"use_sim_time": True, "cameras_file": cams, "markers_topic": markers, "marker_size": size}])
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ekf_fusion"), "launch", "ekf_fusion.launch.py")),
        launch_arguments={"env": "replay", "drones": drones, "tof": LC("tof").perform(context) or str(meta.get("tof", "false")), "cameras_file": cams,
                          "imu_rate": LC("imu_rate").perform(context) or str(meta.get("imu_rate", "25")), "override": override,
                          "marker_size": str(size)}.items())
    ev = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("localization_eval"), "launch", "eval.launch.py")),
        launch_arguments={"drones": drones, "run_dir": out, "plot_drone": LC("plot_drone").perform(context), "use_sim_time": "true",
                          "extrinsics_file": ext if os.path.isfile(ext) else "", "source": "gazebo" if gz else "mocap_drone"}.items())
    play = Node(package="localization_eval", executable="bag_player_node", name="bag_player_node", output="screen",
                parameters=[{"bag": bag, "rate": float(LC("rate").perform(context))}])
    return [aruco, ekf, ev, TimerAction(period=5.0, actions=[play]),
            RegisterEventHandler(OnProcessExit(target_action=play, on_exit=[
                TimerAction(period=3.0, actions=[EmitEvent(event=Shutdown(reason="bag played"))])]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("run", description="run folder with bag/ and meta.yaml"),
        DeclareLaunchArgument("out_dir", description="new run folder for the CSVs"),
        DeclareLaunchArgument("drones", default_value=""),
        DeclareLaunchArgument("set", default_value="", description="ekf_fusion overrides, 'key=value key=value'"),
        DeclareLaunchArgument("tof", default_value="", description="default: the run's own (meta.yaml)"),
        DeclareLaunchArgument("imu_rate", default_value="", description="default: the run's own"),
        DeclareLaunchArgument("marker_size", default_value="", description="default: the run's own"),
        DeclareLaunchArgument("plot_drone", default_value="0"),
        DeclareLaunchArgument("rate", default_value="1.0"),
        OpaqueFunction(function=_actions),
    ])
