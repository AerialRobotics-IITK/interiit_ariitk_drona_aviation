"""One node controls the whole swarm.

  ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true
  ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true formation:=line h:=1.2
  ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true
  ros2 launch magis_swarm_control swarm_control.launch.py profile:=/path/test_arena.yaml

WHY ONE DICT. On ROS 2 Foxy, when a node gets a YAML file with a wildcard key (`/**:`) AND a parameter dict,
the YAML is silently dropped. So this file reads the six YAMLs itself, layers `profile:=` and the
command-line overrides on top, and hands the node ONE flat parameter dict. `respawn=False`: a crashed
controller is never restarted mid-flight with a fresh state machine.

Every value comes from config/*.yaml. The launch arguments below default to "" = "use the YAML"; only a
non-empty argument overrides the YAML. The node also runs without this file:
  ros2 run magis_swarm_control swarm_control_node --ros-args --params-file <yaml> [--params-file ...]
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "magis_swarm_control"
# the YAMLs live in the magis_config package: share/magis_config/<group>/<file>
CONFIG_FILES = ["swarm/mission.yaml", "swarm/high_level_controller.yaml", "swarm/wave_parameters.yaml",
                "safety/safety.yaml", "safety/arena.yaml", "control/low_level_controller.yaml"]
NODE_NAME = "swarm_control_node"


def _flatten(prefix, value, out):
    """{'a': {'b': 1}} -> {'a.b': 1}: ROS parameter names are dotted."""
    if isinstance(value, dict):
        for key, sub in value.items():
            _flatten(prefix + "." + key if prefix else key, sub, out)
    else:
        out[prefix] = value


def _read_yaml(path):
    """All ros__parameters of a YAML (node key `swarm_control_node:` or `/**:` or anything), flattened."""
    with open(path) as handle:
        doc = yaml.safe_load(handle) or {}
    flat = {}
    for node_entry in doc.values():
        if isinstance(node_entry, dict):
            _flatten("", node_entry.get("ros__parameters", {}), flat)
    return flat


def _camera_view(params, cameras_file):
    """safety.camera_view: the pose and intrinsics of camera 1 of the cameras file the EKF flies with, so the force field at the edge of the
    camera's picture is built from the same camera. Any problem = pose_loaded stays false (the measure is off, the node says so)."""
    params["safety.camera_view.pose_loaded"] = False
    if not cameras_file:
        return "no cameras_file given"
    path = os.path.expanduser(cameras_file)
    if not os.path.isfile(path):
        return "cameras file not found: %s" % path
    try:
        from aruco_detection.geometry import load_cameras
        cam = load_cameras(path)["cameras"][0]
        K, R, c = cam["K"], cam["R_wc"], cam["c"]
        params["safety.camera_view.position"] = [float(v) for v in c]
        params["safety.camera_view.R_wc"] = [float(R[i][j]) for i in range(3) for j in range(3)]
        params["safety.camera_view.fx"], params["safety.camera_view.fy"] = float(K[0][0]), float(K[1][1])
        params["safety.camera_view.cx"], params["safety.camera_view.cy"] = float(K[0][2]), float(K[1][2])
        params["safety.camera_view.width"], params["safety.camera_view.height"] = float(cam["width"]), float(cam["height"])
        params["safety.camera_view.pose_loaded"] = True
        return ""
    except Exception as exc:   # aruco_detection not sourced, a file without a camera, ...
        return "cannot read the camera pose from %s: %s" % (path, exc)


def _spawn(context):
    share = get_package_share_directory("magis_config")
    params = {}
    for name in CONFIG_FILES:
        params.update(_read_yaml(os.path.join(share, name)))
    profile = LaunchConfiguration("profile").perform(context)
    if profile:
        params.update(_read_yaml(profile))

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if arg("count"):
        count = int(arg("count"))
        params["swarm.num_drones"] = count
        params["swarm.swarm_ids"] = list(range(1, count + 1))
    if arg("ids"):
        ids = [int(v) for v in arg("ids").split(",") if v.strip()]
        params["swarm.num_drones"] = len(ids)
        params["swarm.swarm_ids"] = ids              # drone numbers = the ArUco ids on the drones: /drone<id>
    if arg("z_mode"):
        params["low_level.z_mode"] = arg("z_mode")
    if arg("formation"):
        params["formation.shape"] = arg("formation")
    if arg("h"):
        height = float(arg("h"))
        params["mission.takeoff_height"] = height
        if "formation.centre" in params:
            centre = list(params["formation.centre"])
            centre[2] = height
            params["formation.centre"] = centre
    if arg("flight_log_dir"):
        params["debug.flight_log_dir"] = arg("flight_log_dir")
    params["use_sim_time"] = arg("use_sim_time").lower() == "true"
    problem = _camera_view(params, arg("cameras_file"))
    if problem:
        print("[swarm_control.launch] camera view force field OFF: %s" % problem)

    actions = [Node(package=PACKAGE, executable=NODE_NAME, name=NODE_NAME, output="screen",
                    respawn=False, emulate_tty=True, parameters=[params])]
    if arg("bag").lower() == "true":
        topics = []
        for k in params["swarm.swarm_ids"]:
            topics += ["/drone%d/controller/tracking" % k, "/drone%d/magisros/state" % k]
        actions.append(ExecuteProcess(cmd=["ros2", "bag", "record"] + topics, output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("count", default_value="", description="number of drones (empty: mission.yaml)"),
        DeclareLaunchArgument("ids", default_value="", description="drone numbers = ArUco ids, e.g. 1,3,4 (overrides count)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("z_mode", default_value="", description="althold | direct (empty: YAML)"),
        DeclareLaunchArgument("formation", default_value="", description="circle | line (empty: YAML)"),
        DeclareLaunchArgument("h", default_value="", description="take-off / formation height, m (empty: YAML)"),
        DeclareLaunchArgument("profile", default_value="", description="extra YAML layered on top"),
        DeclareLaunchArgument("flight_log_dir", default_value="", description="folder of the flight CSVs, relative to the working directory (empty: debug.flight_log_dir of mission.yaml)"),
        DeclareLaunchArgument("bag", default_value="false", description="ros2 bag of tracking + state topics"),
        DeclareLaunchArgument("cameras_file", default_value="", description="cameras_*.yaml of the camera the EKF flies with: its field of view "
                                                                            "is the camera_view force field (empty: that measure is off)"),
        OpaqueFunction(function=_spawn),
    ])
