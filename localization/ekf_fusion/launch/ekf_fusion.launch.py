"""The EKF fusion on real drones: the filter (mode px4) + drone_odom_publisher, so that /droneK/odom exists.

  ros2 launch ekf_fusion ekf_fusion.launch.py drones:=1 tof:=false imu_rate:=25     (make ekf_fusion TOF=false)
  ros2 launch ekf_fusion ekf_fusion.launch.py env:=gazebo drones:=1 tof:=true imu_rate:=100   (make ekf_fusion, profile gazebo-camera)

env:=real (default) reads /real/camera/markers, wall clock. env:=gazebo reads /gazebo/camera/markers (the simulated camera), simulation
time, the camera pose of aruco_detection/config/cameras_sim.yaml; the filter itself and its settings are the same: nothing of the
simulation's ground truth goes in.

It reads  /real/camera/markers  (make aruco),  /droneK/magisros/imu/data and /attitude (make drones) and, with tof:=true,
/droneK/magisros/tof. It publishes /ekf2/droneK/odom (only while tracking) and drone_odom_publisher turns that into
/droneK/odom, which the controller reads. Everything specific to the real run is in config/real.yaml; arguments left empty use it.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _cameras_file(path, share_aruco):
    """The camera pose file: relative paths are relative to the repository (MAGIS_WS). Missing = the nominal one, with a warning."""
    path = os.path.expanduser(path)
    if not os.path.isabs(path):
        path = os.path.join(os.environ.get("MAGIS_WS", os.getcwd()), path)
    if os.path.isfile(path):
        return path, True
    return os.path.join(share_aruco, "cameras_real.yaml"), False


def _nodes(context):
    share = get_package_share_directory("ekf_fusion")
    share_cfg = os.path.join(get_package_share_directory("magis_config"), "localization", "ekf_fusion")   # the YAMLs of this package
    path = os.path.expanduser(LC("config").perform(context)) or os.path.join(share_cfg, "real.yaml")
    with open(path) as f:
        cfg = (yaml.safe_load(f) or {}).get("ekf_fusion_real")
    if not cfg or any(k not in cfg for k in ("tof", "cameras_file", "odom_input_topic")):
        raise RuntimeError("%s: `ekf_fusion_real` needs tof, cameras_file and odom_input_topic" % path)

    drones = [int(d) for d in LC("drones").perform(context).split(",") if d.strip()]
    if not drones:
        raise RuntimeError("drones must list the drone numbers, e.g. drones:=1,2")
    tof = (LC("tof").perform(context) or str(cfg["tof"])).lower()
    if tof not in ("true", "false"):
        raise RuntimeError("tof must be true or false (got '%s')" % tof)
    cameras, found = _cameras_file(LC("cameras_file").perform(context) or str(cfg["cameras_file"]),
                                   os.path.join(get_package_share_directory("magis_config"), "localization", "aruco_detection"))
    imu_rate = LC("imu_rate").perform(context)
    env = LC("env").perform(context)
    if env not in ("real", "gazebo", "replay"):
        raise RuntimeError("env must be real, gazebo or replay (got '%s')" % env)
    gz = env == "gazebo"
    sim = env in ("gazebo", "replay")             # replay: real topics and files, but the clock comes from the bag (--clock)
    if gz:
        cameras, found = os.path.join(get_package_share_directory("magis_config"), "localization", "aruco_detection", "cameras_sim.yaml"), True

    print("[ekf_fusion] env %s, drones %s, tof %s, imu_rate %s, camera pose %s%s" % (
        env, drones, tof, imu_rate or "(from the YAML)", cameras, "" if found else "   <-- NOMINAL, not calibrated"))
    if tof == "true":
        print("[ekf_fusion] tof:=true needs /drone<K>/magisros/tof (sensor_msgs/Range); if nothing publishes it the filter runs without it")
    if not found:
        print("[ekf_fusion] WARNING: %s not found: the odometry is not in the room frame (run localization/calibration/locate_roof_camera.py)"
              % cfg["cameras_file"])

    ekf2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "ekf2.launch.py")),
        launch_arguments={"drones": ",".join(str(d) for d in drones), "modes": "px4", "use_sim_time": "true" if sim else "false",
                          "imu_rate": imu_rate, "cameras_file": cameras, "tof": tof, "override": LC("override").perform(context),
                          "marker_size": LC("marker_size").perform(context),
                          "profile": os.path.join(share_cfg, "profile_gazebo.yaml" if gz else "profile_real.yaml")}.items())
    odom = Node(package="magisros", executable="drone_odom_publisher", name="drone_odom_publisher", output="screen",
                parameters=[{"drones": ["drone%d" % d for d in drones], "source": "odom",
                             "input_topic": str(cfg["odom_input_topic"]), "use_sim_time": sim}])
    return [ekf2, odom]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("env", default_value="real", description="real (hardware, /real/camera), gazebo (simulation, /gazebo/camera) or replay (a bag, real topics, simulation time)"),
        DeclareLaunchArgument("marker_size", default_value="", description="printed marker side [m] (make ekf_fusion passes MARKER_CM); empty: node.yaml"),
        DeclareLaunchArgument("override", default_value="", description="a last YAML of ekf settings layered over everything (make replay SET=...)"),
        DeclareLaunchArgument("config", default_value="", description="config/real.yaml (default: the installed one)"),
        DeclareLaunchArgument("drones", default_value="1", description="drone numbers, comma separated (make ekf_fusion follows make drones)"),
        DeclareLaunchArgument("tof", default_value="", description="true | false (default: tof of the config)"),
        DeclareLaunchArgument("imu_rate", default_value="", description="Hz, the SAME as magisros imu_rate (make drones)"),
        DeclareLaunchArgument("cameras_file", default_value="", description="camera pose file (default: cameras_file of the config)"),
        OpaqueFunction(function=_nodes),
    ])
