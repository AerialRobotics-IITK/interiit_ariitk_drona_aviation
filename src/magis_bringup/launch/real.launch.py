"""N real Pluto / MagisV2 drones over MSP + mocap: the same ROS interface as sim.launch.py.

  ros2 launch magis_bringup real.launch.py                                     # one Pluto, its own WiFi AP
  ros2 launch magis_bringup real.launch.py fcu_urls:=tcp://192.168.1.101:23,tcp://192.168.1.102:23
  ros2 launch magis_bringup real.launch.py fcu_urls:=serial:///dev/ttyUSB0:115200 mocap:=false

Drone k (1-based, in the order of fcu_urls) is /drone<k>:
  magisros in /drone<k> on fcu_urls[k-1]      -> /drone<k>/magisros/state, cmd/takeoff, ...
  drone_odom_publisher (source `mocap_source`)         -> /drone<k>/odom, /drone<k>/pose, TF world -> drone<k>/base_link
Name the mocap rigid bodies drone1, drone2, ... (or set mocap_topic) with x forward,
y left, z up, origin at the drone centre, and the mocap world frame ENU (z up).

cameras:=true also starts the C920x camera (magis_aruco aruco_cameras.launch.py: /real/camera/image_raw/compressed,
/real/camera/camera_info). The ArUco detection is a separate process (make aruco: /real/camera/markers ->
magis_fusion, mode px4: /droneK/ekf2/px4/odom); use  mocap_source:=odom  to feed that to the drones as /droneK/odom.

Lab mocap (make mocap, topics /real/mocap/<body>/odom) as the drones' odometry, everything from config/real.yaml:
  ros2 launch magis_bringup real.launch.py mode:=mocap config:=src/magis_bringup/config/real.yaml     (make real mocap)
mode:=mocap reads `mocap.drone_odom` of the config (source pose_velocity: pose_topic and velocity_topic with {name} = drone1,
drone2, ...; both in the inertial frame; or source odom with input_topic) and starts no cameras. Without a mode the arguments mocap_source / mocap_topic below are used. The receiver's body_names must name the
drone bodies drone1, drone2, ... and only those are read: the camera and aruco_marker bodies stay untouched.

For more than one Pluto put them in WiFi station mode on one router (each gets its own
IP; MSP is on TCP port 23). A single Pluto in AP mode is tcp://192.168.4.1:23.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def _drones(context):
    from launch.substitutions import LaunchConfiguration as LC
    urls = [u.strip() for u in LC("fcu_urls").perform(context).split(",") if u.strip()]
    if not 1 <= len(urls) <= 10:
        raise RuntimeError("fcu_urls must list 1..10 drones (got %d)" % len(urls))
    plugins = [p.strip() for p in LC("plugins").perform(context).split(",") if p.strip()]
    extra = {"plugin_allowlist": plugins} if plugins else {}
    mocap_on = LC("mocap").perform(context).lower() == "true"
    mocap_source = LC("mocap_source").perform(context)
    mocap_topic = LC("mocap_topic").perform(context)
    mocap_velocity, mocap_velocity_timeout = "", 0.2
    cameras_on = LC("cameras").perform(context).lower() == "true"
    mode = LC("mode").perform(context)
    if mode:
        if mode != "mocap":
            raise RuntimeError("mode must be mocap (or empty), got '%s'" % mode)
        path = LC("config").perform(context)
        if not path:
            raise RuntimeError("mode:=mocap needs config:=<path to config/real.yaml>")
        with open(path) as handle:
            cfg = ((yaml.safe_load(handle) or {}).get("mocap") or {}).get("drone_odom")
        if not cfg or "source" not in cfg:
            raise RuntimeError("%s: mocap.drone_odom needs `source`" % path)
        mocap_source = str(cfg["source"])
        keys = ("pose_topic", "velocity_topic") if mocap_source == "pose_velocity" else ("input_topic",)
        missing = [k for k in keys if k not in cfg]
        if missing:
            raise RuntimeError("%s: mocap.drone_odom with source %s needs %s" % (path, mocap_source, ", ".join(missing)))
        if mocap_source == "pose_velocity":
            mocap_topic = str(cfg["pose_topic"])
            mocap_velocity = str(cfg["velocity_topic"])
            mocap_velocity_timeout = float(cfg.get("velocity_timeout", 0.2))
        else:
            mocap_topic = str(cfg["input_topic"])
        mocap_on, cameras_on = True, False
        print("[magis_bringup] mode mocap: %s %s%s -> /droneK/odom (config %s)" % (
            mocap_source, mocap_topic, " + " + mocap_velocity if mocap_velocity else "", path))
    actions = []
    for k, url in enumerate(urls, start=1):
        name = "drone%d" % k
        actions.append(Node(package="magisros", executable="magisros_node", name="magisros", namespace=name,
                            output="screen", parameters=[dict(extra, fcu_url=url)]))
        print("[magis_bringup] %s: %s" % (name, url))
    if mocap_on:
        params = {"count": len(urls), "source": mocap_source}
        if mocap_topic:
            params["input_topic"] = mocap_topic
        if mocap_velocity:
            params["velocity_topic"] = mocap_velocity
            params["velocity_timeout"] = mocap_velocity_timeout
        actions.append(Node(package="magisros", executable="drone_odom_publisher", name="drone_odom_publisher", output="screen",
                            parameters=[params]))
    if cameras_on:
        share = get_package_share_directory("magis_aruco")
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "aruco_cameras.launch.py")),
            launch_arguments={"cam1_device": LC("cam1_device").perform(context),
                              "cam2_device": LC("cam2_device").perform(context),
                              "browser_port": LC("browser_port").perform(context),
                              "strict": LC("cam_strict").perform(context),
                              "width": LC("cam_width").perform(context),
                              "height": LC("cam_height").perform(context),
                              "fps": LC("cam_fps").perform(context)}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_urls", default_value="tcp://192.168.4.1:23",
                              description="comma separated: tcp://host:port or serial:///dev/ttyUSB0:115200"),
        DeclareLaunchArgument("mode", default_value="",
                              description="mocap = fly on the lab mocap, options from `config` (make real mocap); empty = the arguments below"),
        DeclareLaunchArgument("config", default_value="", description="config/real.yaml (needed by mode)"),
        DeclareLaunchArgument("mocap", default_value="true"),
        DeclareLaunchArgument("plugins", default_value="", description="magisros plugins, comma separated (empty = default set, without pluto_compat: add it to use drone_command)"),
        DeclareLaunchArgument("mocap_source", default_value="pose", description="pose (PoseStamped) or odom"),
        DeclareLaunchArgument("mocap_topic", default_value="",
                              description="input template, default /vrpn_mocap/{name}/pose"),
        DeclareLaunchArgument("cameras", default_value="false", description="also start the two C920x cameras (magis_aruco)"),
        DeclareLaunchArgument("cam1_device", default_value="/dev/cam1", description="/dev/videoN, or browser (webcam through a web page)"),
        DeclareLaunchArgument("browser_port", default_value="8080", description="cam1 = browser: the page port"),
        DeclareLaunchArgument("cam2_device", default_value="none", description="none = one camera only (the final setup)"),
        DeclareLaunchArgument("cam_strict", default_value="true", description="cameras: refuse a wrong mode / UVC control"),
        DeclareLaunchArgument("cam_width", default_value="1920"),
        DeclareLaunchArgument("cam_height", default_value="1080"),
        DeclareLaunchArgument("cam_fps", default_value="30"),
        OpaqueFunction(function=_drones),
    ])
