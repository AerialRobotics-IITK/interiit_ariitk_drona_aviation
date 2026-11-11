"""N real Pluto / MagisV2 drones over MSP + mocap: the same ROS interface as sim.launch.py.

  ros2 launch magis_bringup real.launch.py                                     # one Pluto, its own WiFi AP
  ros2 launch magis_bringup real.launch.py fcu_urls:=tcp://192.168.1.101:23,tcp://192.168.1.102:23
  ros2 launch magis_bringup real.launch.py fcu_urls:=serial:///dev/ttyUSB0:115200 mocap:=false

Drone k (1-based, in the order of fcu_urls) is /drone<k>:
  magisros in /drone<k> on fcu_urls[k-1]      -> /drone<k>/magisros/state, cmd/takeoff, ...
  magis_mocap (source `mocap_source`)         -> /drone<k>/odom, /drone<k>/pose, TF world -> drone<k>/base_link
Name the mocap rigid bodies drone1, drone2, ... (or set mocap_topic) with x forward,
y left, z up, origin at the drone centre, and the mocap world frame ENU (z up).

cameras:=true also starts the two C920x cameras (magis_aruco aruco_cameras.launch.py: /camK/image_raw/compressed,
/camK/camera_info). The ArUco detection + EKF is a separate process (make aruco) that publishes /droneK/odom_in;
use  mocap_source:=odom  to feed it to the drones as /droneK/odom.

For more than one Pluto put them in WiFi station mode on one router (each gets its own
IP; MSP is on TCP port 23). A single Pluto in AP mode is tcp://192.168.4.1:23.
"""
import os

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
    actions = []
    for k, url in enumerate(urls, start=1):
        name = "drone%d" % k
        actions.append(Node(package="magisros", executable="magisros_node", name="magisros", namespace=name,
                            output="screen", parameters=[dict(extra, fcu_url=url)]))
        print("[magis_bringup] %s: %s" % (name, url))
    if LC("mocap").perform(context).lower() == "true":
        params = {"count": len(urls), "source": LC("mocap_source").perform(context)}
        topic = LC("mocap_topic").perform(context)
        if topic:
            params["input_topic"] = topic
        actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                            parameters=[params]))
    if LC("cameras").perform(context).lower() == "true":
        share = get_package_share_directory("magis_aruco")
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "aruco_cameras.launch.py")),
            launch_arguments={"cam1_device": LC("cam1_device").perform(context),
                              "cam2_device": LC("cam2_device").perform(context),
                              "strict": LC("cam_strict").perform(context),
                              "width": LC("cam_width").perform(context),
                              "height": LC("cam_height").perform(context),
                              "fps": LC("cam_fps").perform(context)}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_urls", default_value="tcp://192.168.4.1:23",
                              description="comma separated: tcp://host:port or serial:///dev/ttyUSB0:115200"),
        DeclareLaunchArgument("mocap", default_value="true"),
        DeclareLaunchArgument("plugins", default_value="", description="magisros plugins, comma separated (empty = default set, without pluto_compat: add it to use drone_command)"),
        DeclareLaunchArgument("mocap_source", default_value="pose", description="pose (PoseStamped) or odom"),
        DeclareLaunchArgument("mocap_topic", default_value="",
                              description="input template, default /vrpn_mocap/{name}/pose"),
        DeclareLaunchArgument("cameras", default_value="false", description="also start the two C920x cameras (magis_aruco)"),
        DeclareLaunchArgument("cam1_device", default_value="/dev/cam1"),
        DeclareLaunchArgument("cam2_device", default_value="none", description="none = one camera only (the final setup)"),
        DeclareLaunchArgument("cam_strict", default_value="true", description="cameras: refuse a wrong mode / UVC control"),
        DeclareLaunchArgument("cam_width", default_value="1920"),
        DeclareLaunchArgument("cam_height", default_value="1080"),
        DeclareLaunchArgument("cam_fps", default_value="30"),
        OpaqueFunction(function=_drones),
    ])
