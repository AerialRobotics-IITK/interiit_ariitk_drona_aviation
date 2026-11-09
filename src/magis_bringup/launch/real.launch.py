"""N real Pluto / MagisV2 drones over MSP + mocap: the same ROS interface as sim.launch.py.

  ros2 launch magis_bringup real.launch.py                                     # one Pluto, its own WiFi AP
  ros2 launch magis_bringup real.launch.py fcu_urls:=tcp://192.168.1.101:23,tcp://192.168.1.102:23
  ros2 launch magis_bringup real.launch.py fcu_urls:=serial:///dev/ttyUSB0:115200 mocap:=false

Drone k (1-based, in the order of fcu_urls) is /drone<k>:
  magisros in /drone<k> on fcu_urls[k-1]      -> /drone<k>/magisros/state, cmd/takeoff, ...
  magis_mocap (source `mocap_source`)         -> /drone<k>/odom, /drone<k>/pose, TF world -> drone<k>/base_link
Name the mocap rigid bodies drone1, drone2, ... (or set mocap_topic) with x forward,
y left, z up, origin at the drone centre, and the mocap world frame ENU (z up).

Odometry source (odom_source):
  mocap    (default) /vrpn_mocap/droneK/pose from OptiTrack / Vicon, as above
  apriltag an overhead Intel RealSense D435i on USB + Isaac ROS AprilTag (magis_apriltag): each drone
           carries a tag36h11 tag (id = drone number). The camera hangs `camera_height` metres above the
           world origin looking down (default 4 m); for a calibrated pose put your camera calibration file in ~/.magis/sitl/camera_calibration.yaml (xyz, rpy).
  ros2 launch magis_bringup real.launch.py fcu_urls:=tcp://192.168.1.101:23 odom_source:=apriltag camera_height:=2.5

For more than one Pluto put them in WiFi station mode on one router (each gets its own
IP; MSP is on TCP port 23). A single Pluto in AP mode is tcp://192.168.4.1:23.
"""
from launch import LaunchDescription
import os

from ament_index_python.packages import get_package_share_directory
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
    if LC("odom_source").perform(context).lower() == "apriltag":
        # overhead D435i + Isaac AprilTag -> /droneK/odom (tag_bridge + magis_mocap source:=pose)
        args = {"source": "realsense", "count": str(len(urls)), "camera_height": LC("camera_height").perform(context),
                "camera_xy": LC("camera_xy").perform(context), "camera_yaw": LC("camera_yaw").perform(context), "detector": LC("detector").perform(context), "backends": LC("isaac_backends").perform(context), "resolution": LC("camera_res").perform(context),
                "serial_no": LC("camera_serial").perform(context), "calibration_file": LC("camera_calibration").perform(context),
                "tag_size": LC("tag_size").perform(context)}
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("magis_apriltag"), "launch",
                                                       "apriltag.launch.py")),
            launch_arguments={k: v for k, v in args.items() if v != ""}.items()))
    elif LC("mocap").perform(context).lower() == "true":
        params = {"count": len(urls), "source": LC("mocap_source").perform(context)}
        topic = LC("mocap_topic").perform(context)
        if topic:
            params["input_topic"] = topic
        actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                            parameters=[params]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_urls", default_value="tcp://192.168.4.1:23",
                              description="comma separated: tcp://host:port or serial:///dev/ttyUSB0:115200"),
        DeclareLaunchArgument("mocap", default_value="true", description="odom_source:=mocap only: start the mocap bridge"),
        DeclareLaunchArgument("odom_source", default_value="mocap", description="mocap (vrpn) | apriltag (overhead D435i + Isaac ROS AprilTag)"),
        DeclareLaunchArgument("camera_height", default_value="4.0", description="odom_source:=apriltag: camera height above the world, m"),
        DeclareLaunchArgument("camera_xy", default_value="", description="odom_source:=apriltag: 'x y' of the camera over the world"),
        DeclareLaunchArgument("camera_yaw", default_value="", description="odom_source:=apriltag: rad, turn the camera about the vertical"),
        DeclareLaunchArgument("detector", default_value="isaac", description="odom_source:=apriltag: isaac (Isaac ROS, GPU) | cpu (OpenCV fallback, no GPU)"),
        DeclareLaunchArgument("isaac_backends", default_value="CPU", description="odom_source:=apriltag, detector:=isaac: Isaac AprilTag backend (VPI): CUDA | CPU"),
        DeclareLaunchArgument("camera_res", default_value="1280x720x30", description="odom_source:=apriltag: colour stream WxHxFPS"),
        DeclareLaunchArgument("camera_serial", default_value="", description="odom_source:=apriltag: D435i serial number"),
        DeclareLaunchArgument("camera_calibration", default_value="", description="odom_source:=apriltag: your camera pose calibration file (xyz, rpy; wins over camera_height)"),
        DeclareLaunchArgument("tag_size", default_value="0.12", description="odom_source:=apriltag: edge of the black tag square, m"),
        DeclareLaunchArgument("plugins", default_value="", description="magisros plugins, comma separated (empty = default set, without pluto_compat: add it to use drone_command)"),
        DeclareLaunchArgument("mocap_source", default_value="pose", description="pose (PoseStamped) or odom"),
        DeclareLaunchArgument("mocap_topic", default_value="",
                              description="input template, default /vrpn_mocap/{name}/pose"),
        OpaqueFunction(function=_drones),
    ])
