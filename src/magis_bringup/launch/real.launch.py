"""N real Pluto / MagisV2 drones over MSP + mocap: the same ROS interface as sim.launch.py.

  ros2 launch magis_bringup real.launch.py                                     # one Pluto, its own WiFi AP
  ros2 launch magis_bringup real.launch.py fcu_urls:=tcp://192.168.1.101:23,tcp://192.168.1.102:23
  ros2 launch magis_bringup real.launch.py fcu_urls:=serial:///dev/ttyUSB0:115200 mocap:=false

Drone k (1-based, in the order of fcu_urls) is /drone<k>:
  magisros in /drone<k> on fcu_urls[k-1]      -> /drone<k>/magisros/state, cmd/takeoff, ...
  magis_mocap (source `mocap_source`)         -> /drone<k>/odom, /drone<k>/pose, TF world -> drone<k>/base_link
Name the mocap rigid bodies drone1, drone2, ... (or set mocap_topic) with x forward,
y left, z up, origin at the drone centre, and the mocap world frame ENU (z up).

For more than one Pluto put them in WiFi station mode on one router (each gets its own
IP; MSP is on TCP port 23). A single Pluto in AP mode is tcp://192.168.4.1:23.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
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
        OpaqueFunction(function=_drones),
    ])
