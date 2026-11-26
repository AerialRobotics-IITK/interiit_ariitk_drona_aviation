"""N real Pluto / MagisV2 drones over MSP + mocap: the same ROS interface as sim.launch.py.

  ros2 launch magis_bringup real.launch.py                                     # one Pluto, its own WiFi AP
  ros2 launch magis_bringup real.launch.py fcu_urls:=tcp://192.168.1.101:23,tcp://192.168.1.102:23
  ros2 launch magis_bringup real.launch.py fcu_urls:=serial:///dev/ttyUSB0:115200 mocap:=false

Drone numbers: the k-th url of fcu_urls is drone drone_ids[k-1], where drone_ids are the ArUco ids of the markers on the drones
(default 1, 2, ... in url order). Drone k is /drone<k>:
  magisros in /drone<k> on its url      -> /drone<k>/magisros/state, cmd/takeoff, ...
  drone_odom_publisher (source `mocap_source`)         -> /drone<k>/odom, /drone<k>/pose, TF world -> drone<k>/base_link
Name the mocap rigid bodies drone1, drone2, ... (or set mocap_topic) with x forward,
y left, z up, origin at the drone centre, and the mocap world frame ENU (z up).

The camera is NOT started here: the camera driver (make camera, package camera_driver: /real/camera/image_raw/compressed) and the
ArUco detector (make aruco: /real/camera/markers) are their own commands, and ekf_fusion (mode px4) makes
/ekf2/droneK/odom from the markers (make ekf_fusion also starts the odometry publisher: /droneK/odom). The camera test is five
commands: make camera, make aruco, make drones, make ekf_fusion, the controller.

Lab mocap (make mocap, topics /real/mocap/<body>/odom) as the drones' odometry, everything from config/real.yaml:
  ros2 launch magis_bringup real.launch.py mode:=mocap config:=src/magis_bringup/config/real.yaml     (make drones)
mode:=camera (make drones): only magisros per drone, with the IMU and attitude poll rates of `camera` in the config; no
/droneK/odom here: make ekf_fusion makes it from the camera markers. mode:=mocap reads `mocap.drone_odom` of the config (source pose_velocity: pose_topic and velocity_topic with {name} = drone1,
drone2, ...; both in the inertial frame; or source odom with input_topic) Without a mode the arguments mocap_source / mocap_topic below are used. The receiver's body_names must name the
drone bodies drone1, drone2, ... and only those are read: the camera and aruco_marker bodies stay untouched.

For more than one Pluto put them in WiFi station mode on one router (each gets its own
IP; MSP is on TCP port 23). A single Pluto in AP mode is tcp://192.168.4.1:23.
"""
import yaml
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
    mocap_on = LC("mocap").perform(context).lower() == "true"
    mocap_source = LC("mocap_source").perform(context)
    mocap_topic = LC("mocap_topic").perform(context)
    mocap_velocity, mocap_velocity_timeout = "", 0.2
    mode = LC("mode").perform(context)
    if mode == "camera":
        # the camera test, phase 3: connect the drones (magisros) and nothing else; the odometry comes from ekf_fusion
        path = LC("config").perform(context)
        if not path:
            raise RuntimeError("mode:=camera needs config:=<path to config/real.yaml>")
        with open(path) as handle:
            cam = (yaml.safe_load(handle) or {}).get("camera") or {}
        missing = [k for k in ("imu_rate", "attitude_rate") if k not in cam]
        if missing:
            raise RuntimeError("%s: `camera` needs %s" % (path, ", ".join(missing)))
        extra.update(imu_rate=float(cam["imu_rate"]), attitude_rate=float(cam["attitude_rate"]))
        mocap_on = False
        print("[magis_bringup] mode camera: magisros only (imu %.0f Hz, attitude %.0f Hz): /droneK/magisros/..., no /droneK/odom here "
              "(config %s)" % (extra["imu_rate"], extra["attitude_rate"], path))
    elif mode:
        if mode != "mocap":
            raise RuntimeError("mode must be mocap or camera (or empty), got '%s'" % mode)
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
        mocap_on = True
        print("[magis_bringup] mode mocap: %s %s%s -> /droneK/odom (config %s)" % (
            mocap_source, mocap_topic, " + " + mocap_velocity if mocap_velocity else "", path))
    ids = [int(v) for v in LC("drone_ids").perform(context).split(",") if v.strip()] or list(range(1, len(urls) + 1))
    if len(ids) != len(urls) or len(set(ids)) != len(ids):
        raise RuntimeError("drone_ids must list one unique ArUco id per fcu url (urls %d, ids %s)" % (len(urls), ids))
    actions = []
    for k, url in zip(ids, urls):
        name = "drone%d" % k
        actions.append(Node(package="magisros", executable="magisros_node", name="magisros", namespace=name,
                            output="screen", parameters=[dict(extra, fcu_url=url)]))
        print("[magis_bringup] %s: %s" % (name, url))
    if mocap_on:
        params = {"drones": ["drone%d" % k for k in ids], "source": mocap_source}
        if mocap_topic:
            params["input_topic"] = mocap_topic
        if mocap_velocity:
            params["velocity_topic"] = mocap_velocity
            params["velocity_timeout"] = mocap_velocity_timeout
        actions.append(Node(package="magisros", executable="drone_odom_publisher", name="drone_odom_publisher", output="screen",
                            parameters=[params]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_urls", default_value="tcp://192.168.4.1:23",
                              description="comma separated: tcp://host:port or serial:///dev/ttyUSB0:115200"),
        DeclareLaunchArgument("drone_ids", default_value="",
                              description="ArUco ids = drone numbers, one per fcu url, comma separated (empty: 1, 2, ... in url order)"),
        DeclareLaunchArgument("mode", default_value="",
                              description="mocap = fly on the lab mocap, options from `config` (make drones); empty = the arguments below"),
        DeclareLaunchArgument("config", default_value="", description="config/real.yaml (needed by mode)"),
        DeclareLaunchArgument("mocap", default_value="true"),
        DeclareLaunchArgument("plugins", default_value="", description="magisros plugins, comma separated (empty = default set, without pluto_compat: add it to use drone_command)"),
        DeclareLaunchArgument("mocap_source", default_value="pose", description="pose (PoseStamped) or odom"),
        DeclareLaunchArgument("mocap_topic", default_value="",
                              description="input template, default /vrpn_mocap/{name}/pose"),
        OpaqueFunction(function=_drones),
    ])
