"""Gazebo Classic + N x (MagisV2 SITL + magisros).

  ros2 launch magis_bringup sim.launch.py count:=4
  ros2 launch magis_bringup sim.launch.py count:=1 gui:=false

  ros2 launch magis_bringup sim.launch.py count:=10 world:=magis_empty

Drone i (0-based) is /drone<i+1>:
  model drone<i+1> on a grid centred on the world origin (ceil(sqrt(N)) columns,
  `spacing` apart), MagisPlugin on udp 9002+10i
  magis_sitl -I i (MSP tcp 5761+10i), eeprom in <run_dir>/I<i>/
  magisros in namespace /drone<i+1>  (/drone<i+1>/magisros/state, cmd/arming, ...)
  magis_mocap (source gazebo): /drone<i+1>/odom, /drone<i+1>/pose, TF world -> drone<i+1>/base_link
<run_dir>/swarm.yaml lists every drone's spawn position and ports.

With cameras:=true (make sim_aruco) the same simulation also gets two C920x Gazebo cameras on the ceiling of the
3 x 3 x 3 m aruco_room, an ArUco marker on every drone, and the magis_aruco detection + EKF
(/droneK/odom_in). odom_source:=aruco (default with cameras) then feeds the drones' /droneK/odom from the
cameras; odom_source:=gazebo keeps the Gazebo ground truth as /droneK/odom and runs the cameras in
shadow. aruco_eval compares /droneK/odom_in with /droneK/gz/odom either way.

  ros2 launch magis_bringup sim.launch.py count:=2 cameras:=true
  ros2 launch magis_bringup sim.launch.py count:=1 cameras:=true odom_source:=gazebo

State estimation (what /droneK/odom comes from, which magis_fusion ekf2 filters run, IMU poll rate, simulated ToF,
recording) is set in config/estimation.yaml; a launch argument of the same name overrides it for one run:
  ros2 launch magis_bringup sim.launch.py count:=4 cameras:=true odom_source:=ekf2_px4 ekf2_modes:=px4,cascade
"""
import importlib.util
import math
import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _true(name, context):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes", "on")


def _cameras(context, run_dir, count):
    """Gazebo C920x cameras + magis_aruco detection / EKF / evaluation. Returns launch actions."""
    import xacro
    from magis_aruco.geometry import gazebo_camera_rpy, load_cameras
    share = get_package_share_directory("magis_aruco")
    cfg = os.path.join(share, "config", "cameras_sim.yaml")      # the one camera, flat on the roof centre
    with open(cfg) as f:
        doc = yaml.safe_load(f)
    cfg_run = os.path.join(run_dir, "cameras_sim.yaml")
    with open(cfg_run, "w") as f:
        yaml.safe_dump(doc, f, sort_keys=False)
    cams = load_cameras(cfg_run)["cameras"]
    xacro_file = os.path.join(get_package_share_directory("magis_gazebo"), "models", "c920_camera", "model.sdf.xacro")
    actions = []
    for c in cams:
        name = c["name"]
        sdf = xacro.process_file(xacro_file, mappings={
            "name": name, "width": str(c["width"]), "height": str(c["height"]),
            "fps": LaunchConfiguration("cam_fps").perform(context),
            "hfov": str(2 * math.atan(c["width"] / 2.0 / c["K"][0, 0]))}).toxml()
        path = os.path.join(run_dir, name + ".sdf")
        with open(path, "w") as f:
            f.write(sdf)
        x, y, z = c["position"]
        roll, pitch, yaw = gazebo_camera_rpy(c["R_wc"])
        print("[magis_bringup] %s (roof): (%.2f, %.2f, %.2f), rpy (%.1f, %.1f, %.1f) deg" % (
            name, x, y, z, math.degrees(roll), math.degrees(pitch), math.degrees(yaw)))
        actions.append(Node(package="gazebo_ros", executable="spawn_entity.py", name="spawn_" + name, output="log",
                            arguments=["-entity", name, "-file", path, "-timeout", "120", "-x", str(x), "-y", str(y),
                                       "-z", str(z), "-R", str(roll), "-P", str(pitch), "-Y", str(yaw)]))
    aruco_launch = os.path.join(share, "launch", "aruco_detect.launch.py")
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(aruco_launch), launch_arguments={
        "mode": "sim", "drones": ",".join(str(i + 1) for i in range(count)), "cameras_file": cfg_run,
        "marker_size": LaunchConfiguration("marker_size").perform(context),
        "dictionary": "CUSTOM_3X3" if LaunchConfiguration("marker_dict").perform(context) == "3x3" else "DICT_4X4_50",
        "inject_latency_s": LaunchConfiguration("inject_latency_s").perform(context),
        "inject_sigma_px": LaunchConfiguration("inject_sigma_px").perform(context),
        "corner_grow_px": LaunchConfiguration("corner_grow_px").perform(context),
        "corner_bias": LaunchConfiguration("corner_bias").perform(context),
        "r_px_x": LaunchConfiguration("r_px_x").perform(context)}.items()))
    if _true("aruco_eval", context):
        actions.append(Node(package="magis_aruco", executable="aruco_eval_node", name="aruco_eval", output="screen",
                            parameters=[{"use_sim_time": True, "drones": list(range(1, count + 1)),
                                         "report_period": 10.0}]))
    return actions



def _spawn_with_retry(name, sdf_path, x, y, tries=4):
    """spawn_entity.py for one drone; if it exits with an error (the /spawn_entity service was not found in time, which
    happens now and then with UDP discovery) start it again, up to `tries` times."""
    spawner = Node(package="gazebo_ros", executable="spawn_entity.py", name="spawn_" + name, output="log",
                   arguments=["-entity", name, "-file", sdf_path, "-timeout", "120",
                              "-x", str(x), "-y", str(y), "-z", "0.02"])

    def on_exit(event, ctx):
        if not event.returncode:
            return []
        if tries <= 1:
            return [LogInfo(msg="[magis_bringup] ERROR: spawning %s failed (exit %s); this drone is missing" % (
                name, event.returncode))]
        return [LogInfo(msg="[magis_bringup] spawning %s failed (exit %s): retrying" % (name, event.returncode))] + \
            _spawn_with_retry(name, sdf_path, x, y, tries - 1)
    return [spawner, RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_exit))]


ODOM_SOURCES = {          # odom_source -> (magis_mocap source, its input_topic or None, needs cameras)
    "gazebo": ("gazebo", None, False),
    "aruco": ("odom", "/{name}/odom_in", True),
    "ekf2_px4": ("odom", "/{name}/ekf2/px4/odom", True),
    "ekf2_cascade": ("odom", "/{name}/ekf2/cascade/odom", True),
    "ekf2_gazebo": ("odom", "/{name}/ekf2/gazebo/odom", False),
}
ESTIMATION_KEYS = ("odom_source", "ekf2_modes", "imu_rate", "attitude_rate", "tof_sim", "ekf2_profile", "faults",
                   "record")


def _estimation(context, cameras):
    """config/estimation.yaml (or estimation:=<file>), every key required, overridden by non-empty launch args."""
    path = LaunchConfiguration("estimation").perform(context) or os.path.join(
        get_package_share_directory("magis_bringup"), "config", "estimation.yaml")
    with open(os.path.expanduser(path)) as f:
        est = yaml.safe_load(f) or {}
    missing = [k for k in ESTIMATION_KEYS if k not in est]
    unknown = [k for k in est if k not in ESTIMATION_KEYS]
    if missing or unknown:
        raise RuntimeError("%s: missing keys %s, unknown keys %s" % (path, missing, unknown))
    for k in ESTIMATION_KEYS:
        v = LaunchConfiguration(k).perform(context)
        if v != "":
            est[k] = [m for m in v.split(",") if m.strip()] if k == "ekf2_modes" else v
    if est["odom_source"] == "auto":
        est["odom_source"] = "aruco" if cameras else "gazebo"
    if est["odom_source"] not in ODOM_SOURCES:
        raise RuntimeError("odom_source must be one of %s (got '%s')" % (", ".join(ODOM_SOURCES), est["odom_source"]))
    if ODOM_SOURCES[est["odom_source"]][2] and not cameras:
        raise RuntimeError("odom_source:=%s needs cameras:=true" % est["odom_source"])
    modes = [str(m).strip() for m in (est["ekf2_modes"] or [])]
    if est["odom_source"].startswith("ekf2_") and est["odom_source"][5:] not in modes:
        modes.append(est["odom_source"][5:])
    if not cameras:
        modes = [m for m in modes if m == "gazebo"]          # px4 / cascade need the camera pipeline
    est["ekf2_modes"] = modes
    est["imu_rate"] = float(est["imu_rate"])
    est["attitude_rate"] = float(est["attitude_rate"])
    est["tof_sim"] = str(est["tof_sim"]).lower() in ("1", "true", "yes", "on")
    print("[magis_bringup] estimation (%s): /droneK/odom from %s, ekf2 filters %s, IMU %.0f Hz, ToF sim %s%s" % (
        path, est["odom_source"], modes or "off", est["imu_rate"], est["tof_sim"],
        ", recording " + est["record"] if est["record"] else ""))
    return est


def _drones(context):
    count = int(LaunchConfiguration("count").perform(context))
    spacing = float(LaunchConfiguration("spacing").perform(context))
    run_dir = os.path.expanduser(LaunchConfiguration("run_dir").perform(context))
    sitl_bin = LaunchConfiguration("sitl_bin").perform(context)
    with_ros = LaunchConfiguration("magisros").perform(context).lower() == "true"
    plugins = [p.strip() for p in LaunchConfiguration("plugins").perform(context).split(",") if p.strip()]
    drift = LaunchConfiguration("drift").perform(context).lower() in ("1", "true", "yes", "on")
    magisros_params = {"plugin_allowlist": plugins} if plugins else {}

    model = LaunchConfiguration("model").perform(context)
    hw_file = LaunchConfiguration("hardware").perform(context) or None
    render = _render_module().render
    cameras = _true("cameras", context)
    est = _estimation(context, cameras)
    odom_source = est["odom_source"]
    magisros_params = dict(magisros_params, imu_rate=est["imu_rate"], attitude_rate=est["attitude_rate"])
    aruco = {"enabled": True, "size": float(LaunchConfiguration("marker_size").perform(context))} if cameras else None
    if aruco:
        aruco["dict"] = LaunchConfiguration("marker_dict").perform(context)
    if aruco and LaunchConfiguration("marker_yaw").perform(context):
        aruco["yaw"] = float(LaunchConfiguration("marker_yaw").perform(context))      # else hardware.yaml
    print("[magis_bringup] model: %s, hardware profile: %s" % (model, hw_file or "<model>/hardware.yaml"))

    if not os.path.isfile(sitl_bin):
        raise RuntimeError("magis_sitl not found at '%s' (run: make build)" % sitl_bin)
    max_count = int(LaunchConfiguration("max_count").perform(context))
    if not 1 <= count <= max_count:
        raise RuntimeError("count must be 1..%d (got %d); tested range is 1-10, raise max_count to go beyond"
                           % (max_count, count))

    cx, cy = [float(v) for v in LaunchConfiguration("spawn_center").perform(context).split(",")]
    actions = []
    manifest = {"world_frame": "world", "count": count, "spacing": spacing, "drift": drift,
                "cameras": cameras, "odom_source": odom_source, "drones": []}
    for i, (x, y) in enumerate((round(gx + cx, 3), round(gy + cy, 3)) for gx, gy in grid(count, spacing)):
        name = "drone%d" % (i + 1)
        inst_dir = os.path.join(run_dir, "I%d" % i)
        os.makedirs(inst_dir, exist_ok=True)
        sdf, hw = render(model, i, name, hw_file, drift, aruco)
        hw_drift = hw["drift_enabled"]
        if hw_drift:
            d = hw["drift"]
            print("[magis_bringup] %s drift: accel bias %s m/s2, gyro bias %s rad/s, thrust scale %s, wind %s m/s" % (
                name, d["imu"]["accel_bias"], d["imu"]["gyro_bias"], d["motors"]["thrust_scale"], d["wind"]["mean"]))
        sdf_path = os.path.join(inst_dir, name + ".sdf")
        with open(sdf_path, "w") as f:
            f.write(sdf)

        # Gazebo spawns one model at a time (and pauses physics for each): stagger the
        # spawners and give them a long timeout, or the last ones of a big swarm can give up
        # waiting for /spawn_entity.
        actions.append(TimerAction(period=0.5 * i, actions=_spawn_with_retry(name, sdf_path, x, y)))
        actions.append(ExecuteProcess(
            cmd=[sitl_bin, "-I", str(i), "--sim", "json", "--status", "0",
                 "--eeprom", os.path.join(inst_dir, "eeprom.bin")],
            cwd=inst_dir, name="sitl_" + name, output="screen"))
        if with_ros:
            actions.append(Node(package="magisros", executable="magisros_node", name="magisros", namespace=name,
                                output="screen",
                                parameters=[dict(magisros_params, fcu_url="tcp://127.0.0.1:%d" % (5761 + 10 * i)), {
                                             "use_sim_time": True}]))
        manifest["drones"].append({"name": name, "instance": i, "spawn": [x, y, 0.0],
                                   "airframe": hw["airframe"], "drift": hw["drift"] if hw_drift else None,
                                   "msp": "tcp://127.0.0.1:%d" % (5761 + 10 * i), "physics_udp": 9002 + 10 * i})
        print("[magis_bringup] %s: spawn (%.1f, %.1f)  MSP tcp://127.0.0.1:%d  physics udp 9002+10*%d" % (
            name, x, y, 5761 + 10 * i, i))
    mocap_source, mocap_input, _ = ODOM_SOURCES[odom_source]
    mocap = {"count": count, "source": mocap_source, "use_sim_time": True}
    if mocap_input:
        mocap["input_topic"] = mocap_input
    actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                        parameters=[mocap]))
    if cameras:
        actions.extend(_cameras(context, run_dir, count))
    if est["ekf2_modes"] or est["record"]:
        launch_args = {"drones": ",".join(str(i + 1) for i in range(count)), "use_sim_time": "true",
                       "modes": ",".join(est["ekf2_modes"]), "imu_rate": str(est["imu_rate"]),
                       "sim_tof": str(est["tof_sim"]).lower(), "profile": est["ekf2_profile"] or "",
                       "faults": est["faults"] or "", "record": est["record"] or "",
                       "cameras_file": os.path.join(run_dir, "cameras_sim.yaml") if cameras else ""}
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("magis_fusion"), "launch", "ekf2.launch.py")),
            launch_arguments=launch_args.items()))
    with open(os.path.join(run_dir, "swarm.yaml"), "w") as f:
        yaml.safe_dump(manifest, f, sort_keys=False)
    # spawn after gzserver is up
    return [TimerAction(period=3.0, actions=actions)]


def _render_module():
    """magis_gazebo's render_model.py (installed as a script): one drone's SDF + hardware profile."""
    path = os.path.join(get_package_prefix("magis_gazebo"), "lib", "magis_gazebo", "render_model.py")
    spec = importlib.util.spec_from_file_location("magis_render_model", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def grid(count, spacing):
    """Spawn positions: ceil(sqrt(N)) columns, centred on the world origin."""
    cols = int(math.ceil(math.sqrt(count)))
    rows = int(math.ceil(count / cols))
    return [(round(((i % cols) - (cols - 1) / 2.0) * spacing, 3), round(((i // cols) - (rows - 1) / 2.0) * spacing, 3))
            for i in range(count)]


def _world(context):
    """world:=<name> (a world in magis_gazebo/worlds) or a path. Default: mocap_arena, aruco_room with cameras."""
    w = LaunchConfiguration("world").perform(context) or ("aruco_room" if _true("cameras", context) else "mocap_arena")
    if os.path.sep not in w:
        w = os.path.join(get_package_share_directory("magis_gazebo"), "worlds",
                         w if w.endswith(".world") else w + ".world")
    if not os.path.isfile(w):
        raise RuntimeError("world not found: %s" % w)
    gazebo_ros = get_package_share_directory("gazebo_ros")
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
                                     launch_arguments={
                                         "world": w, "verbose": "true",
                                         # /clock at 200 Hz instead of 10 (config/gazebo.yaml)
                                         "extra_gazebo_args": "--ros-args --params-file " + os.path.join(
                                             get_package_share_directory("magis_bringup"), "config", "gazebo.yaml"),
                                     }.items())]


def generate_launch_description():
    gazebo_ros = get_package_share_directory("gazebo_ros")
    fw = os.environ.get("MAGIS_FW", os.path.expanduser("~/MagisV2"))
    sitl_default = os.environ.get("MAGIS_SITL_BIN", os.path.join(fw, "Build", "SITL", "magis_sitl"))

    gui = LaunchConfiguration("gui")
    return LaunchDescription([
        DeclareLaunchArgument("count", default_value="1", description="number of drones, 1..max_count"),
        DeclareLaunchArgument("max_count", default_value="10", description="upper limit for count (tested: 10)"),
        DeclareLaunchArgument("spacing", default_value="1.0", description="metres between drones on the grid"),
        DeclareLaunchArgument("spawn_center", default_value="0,0",
                              description="x,y of the centre of the spawn grid in the world frame [m]"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="",
                              description="world name in magis_gazebo/worlds (mocap_arena, magis_empty, aruco_room) or a path; "
                                          "default mocap_arena, aruco_room with cameras:=true"),
        DeclareLaunchArgument("cameras", default_value="false",
                              description="two Gazebo C920x cameras + ArUco markers + magis_aruco (make sim_aruco)"),
        DeclareLaunchArgument("estimation", default_value="",
                              description="state-estimation settings file (default magis_bringup/config/estimation.yaml)"),
        DeclareLaunchArgument("odom_source", default_value="",
                              description="override estimation.yaml: auto | gazebo | aruco | ekf2_px4 | "
                                          "ekf2_cascade | ekf2_gazebo (what /droneK/odom comes from)"),
        DeclareLaunchArgument("ekf2_modes", default_value="",
                              description="override estimation.yaml: magis_fusion filters to run, e.g. px4,cascade"),
        DeclareLaunchArgument("imu_rate", default_value="", description="override estimation.yaml: magisros IMU poll [Hz]"),
        DeclareLaunchArgument("attitude_rate", default_value="", description="override estimation.yaml [Hz]"),
        DeclareLaunchArgument("tof_sim", default_value="", description="override estimation.yaml: true / false"),
        DeclareLaunchArgument("ekf2_profile", default_value="", description="override estimation.yaml: extra ekf2 YAML on top"),
        DeclareLaunchArgument("faults", default_value="", description="override estimation.yaml: fault-injection YAML"),
        DeclareLaunchArgument("record", default_value="", description="override estimation.yaml: CSV recording folder"),
        DeclareLaunchArgument("marker_size", default_value="0.05", description="cameras: marker black-border side [m]"),
        DeclareLaunchArgument("marker_dict", default_value="4x4", description="cameras: marker family, 4x4 (DICT_4X4_50) or 3x3 (custom, bigger cells)"),
        DeclareLaunchArgument("marker_yaw", default_value="", description="cameras: yaw of the marker texture plane [rad] (default hardware.yaml aruco.yaw)"),
        DeclareLaunchArgument("cam_fps", default_value="30", description="cameras: Gazebo camera rate"),
        DeclareLaunchArgument("aruco_eval", default_value="true", description="cameras: compare odom_in with Gazebo truth"),
        DeclareLaunchArgument("corner_grow_px", default_value="", description="cameras: detector corner bias compensation [px] (default: sim value of magis_aruco)"),
        DeclareLaunchArgument("r_px_x", default_value="", description="cameras: EKF corner noise [px] (default: sim value of magis_aruco)"),
        DeclareLaunchArgument("corner_bias", default_value="", description="cameras: true / false = EKF estimates the residual corner bias (default: ekf.yaml)"),
        DeclareLaunchArgument("inject_latency_s", default_value="0.0", description="cameras: add detection latency [s]"),
        DeclareLaunchArgument("inject_sigma_px", default_value="0.0", description="cameras: add corner pixel noise [px]"),
        DeclareLaunchArgument("run_dir", default_value="~/.magis/sitl"),
        DeclareLaunchArgument("sitl_bin", default_value=sitl_default),
        DeclareLaunchArgument("magisros", default_value="true"),
        DeclareLaunchArgument("model", default_value="magis_x2",
                              description="model folder in magis_gazebo/models (model.sdf.xacro + hardware.yaml)"),
        DeclareLaunchArgument("hardware", default_value="",
                              description="hardware profile YAML (default <model>/hardware.yaml)"),
        DeclareLaunchArgument("drift", default_value="true",
                              description="drift model: sensor bias/noise, motor mismatch, wind (false = ideal drones)"),
        DeclareLaunchArgument("plugins", default_value="",
                              description="magisros plugins, comma separated (empty = default set, without pluto_compat: add it to use drone_command)"),
        OpaqueFunction(function=_world),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzclient.launch.py")),
                                 condition=IfCondition(gui)),
        OpaqueFunction(function=_drones),
    ])
