"""Gazebo Classic simulation, in two parts, started by two terminals (profile gazebo-camera: make camera, make drones).

  ros2 launch magis_bringup sim.launch.py part:=world  [world:=aruco_room gui:=true]     (make camera)
  ros2 launch magis_bringup sim.launch.py part:=drones count:=4                           (make drones)
  ros2 launch magis_bringup sim.launch.py part:=drones ids:=1,3                           (make drones IDS=1,3: drone K = marker K)

part:=world   Gazebo (gzserver, gzclient), the room and the simulated camera: /gazebo/camera/image_raw + /gazebo/camera/camera_info.
part:=drones  N drones placed into the running Gazebo, each with its firmware (magis_sitl) and its magisros, exactly the
              drone side of the real setup (/droneK/magisros/{imu/data,attitude,altitude,state,...} and the ToF /droneK/magisros/tof):
  model drone<i+1> on a grid centred on the world origin (ceil(sqrt(N)) columns, `spacing` apart), an ArUco marker on top,
  MagisPlugin on udp 9002+10i, magis_sitl -I i (MSP tcp 5761+10i), eeprom in <run_dir>/I<i>/, magisros in /drone<i+1>.
<run_dir>/swarm.yaml lists every drone's spawn position and ports.

The odometry /droneK/odom is NOT made here: it comes from the camera (make aruco, make ekf_fusion) as on the real drone. Nothing
in the simulated flight reads the Gazebo ground truth (it is only published with truth:=true, for an offline accuracy check).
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


def _camera(context):
    """The simulated C920x on the roof (config/cameras_sim.yaml): spawned into Gazebo, publishes /gazebo/camera/..."""
    import xacro
    from aruco_detection.geometry import gazebo_camera_rpy, load_cameras
    cfg = os.path.join(get_package_share_directory("aruco_detection"), "config", "cameras_sim.yaml")
    run_dir = os.path.expanduser(LaunchConfiguration("run_dir").perform(context))
    os.makedirs(run_dir, exist_ok=True)
    xacro_file = os.path.join(get_package_share_directory("magis_gazebo"), "models", "c920_camera", "model.sdf.xacro")
    actions = []
    for c in load_cameras(cfg)["cameras"]:
        name = c["name"]
        topic = "camera" if c["index"] == 1 else "camera%d" % c["index"]
        sdf = xacro.process_file(xacro_file, mappings={
            "name": name, "topic": topic, "width": str(c["width"]), "height": str(c["height"]),
            "fps": LaunchConfiguration("cam_fps").perform(context),
            "hfov": str(2 * math.atan(c["width"] / 2.0 / c["K"][0, 0]))}).toxml()
        path = os.path.join(run_dir, name + ".sdf")
        with open(path, "w") as f:
            f.write(sdf)
        x, y, z = c["position"]
        roll, pitch, yaw = gazebo_camera_rpy(c["R_wc"])
        print("[magis_bringup] %s (roof): (%.2f, %.2f, %.2f), rpy (%.1f, %.1f, %.1f) deg -> /gazebo/%s/image_raw" % (
            name, x, y, z, math.degrees(roll), math.degrees(pitch), math.degrees(yaw), topic))
        actions.append(Node(package="gazebo_ros", executable="spawn_entity.py", name="spawn_" + name, output="log",
                            arguments=["-entity", name, "-file", path, "-timeout", "120", "-x", str(x), "-y", str(y),
                                       "-z", str(z), "-R", str(roll), "-P", str(pitch), "-Y", str(yaw)]))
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


def _drones(context):
    count = int(LaunchConfiguration("count").perform(context))
    spacing = float(LaunchConfiguration("spacing").perform(context))
    run_dir = os.path.expanduser(LaunchConfiguration("run_dir").perform(context))
    sitl_bin = LaunchConfiguration("sitl_bin").perform(context)
    with_ros = LaunchConfiguration("magisros").perform(context).lower() == "true"
    plugins = [p.strip() for p in LaunchConfiguration("plugins").perform(context).split(",") if p.strip()]
    drift = LaunchConfiguration("drift").perform(context).lower() in ("1", "true", "yes", "on")
    truth = LaunchConfiguration("truth").perform(context).lower() in ("1", "true", "yes", "on")
    magisros_params = {"imu_rate": float(LaunchConfiguration("imu_rate").perform(context)),
                       "attitude_rate": float(LaunchConfiguration("attitude_rate").perform(context))}
    if plugins:
        magisros_params["plugin_allowlist"] = plugins

    model = LaunchConfiguration("model").perform(context)
    hw_file = LaunchConfiguration("hardware").perform(context) or None
    render = _render_module().render
    aruco = {"enabled": True, "size": float(LaunchConfiguration("marker_size").perform(context)),
             "dict": LaunchConfiguration("marker_dict").perform(context)}
    if LaunchConfiguration("marker_yaw").perform(context):
        aruco["yaw"] = float(LaunchConfiguration("marker_yaw").perform(context))      # else hardware.yaml
    print("[magis_bringup] model: %s, hardware profile: %s, ground truth topic: %s" % (
        model, hw_file or "<model>/hardware.yaml", "ON (offline check only)" if truth else "off"))

    if not os.path.isfile(sitl_bin):
        raise RuntimeError("magis_sitl not found at '%s' (run: make build)" % sitl_bin)
    max_count = int(LaunchConfiguration("max_count").perform(context))
    ids = [int(v) for v in LaunchConfiguration("ids").perform(context).replace(" ", ",").split(",") if v.strip()]
    ids = ids or list(range(1, count + 1))
    if not ids or len(set(ids)) != len(ids) or any(not 1 <= k <= max_count for k in ids):
        raise RuntimeError("drones must be numbers 1..%d, each once (got ids %s, count %d); tested range is 1-10, raise max_count "
                           "to go beyond" % (max_count, ids, count))
    count = len(ids)

    cx, cy = [float(v) for v in LaunchConfiguration("spawn_center").perform(context).split(",")]
    actions = []
    manifest = {"world_frame": "world", "count": count, "spacing": spacing, "drift": drift, "drones": []}
    spots = [(round(gx + cx, 3), round(gy + cy, 3)) for gx, gy in grid(count, spacing)]
    for n, (k, (x, y)) in enumerate(zip(ids, spots)):
        name = "drone%d" % k             # the namespace gives the ArUco marker K (render_model.py)
        i = k - 1                        # SITL instance: the ports follow the drone number
        inst_dir = os.path.join(run_dir, "I%d" % i)
        os.makedirs(inst_dir, exist_ok=True)
        sdf, hw = render(model, i, name, hw_file, drift, aruco, truth)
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
        actions.append(TimerAction(period=0.5 * n, actions=_spawn_with_retry(name, sdf_path, x, y)))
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
    with open(os.path.join(run_dir, "swarm.yaml"), "w") as f:
        yaml.safe_dump(manifest, f, sort_keys=False)
    return [TimerAction(period=1.0, actions=actions)]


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
    """world:=<name> (a world in magis_gazebo/worlds) or a path: gzserver, the camera, optionally the gzclient window."""
    w = LaunchConfiguration("world").perform(context)
    if os.path.sep not in w:
        w = os.path.join(get_package_share_directory("magis_gazebo"), "worlds",
                         w if w.endswith(".world") else w + ".world")
    if not os.path.isfile(w):
        raise RuntimeError("world not found: %s" % w)
    gazebo_ros = get_package_share_directory("gazebo_ros")
    actions = [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
                                        launch_arguments={
                                            "world": w, "verbose": "true",
                                            # /clock at 200 Hz instead of 10 (config/gazebo.yaml)
                                            "extra_gazebo_args": "--ros-args --params-file " + os.path.join(
                                                get_package_share_directory("magis_bringup"), "config", "gazebo.yaml"),
                                        }.items())]
    if LaunchConfiguration("gui").perform(context).lower() in ("1", "true", "yes", "on"):
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, "launch", "gzclient.launch.py"))))
    actions.append(TimerAction(period=3.0, actions=_camera(context)))        # after gzserver is up
    return actions


def _part(context):
    part = LaunchConfiguration("part").perform(context)
    if part == "world":
        return _world(context)
    if part == "drones":
        return _drones(context)
    raise RuntimeError("part must be world or drones (got '%s')" % part)


def generate_launch_description():
    fw = os.environ.get("MAGIS_FW", os.path.expanduser("~/MagisV2"))
    sitl_default = os.environ.get("MAGIS_SITL_BIN", os.path.join(fw, "Build", "SITL", "magis_sitl"))
    D = DeclareLaunchArgument
    return LaunchDescription([
        D("part", default_value="world", description="world (Gazebo + room + camera: make camera) | drones (make drones)"),
        D("world", default_value="aruco_room", description="part world: a world of magis_gazebo/worlds, or a path"),
        D("gui", default_value="true", description="part world: the Gazebo window"),
        D("cam_fps", default_value="30", description="part world: simulated camera rate"),
        D("count", default_value="1", description="part drones: number of drones, 1..max_count"),
        D("max_count", default_value="10", description="upper limit for count and for a drone number (tested: 10)"),
        D("ids", default_value="", description="part drones: the drone numbers, e.g. 1,3 (empty: 1..count)"),
        D("spacing", default_value="0.4", description="part drones: metres between drones on the grid"),
        D("spawn_center", default_value="0,0", description="part drones: x,y of the centre of the spawn grid [m]"),
        D("imu_rate", default_value="100", description="part drones: magisros IMU poll [Hz]"),
        D("attitude_rate", default_value="25", description="part drones: magisros attitude poll [Hz]"),
        D("marker_size", default_value="0.06", description="marker black-border side [m]"),
        D("marker_dict", default_value="3x3", description="marker family, 3x3 (custom) or 4x4"),
        D("marker_yaw", default_value="", description="yaw of the marker texture plane [rad] (default hardware.yaml aruco.yaw)"),
        D("run_dir", default_value="~/.magis/sitl"),
        D("sitl_bin", default_value=sitl_default),
        D("magisros", default_value="true"),
        D("model", default_value="magis_x2", description="model folder in magis_gazebo/models (model.sdf.xacro + hardware.yaml)"),
        D("hardware", default_value="", description="hardware profile YAML (default <model>/hardware.yaml)"),
        D("drift", default_value="true", description="drift model: sensor bias/noise, motor mismatch, wind (false = ideal drones)"),
        D("truth", default_value="false",
          description="publish the Gazebo ground truth /droneK/gz/odom (offline accuracy check only; nothing flies on it)"),
        D("plugins", default_value="", description="magisros plugins, comma separated (empty = default set)"),
        OpaqueFunction(function=_part),
    ])
