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
"""
import copy
import math
import os
import random
import xml.etree.ElementTree as ET

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _drones(context):
    count = int(LaunchConfiguration("count").perform(context))
    spacing = float(LaunchConfiguration("spacing").perform(context))
    run_dir = os.path.expanduser(LaunchConfiguration("run_dir").perform(context))
    sitl_bin = LaunchConfiguration("sitl_bin").perform(context)
    with_ros = LaunchConfiguration("magisros").perform(context).lower() == "true"
    plugins = [p.strip() for p in LaunchConfiguration("plugins").perform(context).split(",") if p.strip()]
    drift = LaunchConfiguration("drift").perform(context).lower() in ("1", "true", "yes", "on")
    magisros_params = {"plugin_allowlist": plugins} if plugins else {}

    share = get_package_share_directory("magis_gazebo")
    model = LaunchConfiguration("model").perform(context)
    model_dir = os.path.join(share, "models", model)
    xacro_file = os.path.join(model_dir, "model.sdf.xacro")
    if not os.path.isfile(xacro_file):
        raise RuntimeError("model '%s' not found: expected %s (models live in magis_gazebo/models/, rebuild "
                           "after adding one: make build)" % (model, xacro_file))
    hw_file = LaunchConfiguration("hardware").perform(context) or os.path.join(model_dir, "hardware.yaml")
    with open(os.path.expanduser(hw_file)) as f:
        hardware = yaml.safe_load(f)
    print("[magis_bringup] model: %s, hardware profile: %s" % (model, hw_file))

    if not os.path.isfile(sitl_bin):
        raise RuntimeError("magis_sitl not found at '%s' (run: make build)" % sitl_bin)
    max_count = int(LaunchConfiguration("max_count").perform(context))
    if not 1 <= count <= max_count:
        raise RuntimeError("count must be 1..%d (got %d); tested range is 1-10, raise max_count to go beyond"
                           % (max_count, count))

    actions = []
    manifest = {"world_frame": "world", "count": count, "spacing": spacing, "drift": drift, "drones": []}
    for i, (x, y) in enumerate(grid(count, spacing)):
        name = "drone%d" % (i + 1)
        inst_dir = os.path.join(run_dir, "I%d" % i)
        os.makedirs(inst_dir, exist_ok=True)
        hw = drone_hardware(hardware, name)
        hw_drift = drift and bool(hw["drift"].get("enabled", True))
        if hw_drift:
            hw["drift"] = resolve_drift(hw, 9002 + 10 * i)
            d = hw["drift"]
            print("[magis_bringup] %s drift: accel bias %s m/s2, gyro bias %s rad/s, thrust scale %s, wind %s m/s" % (
                name, d["imu"]["accel_bias"], d["imu"]["gyro_bias"], d["motors"]["thrust_scale"], d["wind"]["mean"]))
        sdf = xacro.process_file(xacro_file, mappings={
            "instance": str(i), "namespace": name,
            "mass": str(hw["airframe"]["mass"]), "thrust_max": str(hw["airframe"]["thrust_max"]),
            "drift": "1" if hw_drift else "0"}).toxml()
        sdf = apply_hardware(sdf, hw, hw_drift)
        sdf_path = os.path.join(inst_dir, name + ".sdf")
        with open(sdf_path, "w") as f:
            f.write(sdf)

        # Gazebo spawns one model at a time (and pauses physics for each): stagger the
        # spawners and give them a long timeout, or the last ones of a big swarm can give up
        # waiting for /spawn_entity.
        spawner = Node(package="gazebo_ros", executable="spawn_entity.py", name="spawn_" + name, output="log",
                       arguments=["-entity", name, "-file", sdf_path, "-timeout", "120",
                                  "-x", str(x), "-y", str(y), "-z", "0.02"])
        actions.append(TimerAction(period=0.5 * i, actions=[spawner]))
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=spawner,
            on_exit=lambda event, ctx, n=name: [LogInfo(msg="[magis_bringup] ERROR: spawning %s failed (exit %s); "
                                                            "this drone is missing" % (n, event.returncode))]
            if event.returncode else [])))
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
    actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                        parameters=[{"count": count, "source": "gazebo", "use_sim_time": True}]))
    with open(os.path.join(run_dir, "swarm.yaml"), "w") as f:
        yaml.safe_dump(manifest, f, sort_keys=False)
    # spawn after gzserver is up
    return [TimerAction(period=3.0, actions=actions)]


def _merge(base, over):
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        out[k] = _merge(out.get(k, {}), v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def drone_hardware(hardware, name):
    """The profile for one drone: the defaults merged with drones.<name> overrides."""
    base = {k: v for k, v in hardware.items() if k != "drones"}
    return _merge(base, (hardware.get("drones") or {}).get(name))


def resolve_drift(hw, port):
    """Concrete drift values for one drone: measured ones from the profile, the rest drawn
    once from a generator seeded by drift.seed (or the drone's UDP port)."""
    dr = copy.deepcopy(hw.get("drift", {}))
    imu, motors, wind = dr.setdefault("imu", {}), dr.setdefault("motors", {}), dr.setdefault("wind", {})
    seed = dr.get("seed")
    rng = random.Random(port if seed is None else int(seed))
    u = lambda: rng.uniform(-1.0, 1.0)
    # always draw everything, in a fixed order: setting one value doesn't change the others
    am, gm = float(imu.get("accel_bias_max", 0.05)), float(imu.get("gyro_bias_max", 0.005))
    acc = [round(am * u(), 4), round(am * u(), 4), round(0.3 * am * u(), 4)]
    gyr = [round(gm * u(), 5) for _ in range(3)]
    mis = float(motors.get("thrust_mismatch", 0.03))
    thr = [round(1.0 + mis * u(), 4) for _ in range(4)]
    d, sp = math.pi * u(), float(wind.get("mean_max", 0.05)) * 0.5 * (u() + 1.0)
    wnd = [round(sp * math.cos(d), 4), round(sp * math.sin(d), 4)]
    for key, sec, val in (("accel_bias", imu, acc), ("gyro_bias", imu, gyr), ("thrust_scale", motors, thr), ("mean", wind, wnd)):
        if sec.get(key) is None:
            sec[key] = val
    return dr


def apply_hardware(sdf_xml, hw, drift):
    """Write a hardware profile into a rendered model SDF (first link's inertial, MagisPlugin, drift)."""
    root = ET.fromstring(sdf_xml)
    af, dr = hw["airframe"], hw.get("drift", {})
    imu, motors, wind = dr.get("imu", {}), dr.get("motors", {}), dr.get("wind", {})
    inertial = root.find("./model/link/inertial")
    inertial.find("mass").text = str(af["mass"])
    for tag, val in zip(("ixx", "iyy", "izz"), af.get("inertia", [])):
        inertial.find("inertia/" + tag).text = str(val)
    plugin = next(p for p in root.iter("plugin") if p.get("filename") == "libMagisPlugin.so")

    def put(tag, value):
        el = plugin.find(tag)
        if value is None:
            if el is not None:
                plugin.remove(el)
            return
        if el is None:
            el = ET.SubElement(plugin, tag)
        el.text = " ".join(str(v) for v in value) if isinstance(value, (list, tuple)) else str(value)

    for tag in ("thrust_max", "torque_per_thrust", "motor_time_constant", "linear_drag"):
        put(tag, af.get(tag))
    put("drift", 1 if drift else 0)
    put("drift_seed", dr.get("seed"))
    put("accel_bias", imu.get("accel_bias"))
    put("accel_bias_max", imu.get("accel_bias_max"))
    put("gyro_bias", imu.get("gyro_bias"))
    put("gyro_bias_max", imu.get("gyro_bias_max"))
    put("accel_noise", imu.get("accel_noise"))
    put("gyro_noise", imu.get("gyro_noise"))
    put("thrust_mismatch", motors.get("thrust_mismatch"))
    mean = wind.get("mean")
    put("wind_mean", list(mean) + [0.0] if mean is not None and len(mean) == 2 else mean)
    put("wind_mean_max", wind.get("mean_max"))
    put("wind_gust", wind.get("gust"))
    put("wind_gust_tau", wind.get("gust_tau"))
    scales = motors.get("thrust_scale")
    for c in plugin.findall("control"):
        old = c.find("thrust_scale")
        if old is not None:
            c.remove(old)
        if scales is not None:
            ET.SubElement(c, "thrust_scale").text = str(scales[int(c.get("channel"))])
    return ET.tostring(root, encoding="unicode")


def grid(count, spacing):
    """Spawn positions: ceil(sqrt(N)) columns, centred on the world origin."""
    cols = int(math.ceil(math.sqrt(count)))
    rows = int(math.ceil(count / cols))
    return [(round(((i % cols) - (cols - 1) / 2.0) * spacing, 3), round(((i // cols) - (rows - 1) / 2.0) * spacing, 3))
            for i in range(count)]


def _world(context):
    """world:=<name> (a world in magis_gazebo/worlds) or a path."""
    w = LaunchConfiguration("world").perform(context)
    if os.path.sep not in w:
        w = os.path.join(get_package_share_directory("magis_gazebo"), "worlds",
                         w if w.endswith(".world") else w + ".world")
    if not os.path.isfile(w):
        raise RuntimeError("world not found: %s" % w)
    gazebo_ros = get_package_share_directory("gazebo_ros")
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
                                     launch_arguments={"world": w, "verbose": "true"}.items())]


def generate_launch_description():
    gazebo_ros = get_package_share_directory("gazebo_ros")
    fw = os.environ.get("MAGIS_FW", os.path.expanduser("~/MagisV2"))
    sitl_default = os.environ.get("MAGIS_SITL_BIN", os.path.join(fw, "Build", "SITL", "magis_sitl"))

    gui = LaunchConfiguration("gui")
    return LaunchDescription([
        DeclareLaunchArgument("count", default_value="1", description="number of drones, 1..max_count"),
        DeclareLaunchArgument("max_count", default_value="10", description="upper limit for count (tested: 10)"),
        DeclareLaunchArgument("spacing", default_value="1.0", description="metres between drones on the grid"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="mocap_arena",
                              description="world name in magis_gazebo/worlds (mocap_arena, magis_empty) or a path"),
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
