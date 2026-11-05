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
import math
import os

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
    magisros_params = {"plugin_allowlist": plugins} if plugins else {}

    share = get_package_share_directory("magis_gazebo")
    xacro_file = os.path.join(share, "models", "magis_x2", "model.sdf.xacro")
    with open(os.path.join(get_package_share_directory("magis_bringup"), "config", "airframe_x2.yaml")) as f:
        airframe = yaml.safe_load(f)

    if not os.path.isfile(sitl_bin):
        raise RuntimeError("magis_sitl not found at '%s' (run: make build)" % sitl_bin)
    max_count = int(LaunchConfiguration("max_count").perform(context))
    if not 1 <= count <= max_count:
        raise RuntimeError("count must be 1..%d (got %d); tested range is 1-10, raise max_count to go beyond"
                           % (max_count, count))

    actions = []
    manifest = {"world_frame": "world", "count": count, "spacing": spacing, "drones": []}
    for i, (x, y) in enumerate(grid(count, spacing)):
        name = "drone%d" % (i + 1)
        inst_dir = os.path.join(run_dir, "I%d" % i)
        os.makedirs(inst_dir, exist_ok=True)
        sdf = xacro.process_file(xacro_file, mappings={
            "instance": str(i), "namespace": name,
            "mass": str(airframe["mass"]), "thrust_max": str(airframe["thrust_max"])}).toxml()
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
                                   "msp": "tcp://127.0.0.1:%d" % (5761 + 10 * i), "physics_udp": 9002 + 10 * i})
        print("[magis_bringup] %s: spawn (%.1f, %.1f)  MSP tcp://127.0.0.1:%d  physics udp 9002+10*%d" % (
            name, x, y, 5761 + 10 * i, i))
    actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                        parameters=[{"count": count, "source": "gazebo", "use_sim_time": True}]))
    with open(os.path.join(run_dir, "swarm.yaml"), "w") as f:
        yaml.safe_dump(manifest, f, sort_keys=False)
    # spawn after gzserver is up
    return [TimerAction(period=3.0, actions=actions)]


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
        DeclareLaunchArgument("plugins", default_value="",
                              description="magisros plugins, comma separated (empty = all), e.g. drop setpoint_velocity"),
        OpaqueFunction(function=_world),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzclient.launch.py")),
                                 condition=IfCondition(gui)),
        OpaqueFunction(function=_drones),
    ])
