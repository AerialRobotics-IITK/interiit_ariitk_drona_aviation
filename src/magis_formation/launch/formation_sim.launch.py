"""Simulation: Gazebo with one drone per start position + the formation (controllers + formation node).

  ros2 launch magis_formation formation_sim.launch.py formation:=circle spawn:="-1.5,-1.0;0.0,-1.6;1.5,-1.0;0.0,1.6"

The number of drones is the number of `x,y` pairs in `spawn` (1..10). In the simulation the start
positions are given here; on real drones they come from mocap odometry (formation.launch.py only).
The drones take off to 1 m and form the shape by themselves (auto_start:=false waits for ~/start).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _spawn(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    spawn = arg("spawn").strip()
    if not spawn:
        raise RuntimeError('spawn:="x1,y1;x2,y2;..." is required (one x,y start per drone)')
    count = len([p for p in spawn.split(";") if p.strip()])
    if not 1 <= count <= 10:
        raise RuntimeError("spawn needs 1..10 'x,y' pairs (got %d)" % count)
    sim = os.path.join(get_package_share_directory("magis_bringup"), "launch", "sim.launch.py")
    form = os.path.join(get_package_share_directory("magis_formation"), "launch", "formation.launch.py")
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(sim), launch_arguments={
            "count": str(count), "spawn": spawn, "gui": arg("gui"), "world": arg("world"), "drift": arg("drift"),
        }.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(form), launch_arguments={
            "count": str(count), "formation": arg("formation"), "use_sim_time": "true",
            "auto_start": arg("auto_start"), "record": arg("record"),
            "error_plot": arg("error_plot"), "z_mode": arg("z_mode"),
        }.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("formation", default_value="circle", description="circle | line"),
        DeclareLaunchArgument("spawn", default_value="", description="start positions 'x1,y1;x2,y2;...'"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="mocap_arena"),
        DeclareLaunchArgument("drift", default_value="true"),
        DeclareLaunchArgument("auto_start", default_value="true"),
        DeclareLaunchArgument("record", default_value="true",
                              description="record desired vs Gazebo trajectory to results/<time>/"),
        DeclareLaunchArgument("z_mode", default_value="direct",
                              description="direct: magis_control flies z (manual throttle) | althold"),
        DeclareLaunchArgument("error_plot", default_value="swarm",
                              description="swarm | drone | both | none (see formation.launch.py)"),
        DeclareLaunchArgument("ctrl_params", default_value="", description="magis_control overrides, 'k=v,k=v'"),
        DeclareLaunchArgument("form_params", default_value="", description="formation overrides, 'k=v,k=v'"),
        OpaqueFunction(function=_spawn),
    ])
