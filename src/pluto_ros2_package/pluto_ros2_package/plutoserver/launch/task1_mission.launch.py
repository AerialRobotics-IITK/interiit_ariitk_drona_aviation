"""Task 1: multi-drone formation setup.

Runs the Gazebo/SITL swarm plus one process containing three nodes:

  * ``formation_node``  - shapes (line, circle, square, grid) + Hungarian assignment
  * ``trajectory_node`` - minimum-jerk paths + flatness mapping + CBF safety
  * ``wave_node``       - travelling-wave setpoints (only with motion:=wave)

Both formation and trajectory nodes are also individually executable:

    ros2 run plutoserver formation_node --ros-args -p shape:=circle
    ros2 run plutoserver trajectory_node --ros-args -p count:=4
    ros2 run plutoserver wave_node --ros-args -p wave_amplitude:=0.35

Examples:

    ros2 launch plutoserver task1_mission.launch.py
    ros2 launch plutoserver task1_mission.launch.py count:=4 shape:=circle
    ros2 launch plutoserver task1_mission.launch.py shape:=square count:=4
    ros2 launch plutoserver task1_mission.launch.py motion:=wave
    ros2 launch plutoserver task1_mission.launch.py motion:=wave wave_amplitude:=0.4
    ros2 launch plutoserver task1_mission.launch.py shape:=line line_axis:=y
    ros2 launch plutoserver task1_mission.launch.py gui:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim_launch_path = os.path.join(
        get_package_share_directory("magis_bringup"), "launch", "sim.launch.py"
    )

    count = LaunchConfiguration("count")
    gui = LaunchConfiguration("gui")
    drift = LaunchConfiguration("drift")

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch_path),
        launch_arguments={
            "count": count,
            "gui": gui,
            "drift": drift,
        }.items(),
    )

    # One process, three nodes: formation + trajectory + wave (idle by default).
    mission = Node(
        package="plutoserver",
        executable="task1_mission",
        output="screen",
        parameters=[{
            # shared / formation
            "count": count,
            "seed": LaunchConfiguration("seed"),
            "arena_size": LaunchConfiguration("arena_size"),
            "arena_margin": LaunchConfiguration("arena_margin"),
            "min_start_separation": LaunchConfiguration("min_start_separation"),
            "random_starts": LaunchConfiguration("random_starts"),
            "teleport": LaunchConfiguration("teleport"),
            "shape": LaunchConfiguration("shape"),
            "formation_z": LaunchConfiguration("formation_z"),
            "formation_min_spacing": LaunchConfiguration("formation_min_spacing"),
            "line_axis": LaunchConfiguration("line_axis"),
            "line_spacing": LaunchConfiguration("line_spacing"),
            "line_center_x": LaunchConfiguration("line_center_x"),
            "line_center_y": LaunchConfiguration("line_center_y"),
            "line_z_spacing": LaunchConfiguration("line_z_spacing"),
            "circle_radius": LaunchConfiguration("circle_radius"),
            "circle_center_x": LaunchConfiguration("circle_center_x"),
            "circle_center_y": LaunchConfiguration("circle_center_y"),
            "circle_start_angle": LaunchConfiguration("circle_start_angle"),
            "square_spacing": LaunchConfiguration("square_spacing"),
            "square_center_x": LaunchConfiguration("square_center_x"),
            "square_center_y": LaunchConfiguration("square_center_y"),
            "grid_spacing": LaunchConfiguration("grid_spacing"),
            "grid_center_x": LaunchConfiguration("grid_center_x"),
            "grid_center_y": LaunchConfiguration("grid_center_y"),

            # trajectory / kinodynamics
            "rate": LaunchConfiguration("rate"),
            "motion": LaunchConfiguration("motion"),
            "wave_topic": LaunchConfiguration("wave_topic"),
            "target_vel_alpha": LaunchConfiguration("target_vel_alpha"),
            "v_max": LaunchConfiguration("v_max"),
            "a_max": LaunchConfiguration("a_max"),
            "duration_safety": LaunchConfiguration("duration_safety"),
            "min_duration": LaunchConfiguration("min_duration"),
            "safety_enabled": LaunchConfiguration("safety_enabled"),
            "d_safe": LaunchConfiguration("d_safe"),
            "sensing_radius": LaunchConfiguration("sensing_radius"),
            "cbf_gamma": LaunchConfiguration("cbf_gamma"),
            "cbf_iterations": LaunchConfiguration("cbf_iterations"),
            "max_tilt_deg": LaunchConfiguration("max_tilt_deg"),
            "land_at_end": LaunchConfiguration("land_at_end"),

            # wave motion (only used when motion:=wave)
            "wave_amplitude": LaunchConfiguration("wave_amplitude"),
            "wave_lateral_amplitude": LaunchConfiguration("wave_lateral_amplitude"),
            "wave_frequency": LaunchConfiguration("wave_frequency"),
            "wave_phase_step": LaunchConfiguration("wave_phase_step"),
            "wave_ramp_time": LaunchConfiguration("wave_ramp_time"),
            "wave_start_delay": LaunchConfiguration("wave_start_delay"),
            "wave_duration": LaunchConfiguration("wave_duration"),
            "wave_arrival_tolerance": LaunchConfiguration("wave_arrival_tolerance"),

            "use_sim_time": True,
        }],
    )

    # Let Gazebo start, spawn the models and let magisros connect.
    delayed_mission = TimerAction(
        period=LaunchConfiguration("start_delay"),
        actions=[mission],
    )

    return LaunchDescription([
        DeclareLaunchArgument("count", default_value="4",
                              description="Number of drones (1..10)"),
        DeclareLaunchArgument("gui", default_value="true",
                              description="Open the Gazebo window"),
        DeclareLaunchArgument("drift", default_value="false",
                              description="Simulate sensor/motor drift and wind"),
        DeclareLaunchArgument("start_delay", default_value="10.0",
                              description="Seconds to wait before starting the mission"),
        DeclareLaunchArgument("seed", default_value="-1",
                              description="Random seed (-1 = different every run)"),
        DeclareLaunchArgument("rate", default_value="50.0",
                              description="Trajectory control loop rate (Hz)"),

        # Arena / starts
        DeclareLaunchArgument("arena_size", default_value="8.0",
                              description="Arena side length (m)"),
        DeclareLaunchArgument("arena_margin", default_value="0.6",
                              description="Keep-out margin from the arena walls (m)"),
        DeclareLaunchArgument("min_start_separation", default_value="1.2",
                              description="Minimum distance between random start positions (m)"),
        DeclareLaunchArgument("random_starts", default_value="true",
                              description="Place drones at random arena positions"),
        DeclareLaunchArgument("teleport", default_value="true",
                              description="Move the Gazebo models to the random start positions"),

        # Shape
        DeclareLaunchArgument("shape", default_value="line",
                              description="Formation shape: line, circle, square, grid"),
        DeclareLaunchArgument("formation_z", default_value="1.5",
                              description="Formation altitude (m)"),
        DeclareLaunchArgument("formation_min_spacing", default_value="1.0",
                              description="Minimum neighbour spacing for circle shapes (m)"),
        DeclareLaunchArgument("line_axis", default_value="x",
                              description="Line direction: 'x' or 'y'"),
        DeclareLaunchArgument("line_spacing", default_value="1.2",
                              description="Distance between neighbouring drones in the line (m)"),
        DeclareLaunchArgument("line_center_x", default_value="0.0",
                              description="Line centre x (m)"),
        DeclareLaunchArgument("line_center_y", default_value="0.0",
                              description="Line centre y (m)"),
        DeclareLaunchArgument("line_z_spacing", default_value="0.0",
                              description="Extra height per line slot (0 = flat line)"),
        DeclareLaunchArgument("circle_radius", default_value="1.5",
                              description="Circle radius (m)"),
        DeclareLaunchArgument("circle_center_x", default_value="0.0",
                              description="Circle centre x (m)"),
        DeclareLaunchArgument("circle_center_y", default_value="0.0",
                              description="Circle centre y (m)"),
        DeclareLaunchArgument("circle_start_angle", default_value="0.0",
                              description="Angle of the first circle slot (rad)"),
        DeclareLaunchArgument("square_spacing", default_value="2.0",
                              description="Side length for shape:=square (m)"),
        DeclareLaunchArgument("square_center_x", default_value="0.0",
                              description="Square centre x (m)"),
        DeclareLaunchArgument("square_center_y", default_value="0.0",
                              description="Square centre y (m)"),
        DeclareLaunchArgument("grid_spacing", default_value="1.2",
                              description="Grid spacing for shape:=grid (m)"),
        DeclareLaunchArgument("grid_center_x", default_value="0.0",
                              description="Grid centre x (m)"),
        DeclareLaunchArgument("grid_center_y", default_value="0.0",
                              description="Grid centre y (m)"),

        # Kinodynamics / safety
        DeclareLaunchArgument("v_max", default_value="2.5",
                              description="Maximum speed (m/s)"),
        DeclareLaunchArgument("a_max", default_value="2.0",
                              description="Maximum acceleration (m/s^2)"),
        DeclareLaunchArgument("duration_safety", default_value="1.3",
                              description="Minimum-jerk duration safety factor"),
        DeclareLaunchArgument("min_duration", default_value="1.5",
                              description="Minimum trajectory duration (s)"),
        DeclareLaunchArgument("safety_enabled", default_value="true",
                              description="Enable the CBF velocity safety filter"),
        DeclareLaunchArgument("d_safe", default_value="1.0",
                              description="Preferred inter-drone safety distance (m)"),
        DeclareLaunchArgument("sensing_radius", default_value="4.5",
                              description="Neighbour radius for the safety filter (m)"),
        DeclareLaunchArgument("cbf_gamma", default_value="1.5",
                              description="CBF class-K gain"),
        DeclareLaunchArgument("cbf_iterations", default_value="3",
                              description="CBF projection iterations"),
        DeclareLaunchArgument("max_tilt_deg", default_value="12.0",
                              description="Tilt limit (degrees)"),
        DeclareLaunchArgument("land_at_end", default_value="false",
                              description="Land after hovering in formation"),

        # Motion mode / wave
        DeclareLaunchArgument("motion", default_value="formation",
                              description="formation (fly to slots and hover) or wave"),
        DeclareLaunchArgument("wave_topic", default_value="/formation/wave_targets",
                              description="Topic used by wave_node for the moving setpoints"),
        DeclareLaunchArgument("target_vel_alpha", default_value="0.35",
                              description="Low-pass factor for streamed target velocity"),
        DeclareLaunchArgument("wave_amplitude", default_value="0.35",
                              description="Vertical wave amplitude (m)"),
        DeclareLaunchArgument("wave_lateral_amplitude", default_value="0.0",
                              description="Lateral (y) wave amplitude (m)"),
        DeclareLaunchArgument("wave_frequency", default_value="0.30",
                              description="Wave frequency (Hz)"),
        DeclareLaunchArgument("wave_phase_step", default_value="0.0",
                              description="Phase offset per drone (rad; 0 = 2*pi/count)"),
        DeclareLaunchArgument("wave_ramp_time", default_value="3.0",
                              description="Smooth wave onset time (s)"),
        DeclareLaunchArgument("wave_start_delay", default_value="2.0",
                              description="Wait after formation is reached before waving (s)"),
        DeclareLaunchArgument("wave_duration", default_value="0.0",
                              description="Wave duration (s; 0 = until stopped)"),
        DeclareLaunchArgument("wave_arrival_tolerance", default_value="0.35",
                              description="Distance from slot that counts as arrived (m)"),

        sim_launch,
        delayed_mission,
    ])
