import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    magis_bringup_dir = get_package_share_directory("magis_bringup")
    sim_launch_path = os.path.join(magis_bringup_dir, "launch", "sim.launch.py")

    task = LaunchConfiguration("task")
    count = LaunchConfiguration("count")
    gui = LaunchConfiguration("gui")
    drift = LaunchConfiguration("drift")
    duration = LaunchConfiguration("duration")

    # 1. Base simulation launch (Gazebo + N SITL drones + magisros + magis_mocap)
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch_path),
        launch_arguments={
            "count": count,
            "gui": gui,
            "drift": drift,
        }.items(),
    )

    # 2. Autonomous Trajectory Tracker Node
    trajectory_node = Node(
        package="plutoserver",
        executable="trajectory_tracker",
        name="trajectory_tracker",
        output="screen",
        parameters=[{
            "task": task,
            "count": count,
            "use_sim_time": True,
        }],
    )

    # 3. Validation & Safety Monitoring Node
    validation_node = Node(
        package="plutoserver",
        executable="validation_node",
        name="validation_node",
        output="screen",
        parameters=[{
            "task": task,
            "count": count,
            "duration": duration,
            "use_sim_time": True,
        }],
    )

    # Stagger autonomous mission by 7s so Gazebo and SITL links are established
    delayed_mission = TimerAction(
        period=7.0,
        actions=[trajectory_node, validation_node],
    )

    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="1", description="Task identifier: 1 or 2"),
        DeclareLaunchArgument("count", default_value="4", description="Number of drones (default: 4)"),
        DeclareLaunchArgument("gui", default_value="true", description="Open Gazebo GUI (true/false)"),
        DeclareLaunchArgument("drift", default_value="false", description="Simulate sensor drift/wind (true/false)"),
        DeclareLaunchArgument("duration", default_value="35.0", description="Mission test duration in seconds"),

        sim_launch,
        delayed_mission,
    ])
