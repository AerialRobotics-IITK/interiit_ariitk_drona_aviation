"""Mocap UDP receiver + roll/pitch/yaw of the camera odometry.

  ros2 launch magis_mocap_udp mocap.launch.py [port:=5555] [plate_body:=2] [camera_body:=1] [stamp:=auto] [y_up:=false] [extrinsics_file:=...] [drones:=1]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _nodes(context):
    drones = [int(d) for d in LC("drones").perform(context).split(",") if d.strip()]
    if len(drones) == 1 and drones[0] > 1 and "," not in LC("drones").perform(context):
        drones = list(range(1, drones[0] + 1))          # drones:=3 -> 1, 2, 3
    return [
        Node(package="magis_mocap_udp", executable="mocap_udp_receiver", name="mocap_udp_receiver", output="screen",
             parameters=[{"port": int(LC("port").perform(context)), "plate_body": int(LC("plate_body").perform(context)),
                          "camera_body": int(LC("camera_body").perform(context)), "stamp": LC("stamp").perform(context),
                          "y_up": LC("y_up").perform(context).lower() == "true",
                          "extrinsics_file": LC("extrinsics_file").perform(context)}]),
        Node(package="magis_mocap_udp", executable="aruco_rpy", name="aruco_rpy", output="screen",
             parameters=[{"drones": drones}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="5555"),
        DeclareLaunchArgument("plate_body", default_value="2", description="packet body (1 or 2) that is the ArUco plate / drone"),
        DeclareLaunchArgument("camera_body", default_value="1", description="packet body that is the camera (0 = none)"),
        DeclareLaunchArgument("stamp", default_value="auto", description="auto | receive | sender"),
        DeclareLaunchArgument("y_up", default_value="false", description="true if the mocap world is Y-up"),
        DeclareLaunchArgument("extrinsics_file", default_value="", description="cameras_mocap.yaml: adds /mocap/plate/drone_pose"),
        DeclareLaunchArgument("drones", default_value="1"),
        OpaqueFunction(function=_nodes),
    ])
