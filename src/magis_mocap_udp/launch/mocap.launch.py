"""Mocap UDP receiver: one nav_msgs/Odometry topic per mocap body, <topic_prefix>/<body>/odom (default /real/mocap).

  ros2 launch magis_mocap_udp mocap.launch.py config:=src/magis_bringup/config/real.yaml     (make mocap)
  ros2 launch magis_mocap_udp mocap.launch.py [port:=5555] [body_names:=camera,drone1,drone2,drone3,drone4,aruco_marker1] [topic_prefix:=/real/mocap]
      [stamp:=auto] [y_up:=false] [world_offset:=x,y,z] [world_yaw_deg:=0] [frame_id:=mocap]

Every option comes from, in this order: the built-in default, `mocap.receiver` of the `config` YAML, a launch argument
that is not empty (the launch arguments below default to empty = "not given").
"""
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

DEFAULTS = {"port": 5555, "body_names": "camera,drone1,drone2,drone3,drone4,aruco_marker1", "topic_prefix": "/real/mocap", "stamp": "auto",
            "y_up": False, "world_offset": [0.0, 0.0, 0.0], "world_yaw_deg": 0.0, "frame_id": "mocap"}


def _options(context):
    opts = dict(DEFAULTS)
    path = LC("config").perform(context)
    if path:
        with open(path) as f:
            section = ((yaml.safe_load(f) or {}).get("mocap") or {}).get("receiver") or {}
        unknown = set(section) - set(DEFAULTS)
        if unknown:
            raise RuntimeError("%s: mocap.receiver has unknown key(s) %s (allowed: %s)" % (path, sorted(unknown), sorted(DEFAULTS)))
        opts.update(section)
    given = {k: LC(k).perform(context) for k in DEFAULTS}
    if given["port"]:
        opts["port"] = int(given["port"])
    for key in ("body_names", "topic_prefix", "stamp", "frame_id"):
        if given[key]:
            opts[key] = given[key]
    if given["y_up"]:
        opts["y_up"] = given["y_up"].lower() == "true"
    if given["world_offset"]:
        opts["world_offset"] = [float(x) for x in given["world_offset"].split(",")]
    if given["world_yaw_deg"]:
        opts["world_yaw_deg"] = float(given["world_yaw_deg"])
    return opts


def _nodes(context):
    o = _options(context)
    return [Node(package="magis_mocap_udp", executable="mocap_udp_receiver", name="mocap_udp_receiver", output="screen",
                 parameters=[{"port": int(o["port"]), "stamp": str(o["stamp"]), "y_up": bool(o["y_up"]),
                              "body_names": str(o["body_names"]), "topic_prefix": str(o["topic_prefix"]),
                              "world_offset": [float(x) for x in o["world_offset"]],
                              "world_yaw_deg": float(o["world_yaw_deg"]), "frame_id": str(o["frame_id"])}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="YAML with a mocap.receiver section (config/real.yaml)"),
        DeclareLaunchArgument("port", default_value=""),
        DeclareLaunchArgument("body_names", default_value="",
                              description="name per packet slot 1,2,3 -> <topic_prefix>/<name>/odom; - skips a slot"),
        DeclareLaunchArgument("topic_prefix", default_value="", description="default /real/mocap"),
        DeclareLaunchArgument("stamp", default_value="", description="auto | receive | sender"),
        DeclareLaunchArgument("y_up", default_value="", description="true if the mocap world is Y-up"),
        DeclareLaunchArgument("world_offset", default_value="", description="x,y,z m: mocap frame -> room frame"),
        DeclareLaunchArgument("world_yaw_deg", default_value="", description="yaw of the mocap frame in the room frame"),
        DeclareLaunchArgument("frame_id", default_value="", description="header.frame_id of the odom"),
        OpaqueFunction(function=_nodes),
    ])
