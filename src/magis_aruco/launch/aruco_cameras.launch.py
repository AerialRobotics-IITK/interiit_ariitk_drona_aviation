"""The two real C920x cameras: V4L2 capture + UVC controls -> /camK/image_raw/compressed, /camK/camera_info.

  ros2 launch magis_aruco aruco_cameras.launch.py cam1_device:=/dev/cam1 cam2_device:=/dev/cam2

Started by `make real` when the cameras are present. The detection and EKF are separate (make aruco).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory("magis_aruco")
    nodes = []
    for idx in (1, 2):
        dev = LC("cam%d_device" % idx).perform(context)
        if not dev or dev.lower() == "none":
            continue
        params = {"camera_index": idx, "device": dev, "strict": LC("strict").perform(context).lower() == "true",
                  "width": int(LC("width").perform(context)), "height": int(LC("height").perform(context)),
                  "fps": int(LC("fps").perform(context)), "fourcc": LC("fourcc").perform(context),
                  "exposure_time_absolute": int(LC("exposure").perform(context)),
                  "gain": int(LC("gain").perform(context)),
                  "focus_absolute": int(LC("focus").perform(context)),
                  "latency_s": float(LC("latency_s").perform(context)),
                  "publish_raw": LC("publish_raw").perform(context).lower() == "true",
                  "publish_fps": float(LC("publish_fps").perform(context)),
                  "intrinsics_file": os.path.expanduser("~/.magis/cameras/cam%d_c920.yaml" % idx)}
        nodes.append(Node(package="magis_aruco", executable="aruco_camera_node", name="camera%d" % idx,
                          output="screen", parameters=[params]))
        print("[magis_aruco] cam%d: %s" % (idx, dev))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cam1_device", default_value="/dev/cam1"),
        DeclareLaunchArgument("cam2_device", default_value="none", description="none = one camera only (the final setup)"),
        DeclareLaunchArgument("strict", default_value="true", description="refuse to start on a wrong mode / UVC control"),
        DeclareLaunchArgument("width", default_value="1920"),
        DeclareLaunchArgument("height", default_value="1080"),
        DeclareLaunchArgument("fps", default_value="30"),
        DeclareLaunchArgument("fourcc", default_value="MJPG"),
        DeclareLaunchArgument("exposure", default_value="50", description="exposure_time_absolute, 100 us units"),
        DeclareLaunchArgument("gain", default_value="100"),
        DeclareLaunchArgument("focus", default_value="0", description="focus_absolute (locked; calibrate at this value)"),
        DeclareLaunchArgument("latency_s", default_value="0.040", description="exposure -> frame in user space [s]. 0.040 from the mocap recordings of 2026-11-17: "
                              "with 0.100 the camera stamps were 60 ms early (stable to 1 ms over 273 s); an LED test would confirm it"),
        DeclareLaunchArgument("publish_fps", default_value="0", description="max publish rate, 0 = every frame (10 with publish_raw)"),
        DeclareLaunchArgument("publish_raw", default_value="false", description="also publish /camK/image_raw (calibration)"),
        OpaqueFunction(function=_nodes),
    ])
