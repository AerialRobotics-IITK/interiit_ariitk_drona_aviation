"""The two real C920x cameras: V4L2 capture + UVC controls
-> /real/camera/image_raw/compressed, /real/camera/camera_info (camera 2: /real/camera2/...).

  ros2 launch magis_aruco aruco_cameras.launch.py cam1_device:=/dev/cam1 cam2_device:=/dev/cam2
  ros2 launch magis_aruco aruco_cameras.launch.py cam1_device:=browser    # webcam via http://localhost:8080

Started by `make real` when the cameras are present. The detection and EKF are separate (make aruco).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def real_prefix(idx):
    """Hardware topic prefix of camera `idx`: /real/camera (camera 1, the final one-camera setup), /real/camera2, ..."""
    return "/real/camera" if idx == 1 else "/real/camera%d" % idx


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
                  "intrinsics_file": os.path.expanduser("~/.magis/cameras/cam%d_c920.yaml" % idx)}
        exe = "aruco_camera_node"
        if dev.lower() == "browser":     # the container cannot open the webcam: the browser sends the frames
            exe = "aruco_browser_camera_node"
            params = {k: params[k] for k in ("camera_index", "strict", "width", "height", "fps",
                                             "exposure_time_absolute", "latency_s", "publish_raw", "intrinsics_file")}
            params["port"] = int(LC("browser_port").perform(context)) + idx - 1
            dev = "browser, http://localhost:%d" % params["port"]
        nodes.append(Node(package="magis_aruco", executable=exe, name="camera%d" % idx,
                          output="screen", parameters=[params],
                          remappings=[("/cam%d/%s" % (idx, t), "%s/%s" % (real_prefix(idx), t))
                                      for t in ("image_raw/compressed", "camera_info", "image_raw")]))
        print("[magis_aruco] cam%d: %s -> %s/{image_raw/compressed,camera_info}" % (idx, dev, real_prefix(idx)))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cam1_device", default_value="/dev/cam1",
                              description="/dev/videoN, or browser = webcam captured by a web page (Docker)"),
        DeclareLaunchArgument("browser_port", default_value="8080", description="cam1 page port (cam2: +1)"),
        DeclareLaunchArgument("cam2_device", default_value="none", description="none = one camera only (the final setup)"),
        DeclareLaunchArgument("strict", default_value="true", description="refuse to start on a wrong mode / UVC control"),
        DeclareLaunchArgument("width", default_value="1920"),
        DeclareLaunchArgument("height", default_value="1080"),
        DeclareLaunchArgument("fps", default_value="30"),
        DeclareLaunchArgument("fourcc", default_value="MJPG"),
        DeclareLaunchArgument("exposure", default_value="50", description="exposure_time_absolute, 100 us units"),
        DeclareLaunchArgument("gain", default_value="100"),
        DeclareLaunchArgument("focus", default_value="0", description="focus_absolute (locked; calibrate at this value)"),
        DeclareLaunchArgument("latency_s", default_value="0.100", description="exposure -> frame in user space (measure it)"),
        DeclareLaunchArgument("publish_raw", default_value="false", description="also publish /real/camera/image_raw (calibration)"),
        OpaqueFunction(function=_nodes),
    ])
