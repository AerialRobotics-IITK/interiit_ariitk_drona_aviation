"""The camera driver: the mode (usb | browser) picks the node, every setting comes from config/camera_driver.yaml.

  ros2 launch camera_driver camera_driver.launch.py config:=config/localization/camera_driver/camera_driver.yaml     (make camera)
  ros2 launch camera_driver camera_driver.launch.py config:=... mode:=browser                            (make camera MODE=browser)
  ros2 launch camera_driver camera_driver.launch.py config:=... mode:=jetson host:=192.168.10.2 port:=5600   (make camera MODE=jetson)
  ros2 launch camera_driver camera_driver.launch.py config:=... mode:=jetson_http host:=192.168.55.1       (make camera MODE=jetson_http)

`mode` empty = the `mode` of the config. device, port, host, path, publish_raw and strict override one value of the config when given.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

from camera_driver import config as camera_config


def _nodes(context):
    path = os.path.expanduser(LC("config").perform(context)) or os.path.join(
        get_package_share_directory("magis_config"), "localization", "camera_driver", "camera_driver.yaml")
    overrides = {k: LC(k).perform(context) for k in ("device", "port", "host", "bind", "path", "publish_raw", "strict")}
    mode, executable, params = camera_config.parameters(camera_config.load(path), LC("mode").perform(context), overrides)
    print("[camera_driver] mode %s: %s, topics %s/{image_raw/compressed,camera_info} (config %s)" % (
        mode, executable, params["topic_prefix"], path))
    if mode == "browser":
        print("[camera_driver] open http://localhost:%d in the browser and press Start" % int(params["port"]))
    if mode == "jetson":
        print("[camera_driver] Jetson pole camera: UDP %s:%d from %s (intrinsics %s)" % (params["bind"], int(params["port"]), params["host"],
                                                                                        params["intrinsics_file"] or "none"))
    if mode == "jetson_http":
        print("[camera_driver] Jetson HTTP stream: http://%s:%d%s (intrinsics %s)" % (params["host"], int(params["port"]), params["path"],
                                                                                     params["intrinsics_file"] or "none"))
    return [Node(package="camera_driver", executable=executable, name="camera_driver", output="screen", parameters=[params])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="config/camera_driver.yaml (default: the installed one)"),
        DeclareLaunchArgument("mode", default_value="", description="usb | browser | jetson | jetson_http (default: the mode of the config)"),
        DeclareLaunchArgument("device", default_value="", description="usb: the camera device, overrides usb.device"),
        DeclareLaunchArgument("port", default_value="", description="browser / jetson / jetson_http: the port, overrides <mode>.port"),
        DeclareLaunchArgument("host", default_value="", description="jetson / jetson_http: the Jetson's address, overrides <mode>.host"),
        DeclareLaunchArgument("bind", default_value="", description="jetson: the local address the UDP port is bound on, overrides jetson.bind"),
        DeclareLaunchArgument("path", default_value="", description="jetson_http: the stream path, overrides jetson_http.path"),
        DeclareLaunchArgument("publish_raw", default_value="", description="true: also publish image_raw (calibration)"),
        DeclareLaunchArgument("strict", default_value="", description="false: run with the camera's own mode / controls"),
        OpaqueFunction(function=_nodes),
    ])
