"""ArUco detection: camera images -> /camera/markers (the corner pixels of every marker). No EKF here.

  ros2 launch aruco_detection aruco_detect.launch.py mode:=real      # real C920x (make aruco)
  ros2 launch aruco_detection aruco_detect.launch.py mode:=sim       # the simulated camera (make aruco, profile gazebo-camera)

mode:=real  HARDWARE: reads /real/camera/image_raw/compressed + /real/camera/camera_info (the camera driver:
            make camera), publishes /real/camera/markers (camera 2: /real/camera2/...), wall clock
mode:=sim   SIMULATION: reads /gazebo/camera/image_raw + camera_info (Gazebo camera, make camera), publishes /gazebo/camera/markers,
            simulation time
The raw pose of every marker (single-frame PnP, no filter) is published too: /raw_aruco_detection/droneK/odom (K = marker id, world
frame of the camera pose file; raw_pose:=false turns it off).
The markers are the input of ekf_fusion (mode px4): it does the PnP per marker and the filtering. Which ids are kept
(drones 1..10, floor references 40..43) is `ids` in config/detector.yaml.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _nodes(context):
    share = os.path.join(get_package_share_directory("magis_config"), "localization", "aruco_detection")   # the YAMLs of this package
    mode = LC("mode").perform(context)
    if mode not in ("sim", "real"):
        raise RuntimeError("mode must be sim or real")
    sim = mode == "sim"
    cams = LC("cameras_file").perform(context) or os.path.join(share, "cameras_%s.yaml" % mode)
    cams = os.path.expanduser(cams)
    if not os.path.isfile(cams):
        raise RuntimeError("cameras file not found: %s" % cams)
    det_yaml = os.path.join(share, "detector.yaml")
    base = {"use_sim_time": sim, "use_camera_info": True, "camera_info_shift_px": -1.0 if sim else 0.0}
    nodes = []

    def remap(idx):
        """/camK/... -> /real/camera/... on hardware, /gazebo/camera/... in the simulation (camera 2: .../camera2/...)."""
        env = "gazebo" if sim else "real"
        pre = "/%s/camera" % env if idx == 1 else "/%s/camera%d" % (env, idx)
        topics = ("image_raw", "camera_info", "markers", "debug/compressed", "debug_image") if sim else \
            ("image_raw/compressed", "camera_info", "markers", "debug/compressed", "debug_image")
        return [("/cam%d/%s" % (idx, t), "%s/%s" % (pre, t)) for t in topics]
    from aruco_detection.geometry import load_cameras
    for idx in sorted(c["index"] for c in load_cameras(cams)["cameras"]):       # one detector per camera in the file
        params = dict(base, camera_index=idx, cameras_file=cams, compressed=not sim,
                      inject_latency_s=float(LC("inject_latency_s").perform(context)),
                      inject_sigma_px=float(LC("inject_sigma_px").perform(context)),
                      roi_tracking=LC("roi_tracking").perform(context).lower() == "true",
                      dictionary=LC("dictionary").perform(context) or "CUSTOM_3X3",
                      corner_grow_px=float(LC("corner_grow_px").perform(context) or (0.25 if sim else 0.0)))
        nodes.append(Node(package="aruco_detection", executable="aruco_detector_node", name="detector_cam%d" % idx,
                          output="screen", parameters=[det_yaml, params], remappings=remap(idx)))
    if LC("raw_pose").perform(context).lower() == "true":
        pre = "/gazebo/camera" if sim else "/real/camera"
        nodes.append(Node(package="aruco_detection", executable="raw_pose_node", name="raw_pose_node", output="screen",
                          parameters=[{"use_sim_time": sim, "cameras_file": cams, "markers_topic": pre + "/markers",
                                       "marker_size": float(LC("marker_size").perform(context))}]))
    print("[aruco_detection] %s: detectors for cameras %s" % (mode, cams))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="real", description="sim (Gazebo cameras) or real (C920x)"),
        DeclareLaunchArgument("cameras_file", default_value="", description="default config/cameras_<mode>[_wall].yaml"),
        DeclareLaunchArgument("dictionary", default_value="", description="CUSTOM_3X3 (default: our 3x3 markers, aruco_detection/marker_dict.py) or DICT_4X4_50"),
        DeclareLaunchArgument("inject_latency_s", default_value="0.0", description="sim: delay the detections"),
        DeclareLaunchArgument("inject_sigma_px", default_value="0.0", description="sim: add corner pixel noise"),
        DeclareLaunchArgument("raw_pose", default_value="true",
                              description="also publish /raw_aruco_detection/droneK/odom (the raw single-frame pose, for the evaluation)"),
        DeclareLaunchArgument("marker_size", default_value="0.06", description="marker black-border side [m] (raw_pose_node)"),
        DeclareLaunchArgument("roi_tracking", default_value="true",
                              description="search near the last detection (full frame every 10th); false for aruco_extrinsics"),
        DeclareLaunchArgument("corner_grow_px", default_value="",
                              description="grow every detected marker edge by this many px (default: sim 0.25 = Gazebo's rendering bias, real 0)"),
        OpaqueFunction(function=_nodes),
    ])
