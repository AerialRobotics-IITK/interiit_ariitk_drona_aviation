"""Overhead RealSense D435i + Isaac ROS AprilTag -> /droneK/odom, for real drones or the simulation.

  # the real camera, no drones (test the tag system on the bench): prints where each tag is
  ros2 launch magis_apriltag apriltag.launch.py

  # real drones: real.launch.py includes this with odom_source:=apriltag
  ros2 launch magis_apriltag apriltag.launch.py count:=4 camera_height:=2.5

  # simulation: sim.launch.py includes this with source:=sim (camera images from Gazebo)

Pipeline (one component container, so images stay on the GPU between the nodes):
  realsense2_camera (colour only)  /ceiling_cam/color/{image_raw,camera_info}     [source:=realsense]
  Gazebo camera plugin             same topics                                    [source:=sim]
      -> isaac_ros_image_proc RectifyNode -> isaac_ros_apriltag AprilTagNode      -> /tag_detections
      -> tag_bridge  (tag pose in the camera -> drone body pose in the world)     -> /droneK/tag_pose
      -> magis_mocap (source:=pose)                                               -> /droneK/odom, /droneK/pose, TF
TF: world -> ceiling_cam_link is published here (camera_height / camera_file / calibration_file / cam_pose);
the camera driver (or this launch file in the simulation) adds ceiling_cam_link -> ..._color_optical_frame.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

from magis_apriltag import camera_config as cc

CAMERA = "ceiling_cam"


def _is(context, name):
    return LC(name).perform(context).lower() in ("1", "true", "yes", "on")


def _setup(context):
    share = get_package_share_directory("magis_apriltag")
    source = LC("source").perform(context)
    if source not in ("realsense", "sim"):
        raise RuntimeError("source must be realsense or sim, got '%s'" % source)
    sim_time = _is(context, "use_sim_time")
    width, height, fps = cc.parse_resolution(LC("resolution").perform(context))
    fps = fps or 30
    if source == "realsense":
        problem = cc.check_color_mode(width, height, fps)
        if problem:
            raise RuntimeError(problem)
    count = int(LC("count").perform(context))
    tag_size = float(LC("tag_size").perform(context))

    # --- camera pose in the world --------------------------------------------------------------
    override = LC("cam_pose").perform(context).split()
    if override:
        if len(override) != 6:
            raise RuntimeError("cam_pose must be 'x y z roll pitch yaw' (6 numbers), got '%s'" % " ".join(override))
        xyz, rpy = [float(v) for v in override[:3]], [float(v) for v in override[3:]]
    else:
        height_arg = LC("camera_height").perform(context)
        xy = LC("camera_xy").perform(context).split()
        xyz, rpy = cc.camera_pose(LC("camera_file").perform(context) or os.path.join(share, "config", "camera.yaml"),
                                  float(height_arg) if height_arg else None,
                                  [float(v) for v in xy] if len(xy) == 2 else None,
                                  LC("calibration_file").perform(context) or None,
                                  float(LC("camera_yaw").perform(context)) if LC("camera_yaw").perform(context) else None)
    print("[magis_apriltag] camera %s: xyz %s rpy %s (height %.2f m), %dx%d@%d, tag size %.3f m, %d drone(s)" % (
        source, [round(v, 3) for v in xyz], [round(v, 4) for v in rpy], xyz[2], width, height, fps, tag_size, count))

    actions = [Node(package="tf2_ros", executable="static_transform_publisher", name="world_to_camera",
                    arguments=["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
                               "--roll", str(rpy[0]), "--pitch", str(rpy[1]), "--yaw", str(rpy[2]),
                               "--frame-id", "world", "--child-frame-id", CAMERA + "_link"],
                    parameters=[{"use_sim_time": sim_time}])]

    # --- image source --------------------------------------------------------------------------
    optical = CAMERA + "_color_optical_frame"
    if source == "realsense":
        rs = get_package_share_directory("realsense2_camera")
        serial = LC("serial_no").perform(context)
        rs_args = {
            "camera_name": CAMERA, "camera_namespace": "",
            "enable_color": "true", "enable_depth": "false", "enable_infra1": "false", "enable_infra2": "false",
            "enable_gyro": "false", "enable_accel": "false", "pointcloud.enable": "false",
            "rgb_camera.color_profile": "%dx%dx%d" % (width, height, fps),
            "serial_no": "_" + serial if serial else "",
        }
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(rs, "launch", "rs_launch.py")),
            launch_arguments={k: v for k, v in rs_args.items() if v != ""}.items()))
    else:
        # no driver in the simulation: the optical frame hangs off the link as on the real camera
        # (x right, y down, z forward = roll -90, yaw -90 from the x-forward, z-up camera link)
        actions.append(Node(package="tf2_ros", executable="static_transform_publisher", name="camera_optical",
                            arguments=["--roll", str(-math.pi / 2), "--yaw", str(-math.pi / 2),
                                       "--frame-id", CAMERA + "_link", "--child-frame-id", optical],
                            parameters=[{"use_sim_time": sim_time}]))

    # --- the detector ----------------------------------------------------------------------------------
    img, info = "/%s/color/image_raw" % CAMERA, "/%s/color/camera_info" % CAMERA
    detector = LC("detector").perform(context)
    if detector not in ("isaac", "cpu"):
        raise RuntimeError("detector must be isaac or cpu, got '%s'" % detector)
    if detector == "cpu":
        # fallback without the GPU: OpenCV tag36h11 detector, the same /tag_detections message
        actions.append(Node(package="magis_apriltag", executable="cpu_detector", name="cpu_apriltag", output="screen",
                            parameters=[{"size": tag_size, "image_topic": img, "info_topic": info,
                                         "use_sim_time": sim_time}]))
        container = None
    else:
        container = _isaac_container(img, info, width, height, tag_size, count, sim_time, LC("backends").perform(context))
    if container is not None:
        actions.append(container)
    return actions + _bridge(context, count, sim_time)


def _isaac_container(img, info, width, height, tag_size, count, sim_time, backends="CPU"):
    """Isaac ROS: rectify + AprilTag in one component container (images stay on the GPU)."""
    return ComposableNodeContainer(
        name="apriltag_container", namespace="", package="rclcpp_components", executable="component_container_mt",
        output="screen", parameters=[{"use_sim_time": sim_time}],
        composable_node_descriptions=[
            ComposableNode(
                name="rectify", package="isaac_ros_image_proc", plugin="nvidia::isaac_ros::image_proc::RectifyNode",
                parameters=[{"output_width": width, "output_height": height, "use_sim_time": sim_time}],
                remappings=[("image_raw", img), ("camera_info", info),
                            ("image_rect", "/%s/color/image_rect" % CAMERA),
                            ("camera_info_rect", "/%s/color/camera_info_rect" % CAMERA)]),
            ComposableNode(
                name="apriltag", package="isaac_ros_apriltag", plugin="nvidia::isaac_ros::apriltag::AprilTagNode",
                parameters=[{"size": tag_size, "max_tags": max(count, 1) + 4, "tile_size": 4,
                             "tag_family": "tag36h11", "backends": backends, "use_sim_time": sim_time}],
                remappings=[("image", "/%s/color/image_rect" % CAMERA),
                            ("camera_info", "/%s/color/camera_info_rect" % CAMERA),
                            ("tag_detections", "/tag_detections")]),
        ])


def _rotz(context):
    """How far the detector's tag frame is turned about the tag's z axis from the convention of core.py, in degrees.
    Measured in the simulation: Isaac ROS AprilTag reports x and y flipped (180); the OpenCV fallback follows the convention."""
    given = LC("tag_frame_rotz").perform(context)
    if given != "":
        return float(given)
    return 180.0 if LC("detector").perform(context) == "isaac" else 0.0


def _bridge(context, count, sim_time):
    """tag pose -> drone pose -> odom"""
    actions = []
    offset = [float(v) for v in LC("tag_offset").perform(context).split()]
    actions.append(Node(package="magis_apriltag", executable="tag_bridge", name="tag_bridge", output="screen",
                        parameters=[{"count": count, "tag_offset": offset, "level_only": _is(context, "level_only"),
                                     "flip_tag_z": _is(context, "flip_tag_z"), "use_sim_time": sim_time,
                                     "tag_frame_rotz_deg": _rotz(context)}]))
    if _is(context, "odom"):
        actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                            parameters=[{"count": count, "source": "pose", "input_topic": "/{name}/tag_pose",
                                         "velocity_lpf_hz": float(LC("velocity_lpf_hz").perform(context)),
                                         "use_sim_time": sim_time}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("source", default_value="realsense", description="realsense (the real D435i on USB) | sim (Gazebo camera)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("detector", default_value="isaac", description="isaac (Isaac ROS AprilTag on the GPU) | cpu (OpenCV fallback, no GPU needed)"),
        DeclareLaunchArgument("backends", default_value="CPU", description="Isaac AprilTag compute backend (VPI): CUDA | CPU"),
        DeclareLaunchArgument("count", default_value="1", description="number of drones = tag ids 1..count"),
        DeclareLaunchArgument("camera_height", default_value="4.0", description="m above the world, camera looking straight down"),
        DeclareLaunchArgument("camera_xy", default_value="", description="'x y' of the camera over the world (default 0 0)"),
        DeclareLaunchArgument("camera_yaw", default_value="", description="rad, turn the looking-down camera about the vertical (0: image up = world +x; 1.5708: image up = world +y, long image side along x)"),
        DeclareLaunchArgument("camera_file", default_value="", description="YAML xyz/rpy (default: config/camera.yaml)"),
        DeclareLaunchArgument("calibration_file", default_value="", description="YAML with xyz, rpy of ceiling_cam_link from your camera calibration; wins over camera_file / camera_height"),
        DeclareLaunchArgument("cam_pose", default_value="", description="'x y z roll pitch yaw' of ceiling_cam_link; wins over everything (the simulation uses it)"),
        DeclareLaunchArgument("resolution", default_value="1280x720x30", description="colour stream WxHxFPS (D435i: 1280x720x30, 640x480x60, ...)"),
        DeclareLaunchArgument("serial_no", default_value="", description="D435i serial number when several RealSense are plugged in"),
        DeclareLaunchArgument("tag_size", default_value="0.12", description="edge of the black tag square, m"),
        DeclareLaunchArgument("tag_offset", default_value="0.0 0.0 0.032", description="tag centre in the drone body frame, m"),
        DeclareLaunchArgument("level_only", default_value="true", description="keep position + yaw of the tag, roll = pitch = 0"),
        DeclareLaunchArgument("tag_frame_rotz", default_value="", description="deg: the detector's tag frame is turned about the tag's z axis from the convention of core.py (default: 180 for isaac, 0 for cpu)"),
        DeclareLaunchArgument("flip_tag_z", default_value="false", description="detector reports z OUT of the tag"),
        DeclareLaunchArgument("odom", default_value="true", description="also run magis_mocap: /droneK/odom, /droneK/pose, TF"),
        DeclareLaunchArgument("velocity_lpf_hz", default_value="5.0", description="velocity filter of magis_mocap (30 Hz camera: lower than mocap)"),
        OpaqueFunction(function=_setup),
    ])
