"""ArUco detection + EKF: camera images -> /camK/markers -> /droneK/odom_in.

  ros2 launch magis_aruco aruco_detect.launch.py mode:=real drones:=2     # real C920x (make aruco)
  ros2 launch magis_aruco aruco_detect.launch.py mode:=sim drones:=4      # Gazebo cameras (started by make sim_aruco)

mode:=real  reads /camK/image_raw/compressed (aruco_cameras.launch.py / make real), wall clock
mode:=sim   reads Gazebo /camK/image_raw, simulation time
Feed the result to the drones with  magis_mocap source:=odom  (/droneK/odom_in -> /droneK/odom).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def _nodes(context):
    share = get_package_share_directory("magis_aruco")
    mode = LC("mode").perform(context)
    if mode not in ("sim", "real"):
        raise RuntimeError("mode must be sim or real")
    sim = mode == "sim"
    cams = LC("cameras_file").perform(context) or os.path.join(share, "config", "cameras_%s.yaml" % mode)
    cams = os.path.expanduser(cams)
    if not os.path.isfile(cams):
        raise RuntimeError("cameras file not found: %s" % cams)
    drones = [int(d) for d in LC("drones").perform(context).split(",") if d.strip()]
    if len(drones) == 1 and LC("drones").perform(context).strip().isdigit() and int(LC("drones").perform(context)) > 1:
        drones = list(range(1, int(LC("drones").perform(context)) + 1))      # drones:=4 -> 1..4
    det_yaml = os.path.join(share, "config", "detector.yaml")
    ekf_yaml = os.path.join(share, "config", "ekf.yaml")
    marker = LC("marker_size").perform(context)
    sizes = [float(v) for v in LC("marker_sizes").perform(context).replace(" ", "").split(",") if v]
    shift = LC("info_shift_px").perform(context)      # Gazebo's own camera_info is 1 px off OpenCV's; the degrade node's is not (0)
    base = {"use_sim_time": sim, "use_camera_info": LC("use_camera_info").perform(context).lower() != "false", "camera_info_shift_px": float(shift) if shift else (-1.0 if sim else 0.0)}
    nodes = []
    from magis_aruco.geometry import load_cameras
    cal = load_cameras(cams)
    grow_cal = (cal.get("marker") or {}).get("corner_grow_px")      # measured by calibration/locate_roof_camera.py
    for idx in sorted(c["index"] for c in cal["cameras"]):       # one detector per camera in the file
        comp = LC("compressed").perform(context).lower()           # sim with the camera degrade node reads its JPEG stream, like the real run
        params = dict(base, camera_index=idx, cameras_file=cams, compressed=(comp == "true") if comp else not sim,
                      inject_latency_s=float(LC("inject_latency_s").perform(context)),
                      inject_sigma_px=float(LC("inject_sigma_px").perform(context)),
                      roi_tracking=LC("roi_tracking").perform(context).lower() == "true",
                      dictionary=LC("dictionary").perform(context) or "DICT_4X4_50",
                      corner_grow_px=float(LC("corner_grow_px").perform(context) or (0.25 if sim else (grow_cal or 0.0))),
                      draw_axes=LC("draw_axes").perform(context).lower() == "true")
        if LC("readout_s").perform(context):      # sim with the degrade node: stamps are exact, no rolling-shutter re-stamp
            params["readout_s"] = float(LC("readout_s").perform(context))
        if marker:                               # sizes for the axes drawn on the debug image (the EKF gets them below)
            params["marker_size"] = float(marker)
        if sizes:
            params["marker_size_ids"] = drones[:len(sizes)]
            params["marker_size_values"] = sizes[:len(drones)]
        nodes.append(Node(package="magis_aruco", executable="aruco_detector_node", name="detector_cam%d" % idx,
                          output="screen", parameters=[det_yaml, params]))
    ekf_params = dict(base, drones=drones, cameras_file=cams)
    if marker:
        ekf_params["marker_size"] = float(marker)
    if sizes:                                    # per-drone marker sizes [m], in the order of `drones`
        ekf_params["marker_sizes"] = sizes
        if len(sizes) != len(drones):
            print("[magis_aruco] WARNING: %d marker sizes for %d drones: the rest use marker_size" % (len(sizes), len(drones)))
    # corner noise the EKF assumes [px]: 0.6 in the report's simulation (0.5 px detector noise); Gazebo's
    # renderer gives about 1 px at the 15-20 px these markers have (measured against ground truth)
    r_px_x = LC("r_px_x").perform(context)
    if r_px_x or sim:
        ekf_params["r_px_x"] = float(r_px_x or 1.0)
    else:
        ekf_params["r_px_x"] = 1.5                # real camera: markers are only 18-60 px, be honest about the corner noise
    adaptive = LC("adaptive_q").perform(context).lower()
    ekf_params["adaptive_q"] = (adaptive == "true") if adaptive else not sim       # real: quiet when still, agile when moving
    tilt = LC("estimate_tilt").perform(context).lower()
    ekf_params["estimate_tilt"] = (tilt == "true") if tilt else not sim       # real: roll / pitch as EKF states (hand-held / tilted markers)
    cto = LC("camera_timeout_s").perform(context)
    if cto:                                                                                # no detection message for this long: stop publishing odom_filtered
        ekf_params["camera_timeout_s"] = float(cto)
    prior = LC("tilt_prior_deg").perform(context)
    ekf_params["tilt_prior_deg"] = float(prior) if prior else (0.0 if sim else 8.0)        # real: a drone is nearly level (bounded tilt, faster / surer tracking)
    ekf_params["reinit_jump_m"] = 0.0 if sim and not LC("tilt_prior_deg").perform(context) else 0.4    # real mode and the real sim profiles: refuse implausible re-inits
    blur = LC("blur_edge_gain").perform(context)
    ekf_params["blur_edge_gain"] = float(blur) if blur else (0.0 if sim else 1.5)          # real: motion blur shrinks the detected marker (measured 1.5 px per px)
    corner_bias = LC("corner_bias").perform(context)
    if corner_bias:                              # default: ekf.yaml (estimate_corner_bias: true)
        ekf_params["estimate_corner_bias"] = corner_bias == "true"
    offset = [float(v) for v in LC("world_offset").perform(context).replace(" ", "").split(",") if v]
    if offset:                                   # x,y,z [m]: published position = calibrated - offset
        if len(offset) != 3:
            raise RuntimeError("world_offset needs 3 numbers x,y,z (m), got %s" % offset)
        ekf_params["world_offset"] = offset
    att = [float(v) for v in LC("attitude_offset").perform(context).replace(" ", "").split(",") if v]
    if att:                                      # roll,pitch,yaw [deg]: published attitude = estimate - offset
        if len(att) != 3:
            raise RuntimeError("attitude_offset needs 3 numbers roll,pitch,yaw (deg), got %s" % att)
        ekf_params["attitude_offset_deg"] = att
    nodes.append(Node(package="magis_aruco", executable="aruco_ekf_node", name="aruco_ekf", output="screen",
                      parameters=[ekf_yaml, ekf_params]))
    print("[magis_aruco] %s: drones %s, cameras %s%s" % (mode, drones, cams, ", marker %s m" % marker if marker else ""))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="real", description="sim (Gazebo cameras) or real (C920x)"),
        DeclareLaunchArgument("drones", default_value="1", description="N (1..N) or a comma list: marker ids = drone numbers"),
        DeclareLaunchArgument("cameras_file", default_value="", description="default config/cameras_<mode>[_wall].yaml"),
        DeclareLaunchArgument("dictionary", default_value="", description="DICT_4X4_50 (default) or CUSTOM_3X3 (magis_aruco/marker_dict.py)"),
        DeclareLaunchArgument("world_offset", default_value="",
                              description="x,y,z [m] of the wanted world origin in the calibrated frame (published = calibrated - offset); "
                                          "live: ros2 param set /aruco_ekf world_offset \"[x, y, z]\""),
        DeclareLaunchArgument("attitude_offset", default_value="",
                              description="roll,pitch,yaw [deg] subtracted from the published attitude; "
                                          "live: ros2 param set /aruco_ekf attitude_offset_deg \"[r, p, y]\""),
        DeclareLaunchArgument("marker_size", default_value="", description="black-border side in m (default ekf.yaml 0.05)"),
        DeclareLaunchArgument("marker_sizes", default_value="", description="per-drone marker sides in m, comma list in the order of `drones` "
                              "(e.g. 0.06,0.05,0.04); empty = marker_size for all"),
        DeclareLaunchArgument("inject_latency_s", default_value="0.0", description="sim: delay the detections"),
        DeclareLaunchArgument("inject_sigma_px", default_value="0.0", description="sim: add corner pixel noise"),
        DeclareLaunchArgument("roi_tracking", default_value="true",
                              description="search near the last detection (full frame every 10th); false for aruco_extrinsics"),
        DeclareLaunchArgument("r_px_x", default_value="", description="EKF corner noise [px] (default ekf.yaml 0.6; sim 1.0)"),
        DeclareLaunchArgument("adaptive_q", default_value="",
                              description="true / false: process noise follows the motion (still marker = much less jitter); default real true, sim false"),
        DeclareLaunchArgument("tilt_prior_deg", default_value="", description="EKF: roll / pitch revert to level with this stationary sigma [deg] (default real 8, sim 0 = free)"),
        DeclareLaunchArgument("blur_edge_gain", default_value="", description="EKF: marker edge loss per px of motion blur (default real 1.5, sim 0 = off)"),
        DeclareLaunchArgument("camera_timeout_s", default_value="", description="EKF camera watchdog [s] (default 0.3; an overloaded simulation with many drones needs more)"),
        DeclareLaunchArgument("compressed", default_value="", description="true: read /camK/image_raw/compressed (default: real true, sim false)"),
        DeclareLaunchArgument("use_camera_info", default_value="true", description="false: K from the cameras file, not from /camK/camera_info"),
        DeclareLaunchArgument("info_shift_px", default_value="", description="shift of camera_info's principal point [px] (default: sim -1, real 0)"),
        DeclareLaunchArgument("readout_s", default_value="", description="rolling-shutter readout used to re-stamp detections (default: detector.yaml 0.030)"),
        DeclareLaunchArgument("draw_axes", default_value="true",
                              description="draw each marker's x (red) y (green) z (blue) axes on /camK/debug_image"),
        DeclareLaunchArgument("corner_grow_px", default_value="",
                              description="grow every detected marker edge by this many px (default: sim 0.25 = Gazebo's rendering bias, real 0)"),
        DeclareLaunchArgument("estimate_tilt", default_value="",
                              description="true / false: roll / pitch are EKF states (a tilted marker no longer biases depth / gets rejected); default real true, sim false"),
        DeclareLaunchArgument("corner_bias", default_value="",
                              description="true / false: the EKF estimates the residual detector corner bias (z accuracy); default ekf.yaml (on)"),
        OpaqueFunction(function=_nodes),
    ])
