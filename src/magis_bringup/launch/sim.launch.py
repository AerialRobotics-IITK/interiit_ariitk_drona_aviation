"""Gazebo Classic + N x (MagisV2 SITL + magisros).

  ros2 launch magis_bringup sim.launch.py count:=4
  ros2 launch magis_bringup sim.launch.py count:=1 gui:=false

  ros2 launch magis_bringup sim.launch.py count:=10 world:=magis_empty

Drone i (0-based) is /drone<i+1>:
  model drone<i+1> on a grid centred on the world origin (ceil(sqrt(N)) columns,
  `spacing` apart), MagisPlugin on udp 9002+10i
  magis_sitl -I i (MSP tcp 5761+10i), eeprom in <run_dir>/I<i>/
  magisros in namespace /drone<i+1>  (/drone<i+1>/magisros/state, cmd/arming, ...)
  magis_mocap (source gazebo): /drone<i+1>/odom, /drone<i+1>/pose, TF world -> drone<i+1>/base_link
<run_dir>/swarm.yaml lists every drone's spawn position and ports.

With cameras:=true (make sim_aruco) the same simulation also gets two C920x Gazebo cameras on the ceiling of the
3 x 3 x 3 m aruco_room, an ArUco marker on every drone, and the magis_aruco detection + EKF
(/droneK/odom_in). odom_source:=aruco (default with cameras) then feeds the drones' /droneK/odom from the
cameras; odom_source:=gazebo keeps the Gazebo ground truth as /droneK/odom and runs the cameras in
shadow. aruco_eval compares /droneK/odom_in with /droneK/gz/odom either way.

  ros2 launch magis_bringup sim.launch.py count:=2 cameras:=true
  ros2 launch magis_bringup sim.launch.py count:=1 cameras:=true odom_source:=gazebo
"""
import importlib.util
import math
import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _true(name, context):
    return LaunchConfiguration(name).perform(context).lower() in ("1", "true", "yes", "on")


def _profile(context):
    """The camera profile (camera_error_c920.yaml) chosen by cam_profile:=. `ideal` has degrade false: Gazebo's own picture, the EKF knows the camera."""
    name = LaunchConfiguration("cam_profile").perform(context) or "real_calibrated"
    path = os.path.join(get_package_share_directory("magis_aruco"), "config", "camera_error_c920.yaml")
    with open(path) as f:
        doc = yaml.safe_load(f)
    if name not in doc["profiles"]:
        raise RuntimeError("cam_profile must be one of %s (got '%s')" % (", ".join(doc["profiles"]), name))
    return dict(doc, name=name, **doc["profiles"][name])


def _rot_vec(deg):
    """Rotation matrix of a small rotation vector [deg]."""
    import numpy as np
    w = np.radians(deg)
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3)
    k = w / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def _cameras(context, run_dir, count):
    """Gazebo C920x camera + magis_aruco detection / EKF / evaluation. Returns launch actions.

    BOTH methods use the calibrated camera of the real room: the fitted lens (fx 1415.7, principal point 966.6 / 509.9) and the calibrated
    roof pose (camera_error_c920.yaml). They differ in what happens after Gazebo renders it:
      cam_profile ideal   (make sim_aruco)       Gazebo's sharp picture straight to the detector, the EKF is told the exact lens and pose.
      cam_profile real_*  (make sim_aruco_real)  the picture goes through the camera degrade node (motion blur, softness, noise, dropped frames,
                          latency) and the detector / EKF are given the BELIEF lens and roof pose (nominal lens for real_uncalibrated,
                          a calibration's result for real_calibrated), the detector and EKF run in their real-mode configuration.
    cameras_file:= overrides the roof pose (and nothing else)."""
    import numpy as np
    import xacro
    from magis_aruco.geometry import gazebo_camera_rpy, load_cameras
    share = get_package_share_directory("magis_aruco")
    prof = _profile(context)
    real = bool(prof.get("degrade"))
    real_cfg = os.path.join(share, "config", "cameras_real.yaml")
    given = os.path.expanduser(LaunchConfiguration("cameras_file").perform(context))
    with open(given or real_cfg) as f:
        doc = yaml.safe_load(f)
    with open(real_cfg) as f:
        nominal = yaml.safe_load(f)["intrinsics"]
    t = prof["lens"]["truth"]
    intr = {"width": nominal["width"], "height": nominal["height"], "fx": t["fx"], "cx": t["cx"], "cy": t["cy"]}      # the fitted real lens
    rp = prof["roof_pose"]
    if given:                                                  # an explicit camera file keeps its pose
        cams_spec = [{k: v for k, v in c.items() if k not in ("intrinsics_file", "intrinsics")} for c in doc["cameras"]]
    else:                                                      # default: the calibrated roof pose, corrected for the lens it was computed with
        k = t["fx"] / rp["calibration_fx"]
        cams_spec = [{"index": 1, "name": "cam1", "position": [float(v) * k for v in rp["position"]], "R_wc": [float(v) for v in rp["R_wc"]]}]
    print("[magis_bringup] simulated camera: %s, lens fx %.1f cx %.1f cy %.1f, profile %s" % (
        given or "calibrated roof pose", t["fx"], t["cx"], t["cy"], prof["name"]))
    cfg_run = os.path.join(run_dir, "cameras_sim.yaml")       # what the detector / EKF are told
    cfg_truth = os.path.join(run_dir, "cameras_truth.yaml")   # what Gazebo renders
    with open(cfg_truth if real else cfg_run, "w") as f:
        yaml.safe_dump({"intrinsics": intr, "cameras": cams_spec}, f, sort_keys=False)
    cams = load_cameras(cfg_truth if real else cfg_run)["cameras"]
    if real:                                                  # BELIEF: lens + roof pose as the real calibration gives them
        lens = prof["lens"][prof["belief_lens"]]
        pe = prof["pose_error"]
        bel = []
        for c in cams:
            R = np.asarray(c["R_wc"], float)
            pos = np.asarray(c["c"], float)
            if prof["belief_pose"] == "as_calibrated":         # the calibration output as it is (nominal-lens pose) when the default pose is used
                if not given:
                    pos, R = np.asarray(rp["position"], float), np.asarray(rp["R_wc"], float).reshape(3, 3)
                else:
                    pos = pos * np.array([1.0, 1.0, prof["lens"]["nominal"]["fx"] / prof["lens"]["truth"]["fx"]])
            else:
                pos = pos + np.asarray(pe["position_m"], float)
                R = _rot_vec(pe["rotation_deg"]) @ R
            bel.append({"index": c["index"], "name": c["name"], "position": [float(v) for v in pos],
                        "R_wc": [float(v) for v in R.ravel()]})
            print("[magis_bringup] %s belief: fx %.1f cx %.1f cy %.1f, roof (%.3f, %.3f, %.3f) m (truth %.3f, %.3f, %.3f)" % (
                c["name"], lens["fx"], lens["cx"], lens["cy"], *pos, *c["c"]))
        with open(cfg_run, "w") as f:
            yaml.safe_dump({"intrinsics": {"width": nominal["width"], "height": nominal["height"], "fx": lens["fx"], "cx": lens["cx"],
                                           "cy": lens["cy"]}, "cameras": bel}, f, sort_keys=False)
    xacro_file = os.path.join(get_package_share_directory("magis_gazebo"), "models", "c920_camera", "model.sdf.xacro")
    actions = []
    for c in cams:
        name = c["name"]
        mappings = {"name": name, "width": str(c["width"]), "height": str(c["height"]),
                    "fps": LaunchConfiguration("cam_fps").perform(context),
                    "hfov": str(2 * math.atan(c["width"] / 2.0 / c["K"][0, 0])),
                    "lens": "1", "fx": str(c["K"][0, 0]), "cx": str(c["K"][0, 2] + 0.5), "cy": str(c["K"][1, 2] + 0.5)}   # Gazebo renders the true lens
        if real:                                              # the degrade node reads /<name>_gz, adds the measured noise and publishes /<name>
            mappings.update(topic=name + "_gz", noise="0")
        sdf = xacro.process_file(xacro_file, mappings=mappings).toxml()
        path = os.path.join(run_dir, name + ".sdf")
        with open(path, "w") as f:
            f.write(sdf)
        x, y, z = c["position"]
        roll, pitch, yaw = gazebo_camera_rpy(c["R_wc"])
        print("[magis_bringup] %s (roof): (%.3f, %.3f, %.3f), rpy (%.1f, %.1f, %.1f) deg" % (
            name, x, y, z, math.degrees(roll), math.degrees(pitch), math.degrees(yaw)))
        actions.append(Node(package="gazebo_ros", executable="spawn_entity.py", name="spawn_" + name, output="log",
                            arguments=["-entity", name, "-file", path, "-timeout", "120", "-x", str(x), "-y", str(y),
                                       "-z", str(z), "-R", str(roll), "-P", str(pitch), "-Y", str(yaw)]))
        if real:
            r = dict(prof["realism"])
            r.pop("floor_level", None)
            actions.append(Node(package="magis_aruco", executable="aruco_camera_degrade_node", name="camera_degrade_" + name, output="screen",
                                parameters=[dict(r, use_sim_time=True, camera_index=int(c["index"]), cameras_truth_file=cfg_truth,
                                                 cameras_belief_file=cfg_run, drones=list(range(1, count + 1)),
                                                 marker_size=float(LaunchConfiguration("marker_size").perform(context)) * prof["marker"]["print_scale"],
                                                 latency_s=float(LaunchConfiguration("cam_latency_s").perform(context) or prof["timing"]["pipeline_latency_s"]),
                                                 frame_drop_prob=float(LaunchConfiguration("cam_drop").perform(context) or prof["timing"]["frame_drop_prob"]))]))
    aruco_launch = os.path.join(share, "launch", "aruco_detect.launch.py")
    args = {
        "camera_timeout_s": LaunchConfiguration("cam_timeout").perform(context),
        "mode": "sim", "drones": ",".join(str(i + 1) for i in range(count)), "cameras_file": cfg_run,
        "marker_size": LaunchConfiguration("marker_size").perform(context),
        "dictionary": "CUSTOM_3X3" if LaunchConfiguration("marker_dict").perform(context) == "3x3" else "DICT_4X4_50",
        "inject_latency_s": LaunchConfiguration("inject_latency_s").perform(context),
        "inject_sigma_px": LaunchConfiguration("inject_sigma_px").perform(context),
        "corner_grow_px": LaunchConfiguration("corner_grow_px").perform(context),
        "corner_bias": LaunchConfiguration("corner_bias").perform(context),
        "r_px_x": LaunchConfiguration("r_px_x").perform(context)}
    if real:                                                  # the detector and EKF run as on the real drones
        args.update(info_shift_px="0.0", readout_s="0.0", adaptive_q=LaunchConfiguration("ekf_adaptive_q").perform(context) or "true",
                    estimate_tilt=LaunchConfiguration("ekf_tilt").perform(context) or "true", compressed="true",
                    tilt_prior_deg=LaunchConfiguration("ekf_tilt_prior").perform(context) or "8.0",
                    blur_edge_gain=LaunchConfiguration("ekf_blur_gain").perform(context) or "1.5",
                    inject_sigma_px=args["inject_sigma_px"] if float(args["inject_sigma_px"] or 0) else str(prof["marker"]["corner_jitter_px"]),
                    corner_grow_px=args["corner_grow_px"] or str(prof["marker"]["corner_grow_px"]),
                    r_px_x=args["r_px_x"] or "1.5")
    else:                                                     # Gazebo's camera_info would give the wrong principal point for a rendered lens
        args.update(use_camera_info="false", info_shift_px="0.0", readout_s="0.0")
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(aruco_launch), launch_arguments=args.items()))
    if _true("aruco_eval", context):
        actions.append(Node(package="magis_aruco", executable="aruco_eval_node", name="aruco_eval", output="screen",
                            parameters=[{"use_sim_time": True, "drones": list(range(1, count + 1)),
                                         "report_period": 10.0}]))
    return actions



def _spawn_with_retry(name, sdf_path, x, y, tries=4):
    """spawn_entity.py for one drone; if it exits with an error (the /spawn_entity service was not found in time, which
    happens now and then with UDP discovery) start it again, up to `tries` times."""
    spawner = Node(package="gazebo_ros", executable="spawn_entity.py", name="spawn_" + name, output="log",
                   arguments=["-entity", name, "-file", sdf_path, "-timeout", "120",
                              "-x", str(x), "-y", str(y), "-z", "0.02"])

    def on_exit(event, ctx):
        if not event.returncode:
            return []
        if tries <= 1:
            return [LogInfo(msg="[magis_bringup] ERROR: spawning %s failed (exit %s); this drone is missing" % (
                name, event.returncode))]
        return [LogInfo(msg="[magis_bringup] spawning %s failed (exit %s): retrying" % (name, event.returncode))] + \
            _spawn_with_retry(name, sdf_path, x, y, tries - 1)
    return [spawner, RegisterEventHandler(OnProcessExit(target_action=spawner, on_exit=on_exit))]


def _drones(context):
    count = int(LaunchConfiguration("count").perform(context))
    spacing = float(LaunchConfiguration("spacing").perform(context))
    run_dir = os.path.expanduser(LaunchConfiguration("run_dir").perform(context))
    sitl_bin = LaunchConfiguration("sitl_bin").perform(context)
    with_ros = LaunchConfiguration("magisros").perform(context).lower() == "true"
    plugins = [p.strip() for p in LaunchConfiguration("plugins").perform(context).split(",") if p.strip()]
    drift = LaunchConfiguration("drift").perform(context).lower() in ("1", "true", "yes", "on")
    magisros_params = {"plugin_allowlist": plugins} if plugins else {}

    model = LaunchConfiguration("model").perform(context)
    hw_file = LaunchConfiguration("hardware").perform(context) or None
    render = _render_module().render
    cameras = _true("cameras", context)
    odom_source = LaunchConfiguration("odom_source").perform(context) or ("aruco" if cameras else "gazebo")
    if odom_source not in ("gazebo", "aruco"):
        raise RuntimeError("odom_source must be gazebo or aruco (got '%s')" % odom_source)
    if odom_source == "aruco" and not cameras:
        raise RuntimeError("odom_source:=aruco needs cameras:=true")
    prof = _profile(context) if cameras else None
    print_scale = prof["marker"]["print_scale"] if prof and prof.get("degrade") else 1.0      # the real print is ~2.8 % under the configured size
    aruco = {"enabled": True, "size": float(LaunchConfiguration("marker_size").perform(context)) * print_scale} if cameras else None
    if aruco:
        aruco["dict"] = LaunchConfiguration("marker_dict").perform(context)
    if aruco and LaunchConfiguration("marker_yaw").perform(context):
        aruco["yaw"] = float(LaunchConfiguration("marker_yaw").perform(context))      # else hardware.yaml
    print("[magis_bringup] model: %s, hardware profile: %s" % (model, hw_file or "<model>/hardware.yaml"))

    if not os.path.isfile(sitl_bin):
        raise RuntimeError("magis_sitl not found at '%s' (run: make build)" % sitl_bin)
    max_count = int(LaunchConfiguration("max_count").perform(context))
    if not 1 <= count <= max_count:
        raise RuntimeError("count must be 1..%d (got %d); tested range is 1-10, raise max_count to go beyond"
                           % (max_count, count))

    cx, cy = [float(v) for v in LaunchConfiguration("spawn_center").perform(context).split(",")]
    actions = []
    manifest = {"world_frame": "world", "count": count, "spacing": spacing, "drift": drift,
                "cameras": cameras, "odom_source": odom_source, "drones": []}
    for i, (x, y) in enumerate((round(gx + cx, 3), round(gy + cy, 3)) for gx, gy in grid(count, spacing)):
        name = "drone%d" % (i + 1)
        inst_dir = os.path.join(run_dir, "I%d" % i)
        os.makedirs(inst_dir, exist_ok=True)
        sdf, hw = render(model, i, name, hw_file, drift, aruco)
        hw_drift = hw["drift_enabled"]
        if hw_drift:
            d = hw["drift"]
            print("[magis_bringup] %s drift: accel bias %s m/s2, gyro bias %s rad/s, thrust scale %s, wind %s m/s" % (
                name, d["imu"]["accel_bias"], d["imu"]["gyro_bias"], d["motors"]["thrust_scale"], d["wind"]["mean"]))
        sdf_path = os.path.join(inst_dir, name + ".sdf")
        with open(sdf_path, "w") as f:
            f.write(sdf)

        # Gazebo spawns one model at a time (and pauses physics for each): stagger the
        # spawners and give them a long timeout, or the last ones of a big swarm can give up
        # waiting for /spawn_entity.
        actions.append(TimerAction(period=0.5 * i, actions=_spawn_with_retry(name, sdf_path, x, y)))
        actions.append(ExecuteProcess(
            cmd=[sitl_bin, "-I", str(i), "--sim", "json", "--status", "0",
                 "--eeprom", os.path.join(inst_dir, "eeprom.bin")],
            cwd=inst_dir, name="sitl_" + name, output="screen"))
        if with_ros:
            actions.append(Node(package="magisros", executable="magisros_node", name="magisros", namespace=name,
                                output="screen",
                                parameters=[dict(magisros_params, fcu_url="tcp://127.0.0.1:%d" % (5761 + 10 * i)), {
                                             "use_sim_time": True}]))
        manifest["drones"].append({"name": name, "instance": i, "spawn": [x, y, 0.0],
                                   "airframe": hw["airframe"], "drift": hw["drift"] if hw_drift else None,
                                   "msp": "tcp://127.0.0.1:%d" % (5761 + 10 * i), "physics_udp": 9002 + 10 * i})
        print("[magis_bringup] %s: spawn (%.1f, %.1f)  MSP tcp://127.0.0.1:%d  physics udp 9002+10*%d" % (
            name, x, y, 5761 + 10 * i, i))
    actions.append(Node(package="magisros", executable="magis_mocap", name="magis_mocap", output="screen",
                        parameters=[{"count": count, "source": "odom" if odom_source == "aruco" else "gazebo",
                                     "use_sim_time": True}]))
    if cameras:
        actions.extend(_cameras(context, run_dir, count))
        print("[magis_bringup] cameras: /droneK/odom comes from %s" % (
            "the ArUco cameras (/droneK/odom_in)" if odom_source == "aruco" else "Gazebo truth (cameras run in shadow)"))
    with open(os.path.join(run_dir, "swarm.yaml"), "w") as f:
        yaml.safe_dump(manifest, f, sort_keys=False)
    # spawn after gzserver is up
    return [TimerAction(period=3.0, actions=actions)]


def _render_module():
    """magis_gazebo's render_model.py (installed as a script): one drone's SDF + hardware profile."""
    path = os.path.join(get_package_prefix("magis_gazebo"), "lib", "magis_gazebo", "render_model.py")
    spec = importlib.util.spec_from_file_location("magis_render_model", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def grid(count, spacing):
    """Spawn positions: ceil(sqrt(N)) columns, centred on the world origin."""
    cols = int(math.ceil(math.sqrt(count)))
    rows = int(math.ceil(count / cols))
    return [(round(((i % cols) - (cols - 1) / 2.0) * spacing, 3), round(((i // cols) - (rows - 1) / 2.0) * spacing, 3))
            for i in range(count)]


def _world(context):
    """world:=<name> (a world in magis_gazebo/worlds) or a path. Default: mocap_arena, aruco_room with cameras."""
    w = LaunchConfiguration("world").perform(context) or ("aruco_room" if _true("cameras", context) else "mocap_arena")
    if os.path.sep not in w:
        w = os.path.join(get_package_share_directory("magis_gazebo"), "worlds",
                         w if w.endswith(".world") else w + ".world")
    if not os.path.isfile(w):
        raise RuntimeError("world not found: %s" % w)
    gazebo_ros = get_package_share_directory("gazebo_ros")
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
                                     launch_arguments={
                                         "world": w, "verbose": "true",
                                         # /clock at 200 Hz instead of 10 (config/gazebo.yaml)
                                         "extra_gazebo_args": "--ros-args --params-file " + os.path.join(
                                             get_package_share_directory("magis_bringup"), "config", "gazebo.yaml"),
                                     }.items())]


def generate_launch_description():
    gazebo_ros = get_package_share_directory("gazebo_ros")
    fw = os.environ.get("MAGIS_FW", os.path.expanduser("~/MagisV2"))
    sitl_default = os.environ.get("MAGIS_SITL_BIN", os.path.join(fw, "Build", "SITL", "magis_sitl"))

    gui = LaunchConfiguration("gui")
    return LaunchDescription([
        DeclareLaunchArgument("count", default_value="1", description="number of drones, 1..max_count"),
        DeclareLaunchArgument("max_count", default_value="10", description="upper limit for count (tested: 10)"),
        DeclareLaunchArgument("spacing", default_value="1.0", description="metres between drones on the grid"),
        DeclareLaunchArgument("spawn_center", default_value="0,0",
                              description="x,y of the centre of the spawn grid in the world frame [m]"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value="",
                              description="world name in magis_gazebo/worlds (mocap_arena, magis_empty, aruco_room) or a path; "
                                          "default mocap_arena, aruco_room with cameras:=true"),
        DeclareLaunchArgument("cameras", default_value="false",
                              description="two Gazebo C920x cameras + ArUco markers + magis_aruco (make sim_aruco)"),
        DeclareLaunchArgument("odom_source", default_value="",
                              description="gazebo = /droneK/odom is Gazebo ground truth (default); aruco = from the cameras "
                                          "(default with cameras:=true; gazebo then runs the cameras in shadow)"),
        DeclareLaunchArgument("marker_size", default_value="0.05", description="cameras: marker black-border side [m]"),
        DeclareLaunchArgument("cameras_file", default_value="", description="cameras: camera pose file (default config/cameras_real.yaml; e.g. calibration/output/cameras_calibrated.yaml)"),
        DeclareLaunchArgument("marker_dict", default_value="4x4", description="cameras: marker family, 4x4 (DICT_4X4_50) or 3x3 (custom, bigger cells)"),
        DeclareLaunchArgument("marker_yaw", default_value="", description="cameras: yaw of the marker texture plane [rad] (default hardware.yaml aruco.yaw)"),
        DeclareLaunchArgument("cam_fps", default_value="30", description="cameras: Gazebo camera rate"),
        DeclareLaunchArgument("cam_timeout", default_value="", description="cameras: EKF camera watchdog [s] (default 0.3; raise it for many drones on a loaded machine)"),
        DeclareLaunchArgument("cam_latency_s", default_value="", description="real profiles: pipeline latency [s] (default camera_error_c920.yaml)"),
        DeclareLaunchArgument("cam_drop", default_value="", description="real profiles: frame drop probability (default camera_error_c920.yaml)"),
        DeclareLaunchArgument("ekf_adaptive_q", default_value="", description="real profiles: EKF adaptive process noise true|false (default true)"),
        DeclareLaunchArgument("ekf_tilt", default_value="", description="real profiles: EKF roll / pitch states true|false (default true)"),
        DeclareLaunchArgument("ekf_tilt_prior", default_value="", description="real profiles: EKF level prior sigma [deg] (default 8, 0 = free)"),
        DeclareLaunchArgument("ekf_blur_gain", default_value="", description="real profiles: EKF blur edge-loss gain (default 1.5, 0 = off)"),
        DeclareLaunchArgument("cam_profile", default_value="real_calibrated",
                              description="cameras: ideal (Gazebo pinhole, as before) | real_uncalibrated (real C920x, nominal lens given to the EKF) | "
                                          "real_calibrated (real C920x, calibrated lens): magis_aruco/config/camera_error_c920.yaml"),
        DeclareLaunchArgument("aruco_eval", default_value="true", description="cameras: compare odom_in with Gazebo truth"),
        DeclareLaunchArgument("corner_grow_px", default_value="", description="cameras: detector corner bias compensation [px] (default: sim value of magis_aruco)"),
        DeclareLaunchArgument("r_px_x", default_value="", description="cameras: EKF corner noise [px] (default: sim value of magis_aruco)"),
        DeclareLaunchArgument("corner_bias", default_value="", description="cameras: true / false = EKF estimates the residual corner bias (default: ekf.yaml)"),
        DeclareLaunchArgument("inject_latency_s", default_value="0.0", description="cameras: add detection latency [s]"),
        DeclareLaunchArgument("inject_sigma_px", default_value="0.0", description="cameras: add corner pixel noise [px]"),
        DeclareLaunchArgument("run_dir", default_value="~/.magis/sitl"),
        DeclareLaunchArgument("sitl_bin", default_value=sitl_default),
        DeclareLaunchArgument("magisros", default_value="true"),
        DeclareLaunchArgument("model", default_value="magis_x2",
                              description="model folder in magis_gazebo/models (model.sdf.xacro + hardware.yaml)"),
        DeclareLaunchArgument("hardware", default_value="",
                              description="hardware profile YAML (default <model>/hardware.yaml)"),
        DeclareLaunchArgument("drift", default_value="true",
                              description="drift model: sensor bias/noise, motor mismatch, wind (false = ideal drones)"),
        DeclareLaunchArgument("plugins", default_value="",
                              description="magisros plugins, comma separated (empty = default set, without pluto_compat: add it to use drone_command)"),
        OpaqueFunction(function=_world),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzclient.launch.py")),
                                 condition=IfCondition(gui)),
        OpaqueFunction(function=_drones),
    ])
