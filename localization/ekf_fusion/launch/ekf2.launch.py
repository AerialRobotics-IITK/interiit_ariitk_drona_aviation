"""ekf_fusion: the ekf2 filters (one process per drone and mode) + recorder.

  ros2 launch ekf_fusion ekf2.launch.py drones:=1,2,3,4 modes:=px4 use_sim_time:=true \
      imu_rate:=100 cameras_file:=~/.magis/sitl/cameras_sim.yaml record:=~/.magis/ekf2/run1

  modes         comma list: px4 (camera = per-frame PnP of the markers topic). Node /droneK/ekf2_<mode>, output
                /ekf2/droneK/odom.
  imu_rate      [Hz] must equal magisros' imu_rate: sets imu.nominal_rate
  cameras_file  aruco_detection cameras_*.yaml: the camera poses for the px4 mode's PnP
  record        folder for the CSV recording (ekf2_recorder, one process per drone); empty = no recording
  faults        a faults YAML used INSTEAD of config/localization/ekf_fusion/faults.yaml (fault experiments); empty = config/localization/ekf_fusion/faults.yaml
  profile       an extra YAML layered on top of everything (e.g. the real-drone delays); empty = none

WHY ONE DICT (as magis_swarm_control): on Foxy a node given a wildcard YAML AND a parameter dict silently drops the
YAML. So this file reads config/*.yaml itself, applies the mode's section of modes.yaml (modes.<mode>.X -> X, the
same rule as ekf2_replay's applyMode), layers profile and the launch arguments on top, and hands each node ONE flat
dict. The nodes have no defaults: a missing or unknown key stops them (utils/param_reader).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "ekf_fusion"
MODES = ("px4",)
EKF2_FILES = ["ekf2.yaml", "modes.yaml", "node.yaml"]       # + faults.yaml (or faults:=)


def _flatten(prefix, value, out):
    """{'a': {'b': 1}} -> {'a.b': 1}: ROS parameter names are dotted."""
    if isinstance(value, dict):
        for key, sub in value.items():
            _flatten(prefix + "." + key if prefix else key, sub, out)
    else:
        out[prefix] = value


def read_yaml(path):
    """All ros__parameters of a YAML (any node key), flattened."""
    with open(os.path.expanduser(path)) as handle:
        doc = yaml.safe_load(handle) or {}
    flat = {}
    for node_entry in doc.values():
        if isinstance(node_entry, dict):
            _flatten("", node_entry.get("ros__parameters", {}), flat)
    return flat


def apply_mode(params, mode):
    """modes.<mode>.X replaces X; every modes.* key is removed (C++: io/yaml_params applyMode)."""
    own = "modes.%s." % mode
    out = {k: v for k, v in params.items() if not k.startswith("modes.")}
    found = False
    for k, v in params.items():
        if k.startswith(own):
            out[k[len(own):]] = v
            found = True
    if not found:
        raise RuntimeError("ekf_fusion: config/modes.yaml has no section for mode '%s'" % mode)
    return out


def camera_params(cameras_file):
    """pnp.camera_* from aruco_detection's cameras_*.yaml (the calibrated camera poses)."""
    from aruco_detection.geometry import load_cameras
    cams = load_cameras(os.path.expanduser(cameras_file))["cameras"]
    return {"pnp.camera_indices": [int(c["index"]) for c in cams],
            "pnp.camera_R_wc": [float(v) for c in cams for v in c["R_wc"].ravel()],
            "pnp.camera_c": [float(v) for c in cams for v in c["c"]]}


def _spawn(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)          # noqa: E731
    share = os.path.join(get_package_share_directory("magis_config"), "localization", "ekf_fusion")   # the YAMLs of this package
    cfg = lambda name: os.path.join(share, name)                     # noqa: E731
    drones = [int(v) for v in arg("drones").split(",") if v.strip()]
    modes = [m.strip() for m in arg("modes").split(",") if m.strip()]
    bad = [m for m in modes if m not in MODES]
    if bad:
        raise RuntimeError("ekf_fusion: unknown ekf2 mode(s) %s, use %s" % (bad, ", ".join(MODES)))
    sim = arg("use_sim_time").lower() == "true"

    base = {}
    for name in EKF2_FILES:
        base.update(read_yaml(cfg(name)))
    base.update(read_yaml(arg("faults") or cfg("faults.yaml")))
    if arg("profile"):
        base.update(read_yaml(arg("profile")))
    if arg("override"):
        base.update(read_yaml(arg("override")))           # last word: the settings of one experiment (make replay SET=...)
    if arg("imu_rate"):
        base["imu.nominal_rate"] = float(arg("imu_rate"))
    if arg("tof"):
        base["tof.enabled"] = arg("tof").lower() == "true"
    if arg("cameras_file"):
        base.update(camera_params(arg("cameras_file")))
    if arg("marker_size"):
        base["pnp.marker_size"] = float(arg("marker_size"))      # the printed black square [m] (empty: node.yaml)
    base["use_sim_time"] = sim

    actions = []
    for mode in modes:
        params = apply_mode(base, mode)
        params["node.mode"] = mode
        for d in drones:
            actions.append(Node(package=PACKAGE, executable="ekf2_node", name="ekf2_" + mode, namespace="drone%d" % d,
                                output="screen", respawn=False, emulate_tty=True,
                                parameters=[dict(params, **{"node.drones": [d]})]))
    if arg("record"):
        out_dir = os.path.expanduser(arg("record"))
        os.makedirs(out_dir, exist_ok=True)
        rec = read_yaml(cfg("recorder.yaml"))
        for d in drones:
            actions.append(Node(package=PACKAGE, executable="ekf2_recorder", name="ekf2_recorder",
                                namespace="drone%d" % d, output="screen",
                                parameters=[dict(rec, **{"recorder.drones": [d], "recorder.modes": modes or ["none"],
                                                        "recorder.out_dir": out_dir, "use_sim_time": sim})]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("drones", default_value="1"),
        DeclareLaunchArgument("modes", default_value="px4"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("imu_rate", default_value="", description="Hz, = magisros imu_rate (empty: YAML)"),
        DeclareLaunchArgument("cameras_file", default_value="", description="aruco_detection cameras_*.yaml (px4 mode)"),
        DeclareLaunchArgument("tof", default_value="", description="true | false: use the ToF range of /droneK/magisros/tof (empty: the YAML)"),
        DeclareLaunchArgument("record", default_value="", description="recording folder (empty: no recording)"),
        DeclareLaunchArgument("faults", default_value="", description="faults YAML instead of config/localization/ekf_fusion/faults.yaml"),
        DeclareLaunchArgument("profile", default_value="", description="extra YAML layered on top"),
        DeclareLaunchArgument("marker_size", default_value="", description="printed marker side [m] for the PnP (empty: node.yaml pnp.marker_size)"),
        DeclareLaunchArgument("override", default_value="", description="a last YAML layered over everything (an experiment's settings)"),
        OpaqueFunction(function=_spawn),
    ])
