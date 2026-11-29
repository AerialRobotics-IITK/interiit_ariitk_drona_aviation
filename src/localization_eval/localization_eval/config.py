"""config/eval.yaml, strict: a missing key stops the node with a message (no hidden defaults)."""
import os

import yaml

REQUIRED = {
    "topics": ["ekf", "ekf_diag", "raw", "truth", "error_prefix", "stats", "imu", "attitude"],
    "truth": ["source", "drone_body", "body_to_base_m", "body", "pose_topic", "velocity_topic", "velocity_timeout", "gazebo_topic", "extrinsics_file",
              "use_time_offset", "marker_dz", "camera_body", "camera_motion_warn_m"],
    "compare": ["max_truth_gap_s", "warmup_s"],
    "live": ["window_s", "refresh_hz", "imu_window"],
}


def load(path):
    path = os.path.expanduser(path)
    with open(path) as f:
        cfg = yaml.safe_load(f) or {}
    problems = []
    for section, keys in REQUIRED.items():
        for k in keys:
            if k not in (cfg.get(section) or {}):
                problems.append("%s.%s" % (section, k))
    if "stats_period_s" not in cfg:
        problems.append("stats_period_s")
    if problems:
        raise RuntimeError("%s: missing %s" % (path, ", ".join(problems)))
    if cfg["truth"]["source"] not in ("mocap_drone", "mocap", "gazebo"):
        raise RuntimeError("%s: truth.source must be mocap_drone, mocap or gazebo" % path)
    return cfg


def topic(pattern, k, **kw):
    return pattern.format(k=k, **kw)


def resolve_path(path, base=None):
    """Relative paths are relative to the repository (MAGIS_WS)."""
    path = os.path.expanduser(path)
    return path if os.path.isabs(path) else os.path.join(base or os.environ.get("MAGIS_WS", os.getcwd()), path)
