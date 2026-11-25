"""The settings of the camera driver: config/camera_driver.yaml -> mode, executable and ROS parameters (no ROS imports)."""
import yaml

MODES = {"usb": "camera_driver_node", "browser": "browser_camera_driver_node"}

COMMON = ("camera_index", "topic_prefix", "intrinsics_file", "hfov_deg", "width", "height", "fps", "latency_s", "exposure_s",
          "jpeg_quality", "publish_raw", "strict")
SECTION = {
    "usb": ("device", "fourcc", "apply_uvc", "focus_absolute", "exposure_time_absolute", "gain", "power_line_frequency",
            "sharpness", "uvc_controls"),
    "browser": ("host", "port", "exposure_time_absolute"),
}


def load(path):
    with open(path) as f:
        cfg = (yaml.safe_load(f) or {}).get("camera_driver")
    if not isinstance(cfg, dict):
        raise ValueError("%s: no `camera_driver:` section" % path)
    return cfg


def _coerce(text, like):
    """An override given as text -> the type of the value it replaces."""
    if isinstance(like, bool):
        return str(text).lower() in ("1", "true", "yes", "on")
    if isinstance(like, int):
        return int(text)
    if isinstance(like, float):
        return float(text)
    return str(text)


def parameters(cfg, mode="", overrides=None):
    """-> (mode, executable, parameter dict of that node). `mode` empty = cfg["mode"]; `overrides` {key: text} replace values."""
    mode = mode or cfg.get("mode", "usb")
    if mode not in MODES:
        raise ValueError("mode must be one of %s (got '%s')" % (", ".join(sorted(MODES)), mode))
    allowed = set(COMMON) | set(SECTION[mode])
    section = cfg.get(mode) or {}
    unknown = (set(cfg) - set(COMMON) - set(MODES) - {"mode"}) | (set(section) - set(SECTION[mode]))
    if unknown:
        raise ValueError("camera_driver config: unknown key(s) %s" % sorted(unknown))
    missing = [k for k in COMMON if k not in cfg] + [k for k in SECTION[mode] if k not in section]
    if missing:
        raise ValueError("camera_driver config (mode %s): missing key(s) %s" % (mode, missing))
    params = {k: cfg[k] for k in COMMON}
    params.update({k: section[k] for k in SECTION[mode]})
    for key, text in (overrides or {}).items():
        if text == "" or text is None:
            continue
        if key not in allowed:
            raise ValueError("override %s is not a setting of mode %s (%s)" % (key, mode, ", ".join(sorted(allowed))))
        params[key] = _coerce(text, params[key])
    if "uvc_controls" in params and not params["uvc_controls"]:
        params["uvc_controls"] = [""]                   # ROS cannot type an empty list; the node ignores empty entries
    return mode, MODES[mode], params
