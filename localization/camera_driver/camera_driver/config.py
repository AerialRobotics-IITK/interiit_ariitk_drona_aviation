"""The settings of the camera driver: config/camera_driver.yaml -> mode, executable and ROS parameters (no ROS imports)."""
import yaml

MODES = {"usb": "camera_driver_node", "browser": "browser_camera_driver_node", "jetson": "jetson_camera_driver_node",
         "jetson_http": "jetson_http_camera_driver_node"}

ALIASES = {"udp": "jetson"}        # the camera source is usb or udp: udp is the Jetson pole camera (mode jetson); the case does not matter

COMMON = ("camera_index", "topic_prefix", "intrinsics_file", "hfov_deg", "width", "height", "fps", "latency_s", "exposure_s",
          "jpeg_quality", "publish_raw", "strict")
SECTION = {
    "usb": ("device", "fourcc", "apply_uvc", "focus_absolute", "exposure_time_absolute", "gain", "power_line_frequency",
            "sharpness", "uvc_controls"),
    "browser": ("host", "port", "exposure_time_absolute"),
    "jetson": ("host", "bind", "port", "rcvbuf_mb", "timeout_s", "stamp"),                 # the pole camera: UDP frames over Ethernet
    "jetson_http": ("host", "port", "path", "timeout_s", "retry_s"),                       # the earlier HTTP / MJPEG test server
}
# keys of the top level that a mode's own section may replace (a camera has its own calibration file, latency, exposure):
# the jetson camera is another lens and another delay than the usb one
_OWN = ("intrinsics_file", "hfov_deg", "latency_s", "exposure_s", "width", "height", "fps")
SECTION_OVERRIDES = {"jetson": _OWN, "jetson_http": _OWN}


AUTO_SOURCES = ("udp", "usb")      # the sources `mode: auto` chooses between, in the order of auto.order


def auto_settings(cfg):
    """(order, udp_wait_s) of the `auto:` section; refuses unknown sources. `mode: auto` itself is decided by make (detect_camera.py)."""
    sec = cfg.get("auto") or {}
    unknown = set(sec) - {"order", "udp_wait_s"}
    if unknown:
        raise ValueError("camera_driver config: unknown key(s) in auto: %s" % sorted(unknown))
    order = [str(w).strip().lower() for w in sec.get("order", list(AUTO_SOURCES))]
    order = ["udp" if w in ("udp", "jetson") else w for w in order]
    bad = [w for w in order if w not in AUTO_SOURCES]
    if bad or not order:
        raise ValueError("camera_driver config: auto.order must list udp and/or usb (got %s)" % (sec.get("order"),))
    return order, float(sec.get("udp_wait_s", 3.0))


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
    mode = str(mode or cfg.get("mode", "usb")).strip().lower()
    mode = ALIASES.get(mode, mode)
    if mode == "auto":
        raise ValueError("mode auto is decided by make camera / make cam_check (host_tools/detect_camera.py: udp first, then usb); "
                         "to run the launch file directly give mode:=udp or mode:=usb")
    if mode not in MODES:
        raise ValueError("mode must be one of %s (got '%s')" % (", ".join(sorted(MODES)), mode))
    own = set(SECTION[mode]) | set(SECTION_OVERRIDES.get(mode, ()))
    allowed = set(COMMON) | set(SECTION[mode])
    section = cfg.get(mode) or {}
    unknown = (set(cfg) - set(COMMON) - set(MODES) - {"mode", "auto"}) | (set(section) - own)
    if unknown:
        raise ValueError("camera_driver config: unknown key(s) %s" % sorted(unknown))
    missing = [k for k in COMMON if k not in cfg] + [k for k in SECTION[mode] if k not in section]
    if missing:
        raise ValueError("camera_driver config (mode %s): missing key(s) %s" % (mode, missing))
    params = {k: cfg[k] for k in COMMON}
    params.update({k: section[k] for k in SECTION[mode]})
    params.update({k: section[k] for k in SECTION_OVERRIDES.get(mode, ()) if k in section})   # the mode's own value wins
    for key, text in (overrides or {}).items():
        if text == "" or text is None:
            continue
        if key not in allowed:
            raise ValueError("override %s is not a setting of mode %s (%s)" % (key, mode, ", ".join(sorted(allowed))))
        params[key] = _coerce(text, params[key])
    if "uvc_controls" in params and not params["uvc_controls"]:
        params["uvc_controls"] = [""]                   # ROS cannot type an empty list; the node ignores empty entries
    return mode, MODES[mode], params
