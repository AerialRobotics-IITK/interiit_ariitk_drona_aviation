"""Small helpers shared by the two camera driver nodes (usb, browser)."""
import math
import os

import yaml
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo

SENSOR_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)


def sec_to_stamp(msg_stamp, t):
    msg_stamp.sec = int(t // 1)
    msg_stamp.nanosec = int(round((t - msg_stamp.sec) * 1e9))
    if msg_stamp.nanosec >= 1000000000:
        msg_stamp.sec += 1
        msg_stamp.nanosec -= 1000000000


def fx_from_hfov(width, hfov_deg):
    return (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)


def read_calibration_yaml(path):
    """Intrinsics from a ROS camera_calibration YAML (camera_matrix / distortion_coefficients)."""
    with open(path) as f:
        d = yaml.safe_load(f)
    K = d["camera_matrix"]["data"]
    out = dict(fx=K[0], fy=K[4], cx=K[2], cy=K[5], width=d["image_width"], height=d["image_height"])
    if "distortion_coefficients" in d:
        out["distortion"] = d["distortion_coefficients"]["data"]
    return out


def make_camera_info(idx, width, height, path, hfov, log):
    """CameraInfo of camera `idx`: from the calibration file when there is one, else nominal (HFOV).
    Returns None when the calibration was made at another resolution."""
    info = CameraInfo()
    info.header.frame_id = "cam%d_optical" % idx
    info.width, info.height = width, height
    if path and os.path.isfile(os.path.expanduser(path)):
        c = read_calibration_yaml(os.path.expanduser(path))
        if (c["width"], c["height"]) != (width, height):
            log.error("%s is a %dx%d calibration, the camera runs %dx%d" % (path, c["width"], c["height"], width, height))
            return None
        fx, fy, cx, cy = (float(c[k]) for k in ("fx", "fy", "cx", "cy"))
        info.d = [float(v) for v in c.get("distortion", [])]
        info.distortion_model = "plumb_bob"
        log.info("intrinsics: %s (fx %.1f)" % (path, fx))
    else:
        fx = fy = fx_from_hfov(width, hfov)
        cx, cy = width / 2.0, height / 2.0
        log.warn("no intrinsics_file: nominal fx %.1f (HFOV %.1f deg), calibrate: make calibrate MODE=usb" % (fx, hfov))
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    return info
