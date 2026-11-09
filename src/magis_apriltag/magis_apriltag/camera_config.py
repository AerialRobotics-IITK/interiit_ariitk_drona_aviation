"""Camera settings shared by the launch files (simulation and real): intrinsics of the RealSense
D435i colour camera and the camera's pose in the world. Plain python + yaml, no ROS."""
import math
import os

import yaml


# Colour stream modes of the D435 / D435i (YUY2), width x height -> frame rates. Source: Intel RealSense D400 Series
# Product Family Datasheet, document 337029-009, Table 4-2 "Image Formats (USB 3.1 Gen1)", colour stream of the RGB camera.
COLOR_MODES = {
    (1920, 1080): (6, 15, 30), (1280, 720): (6, 15, 30), (960, 540): (6, 15, 30, 60), (848, 480): (6, 15, 30, 60),
    (640, 480): (6, 15, 30, 60), (640, 360): (6, 15, 30, 60), (424, 240): (6, 15, 30, 60),
    (320, 240): (6, 30, 60), (320, 180): (6, 30, 60),
}


def check_color_mode(width, height, fps):
    """None if (width, height, fps) is a colour mode of the D435i, else a message listing the valid ones."""
    rates = COLOR_MODES.get((width, height))
    if rates is not None and fps in rates:
        return None
    valid = ", ".join("%dx%dx%s" % (w, h, "/".join(str(r) for r in f)) for (w, h), f in COLOR_MODES.items())
    return ("the D435i colour camera has no %dx%d@%d mode (datasheet 337029-009, Table 4-2). Valid WxHxFPS: %s"
            % (width, height, fps, valid))


def mode_entry(k, d, distortion_model, source):
    """One entry of d435i.yaml `modes` from a camera_info (k = 9 numbers, d = distortion coefficients). Plain Python
    floats only: ROS hands over numpy values, which yaml.safe_dump refuses."""
    return {"fx": round(float(k[0]), 4), "fy": round(float(k[4]), 4), "cx": round(float(k[2]), 4),
            "cy": round(float(k[5]), 4), "distortion_model": str(distortion_model),
            "d": [round(float(v), 6) for v in d], "source": str(source)}


def load_yaml(path):
    with open(os.path.expanduser(path)) as f:
        return yaml.safe_load(f) or {}


def parse_resolution(text):
    """'1280x720' or '1280x720x30' -> (1280, 720, fps or None)."""
    parts = [int(p) for p in str(text).lower().replace("@", "x").split("x") if p]
    if len(parts) < 2:
        raise ValueError("resolution must look like 1280x720 or 1280x720x30, got '%s'" % text)
    return parts[0], parts[1], (parts[2] if len(parts) > 2 else None)


def intrinsics(path, width, height):
    """fx, fy, cx, cy for the D435i colour stream at width x height from d435i.yaml.

    The real driver publishes the device's factory calibration in camera_info; this file is what the
    SIMULATED camera uses (nominal D435i values, or your own unit's: make camera-dump)."""
    modes = load_yaml(path).get("modes", {})
    key = "%dx%d" % (width, height)
    if key not in modes:
        raise RuntimeError("no intrinsics for %s in %s (have: %s); run  make camera-dump  on the real "
                           "camera at that resolution, or add the mode by hand" % (key, path, ", ".join(modes)))
    m = modes[key]
    return {k: float(m[k]) for k in ("fx", "fy", "cx", "cy")}


def hfov(fx, width):
    """Horizontal field of view (rad) of a pinhole camera."""
    return 2.0 * math.atan2(width / 2.0, fx)


def camera_pose(camera_file, height=None, xy=None, calibration_file=None, yaw=None):
    """(xyz, rpy) of ceiling_cam_link (x forward, y left, z up) in the world.

    Priority: the camera pose calibration file you supply (if given and present: xyz + rpy), else camera_file
    (default: straight down, 4 m above the world origin) with the height / xy / yaw given by the user.
    yaw (rad) turns the looking-down camera about the vertical: image "up" = world +x at yaw 0, world +y at
    pi/2 (the long side of the 16:9 image then lies along world x)."""
    if calibration_file and os.path.isfile(os.path.expanduser(calibration_file)):
        c = load_yaml(calibration_file)
        return [float(v) for v in c["xyz"]], [float(v) for v in c["rpy"]]
    c = load_yaml(camera_file)
    xyz = [float(v) for v in c.get("xyz", [0.0, 0.0, 4.0])]
    rpy = [float(v) for v in c.get("rpy", [0.0, math.pi / 2, 0.0])]
    if xy is not None:
        xyz[0], xyz[1] = float(xy[0]), float(xy[1])
    if height is not None:
        xyz[2] = float(height)
    if yaw is not None:
        rpy[2] = float(yaw)
    return xyz, rpy
