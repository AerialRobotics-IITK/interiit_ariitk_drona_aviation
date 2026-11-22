"""Frames and camera geometry (no ROS imports).

world            ENU, origin at the centre of the room floor, z up
camK_optical     OpenCV convention: x right, y down, z forward
droneK/base_link FLU at the body origin
marker           OpenCV marker frame: x right, y toward the top edge, z out of the marker.
                 Mounted with the top edge toward the nose, centred, MARKER_DZ above base_link.
"""
import math
import os

import numpy as np
import yaml

# Marker frame -> body frame (FLU): marker +y = body +x (nose), marker +x = body -y, marker +z = body +z
R_BM = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
MARKER_DZ = 0.032      # marker plane above the body origin [m]
GRAVITY = 9.81         # same constant as ekf_sim.attitude_from_acc


def marker_corners_marker(size):
    """Corners in the marker frame in ArUco order TL, TR, BR, BL (the object points of
    cv2.SOLVEPNP_IPPE_SQUARE)."""
    hs = size / 2.0
    return np.array([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]], dtype=float)


def marker_corners_body(size, dz=MARKER_DZ):
    return marker_corners_marker(size) @ R_BM.T + np.array([0.0, 0.0, dz])


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def rot_zyx(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def rpy_from_R(R):
    pitch = -math.asin(max(-1.0, min(1.0, R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def quat_from_R(R):
    """(x, y, z, w) of a rotation matrix."""
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        return (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    if R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        return ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
    return ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)


def yaw_from_quat(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def attitude_from_acc(a, yaw):
    """Quadrotor differential flatness: body z along the thrust a + g, heading = yaw."""
    zb = np.asarray(a, dtype=float) + np.array([0, 0, GRAVITY])
    zb = zb / np.linalg.norm(zb)
    xc = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    yb = np.cross(zb, xc)
    yb /= np.linalg.norm(yb)
    xb = np.cross(yb, zb)
    return np.column_stack([xb, yb, zb])


def look_rotation(forward, hint=(0, 0, 1.0)):
    """OpenCV camera frame (x right, y down, z forward) expressed in world."""
    f = np.asarray(forward, dtype=float)
    f = f / np.linalg.norm(f)
    right = np.cross(f, hint)
    right /= np.linalg.norm(right)
    down = np.cross(f, right)
    return np.column_stack([right, down, f])


class CameraModel:
    """Pinhole camera with a calibrated pose: R_wc maps optical-frame vectors to world, c is the
    optical centre in world."""

    def __init__(self, K, R_wc, c, name="cam"):
        self.K = np.asarray(K, dtype=float)
        self.R_wc = np.asarray(R_wc, dtype=float)
        self.c = np.asarray(c, dtype=float)
        self.name = name

    def project(self, pw):
        """(N,3) world points -> (N,2) pixels, (N,) depth."""
        pc = (np.asarray(pw) - self.c) @ self.R_wc
        z = pc[:, 2]
        uv = (pc[:, :2] / z[:, None]) * np.array([self.K[0, 0], self.K[1, 1]]) + self.K[:2, 2]
        return uv, z


def camera_from_pose(position, yaw_deg, pitch_deg):
    """Camera pose from where it is, which way it faces (heading in world, 90 = +y) and how far
    it is pitched down. Returns (R_wc optical->world, c)."""
    yaw, pitch = math.radians(yaw_deg), math.radians(pitch_deg)
    fwd = [math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), -math.sin(pitch)]
    return look_rotation(fwd), np.asarray(position, dtype=float)


def camera_from_spec(cam):
    """Pose of one camera entry of a cameras_*.yaml. Three ways to say where it looks:
      yaw_deg + pitch_deg          heading in world (90 = +y) and pitch down (wall cameras)
      forward + up_hint            optical axis and a vector that ends up on the image's "up" side
                                   (the image's right side is forward x up_hint)
      nadir_tilt_deg + tilt_toward + up_hint   straight down, tilted by this angle toward the world (x, y)
                                   direction tilt_toward (ceiling cameras)
    Returns (R_wc optical->world, c)."""
    pos = np.asarray(cam["position"], dtype=float)
    if "R_wc" in cam:                       # written by aruco_extrinsics: full rotation
        return np.array(cam["R_wc"], dtype=float).reshape(3, 3), pos
    if "nadir_tilt_deg" in cam:
        t = math.radians(float(cam["nadir_tilt_deg"]))
        d = np.array(cam.get("tilt_toward", [0.0, 1.0]), dtype=float)
        d = d / np.linalg.norm(d)
        fwd = [math.sin(t) * d[0], math.sin(t) * d[1], -math.cos(t)]
        return look_rotation(fwd, cam.get("up_hint", (0, 1.0, 0))), pos
    if "forward" in cam:
        return look_rotation(cam["forward"], cam.get("up_hint", (0, 0, 1.0))), pos
    return camera_from_pose(pos, cam["yaw_deg"], cam["pitch_deg"])


# Gazebo's camera link: x forward, y left, z up. Columns = the link axes in the OpenCV optical frame.
_OPTICAL_TO_LINK = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def gazebo_camera_rpy(R_wc):
    """(roll, pitch, yaw) [rad] of the Gazebo camera link for a camera with optical->world rotation R_wc
    (what spawn_entity.py wants as -R -P -Y)."""
    return rpy_from_R(np.asarray(R_wc) @ _OPTICAL_TO_LINK)


def intrinsics_matrix(intr):
    """K from a dict with fx, fy (default fx), cx, cy (default image centre)."""
    fx = float(intr["fx"])
    fy = float(intr.get("fy", fx))
    cx = float(intr.get("cx", intr["width"] / 2.0))
    cy = float(intr.get("cy", intr["height"] / 2.0))
    return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]])


def fx_from_hfov(width, hfov_deg):
    return (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)


def load_cameras(path):
    """Read a cameras_*.yaml. Returns {"cameras": [dict ...]} with, per camera: index, name,
    K (3x3), dist (5,) or None, R_wc, c, width, height, intrinsics_file."""
    with open(os.path.expanduser(path)) as f:
        doc = yaml.safe_load(f)
    out = []
    for i, cam in enumerate(doc["cameras"]):
        intr = dict(doc.get("intrinsics", {}))
        intr.update(cam.get("intrinsics", {}))
        dist = None
        ifile = cam.get("intrinsics_file")
        if ifile:
            ifile = os.path.expanduser(ifile)
            if os.path.isfile(ifile):
                intr.update(read_calibration_yaml(ifile))
        if "fx" not in intr and "hfov_deg" in intr:
            intr["fx"] = fx_from_hfov(intr["width"], intr["hfov_deg"])
        if "distortion" in intr:
            dist = np.array(intr["distortion"], dtype=float)
        R, c = camera_from_spec(cam)
        out.append(dict(index=int(cam.get("index", i + 1)), name=cam.get("name", "cam%d" % (i + 1)),
                        K=intrinsics_matrix(intr), dist=dist, R_wc=R, c=c,
                        width=int(intr["width"]), height=int(intr["height"]),
                        position=list(cam["position"]), spec=cam))
    return {"cameras": out, "marker": doc.get("marker", {})}


def read_calibration_yaml(path):
    """Intrinsics from a ROS camera_calibration YAML (camera_matrix / distortion_coefficients)."""
    with open(path) as f:
        d = yaml.safe_load(f)
    K = d["camera_matrix"]["data"]
    out = dict(fx=K[0], fy=K[4], cx=K[2], cy=K[5], width=d["image_width"], height=d["image_height"])
    if "distortion_coefficients" in d:
        out["distortion"] = d["distortion_coefficients"]["data"]
    return out
