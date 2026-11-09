"""Pure math of magis_apriltag (numpy only, no ROS): the pose chain from an AprilTag detection to
the drone's body pose in the world, plus the outlier gate and the camera-calibration solve.

Frames (all right handed):
  world   ENU, z up (the frame of /droneK/odom and of the cmd_pos setpoints)
  cam     the camera OPTICAL frame: x right, y down, z forward (what the detector reports in)
  tag     AprilTag frame: x right, y down, z INTO the tag (away from a viewer who reads it)
  body    drone FLU: x forward (nose), y left, z up

Mounting convention (hardware.yaml `apriltag`): the tag lies flat on top of the drone, readable
from above with its top edge towards the nose. Seen from above that gives
    tag x (right) = body -y,   tag y (down) = body -x,   tag z (into the tag) = body -z.
"""
import math

import numpy as np

# body axes written in the tag frame (columns): the flat, nose-up mounting above. It is its own inverse.
R_TAG_BODY = np.array([[0.0, -1.0, 0.0],
                       [-1.0, 0.0, 0.0],
                       [0.0, 0.0, -1.0]])


def quat_to_R(q):
    """Rotation matrix from a quaternion (x, y, z, w)."""
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        raise ValueError("zero quaternion")
    s = 2.0 / n
    return np.array([[1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
                     [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
                     [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])


def R_to_quat(R):
    """Quaternion (x, y, z, w), w >= 0, from a rotation matrix."""
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, 0.25 * s)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        q = (0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        q = ((R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        q = ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s, (R[1, 0] - R[0, 1]) / s)
    q = np.array(q) / np.linalg.norm(q)
    return tuple(float(v) for v in (q if q[3] >= 0 else -q))


def rpy_to_R(roll, pitch, yaw):
    """ROS convention: R = Rz(yaw) Ry(pitch) Rx(roll) (what static_transform_publisher and SDF use)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def R_to_rpy(R):
    """(roll, pitch, yaw) of R = Rz Ry Rx; yaw is 0 at the gimbal-lock singularity (pitch = +-90 deg)."""
    sp = -R[2, 0]
    pitch = math.asin(max(-1.0, min(1.0, sp)))
    if abs(sp) > 0.999999:
        return math.atan2(-R[1, 2], R[1, 1]), pitch, 0.0
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def inv_T(T):
    R = T[:3, :3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ T[:3, 3]
    return out


def pose_to_T(p, q):
    """4x4 transform from position (x, y, z) and quaternion (x, y, z, w)."""
    return make_T(quat_to_R(q), np.asarray(p, dtype=float))


def T_to_pose(T):
    return tuple(float(v) for v in T[:3, 3]), R_to_quat(T[:3, :3])


def yaw_of(R):
    """Heading of the body x axis in the horizontal plane."""
    return math.atan2(R[1, 0], R[0, 0])


def yaw_R(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def tag_flat_check(T_world_tag):
    """Cosine between the tag's z axis (into the tag) and world down: 1 for a tag lying flat, face up.
    A value near -1 means the detector uses the opposite z convention (z out of the tag)."""
    return float(-T_world_tag[2, 2])


def body_pose(T_world_cam, T_cam_tag, tag_offset=(0.0, 0.0, 0.0), level_only=True, flip_tag_z=False, tag_rotz=0.0):
    """World pose of the drone body from one detection.

    T_world_cam   camera optical frame in the world
    T_cam_tag     detection: tag frame in the camera optical frame
    tag_offset    tag centre in the body frame (x, y, z) m: the tag sits above the body origin
    level_only    True: keep position + yaw only (roll = pitch = 0). A flat tag seen from a camera
                  far away has a poorly observable tilt, and a drone hovers level anyway.
    flip_tag_z    the detector reports z OUT of the tag (rotate the tag frame 180 deg about x)
    tag_rotz      the detector's tag frame is turned by this angle (rad) about the tag's own z axis relative to the
                  convention above. Measured: Isaac ROS AprilTag 3.2 reports x and y both flipped (pi); the OpenCV
                  fallback detector follows the convention (0).
    Returns (position (3,), quaternion (x, y, z, w), yaw)."""
    T_world_tag = T_world_cam @ T_cam_tag
    if tag_rotz:
        T_world_tag = T_world_tag @ make_T(yaw_R(tag_rotz), np.zeros(3))
    if flip_tag_z:
        T_world_tag = T_world_tag @ make_T(np.diag([1.0, -1.0, -1.0]), np.zeros(3))
    R_world_body = T_world_tag[:3, :3] @ R_TAG_BODY
    yaw = yaw_of(R_world_body)
    if level_only:
        R_world_body = yaw_R(yaw)
    # tag centre = body origin + R * offset  ->  body origin = tag centre - R * offset
    pos = T_world_tag[:3, 3] - R_world_body @ np.asarray(tag_offset, dtype=float)
    return pos, R_to_quat(R_world_body), yaw


class JumpGate:
    """Per drone outlier gate: drops a position that jumped more than max_jump m since the last
    accepted one (a wrong tag, a flipped pose), but accepts it again after `recover` rejections in a
    row (the drone really moved, e.g. it was out of view for a while)."""

    def __init__(self, max_jump=0.5, recover=5):
        self.max_jump = max_jump
        self.recover = recover
        self.last = None
        self.rejects = 0

    def accept(self, pos):
        pos = np.asarray(pos, dtype=float)
        if self.last is None or self.max_jump <= 0.0 or np.linalg.norm(pos - self.last) <= self.max_jump:
            self.last, self.rejects = pos, 0
            return True
        self.rejects += 1
        if self.rejects >= self.recover:
            self.last, self.rejects = pos, 0
            return True
        return False
