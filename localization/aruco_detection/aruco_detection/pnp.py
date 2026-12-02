"""Raw pose of one ArUco marker from its four corner pixels (no ROS, no filter): the measurement before any EKF.

  corners (ArUco order TL, TR, BR, BL, on the undistorted image) + K + marker size
    -> cv2 IPPE_SQUARE (two solutions) -> the one that faces the camera with the smaller reprojection error
    -> the pose of the drone's base_link in the world (world = the frame of the camera pose file).

Frames as in geometry.py: marker frame x right, y to the top edge, z out of the marker; base_link FLU, the marker's top edge
toward the nose, the marker plane MARKER_DZ above the base_link origin.
"""
import numpy as np

from .geometry import MARKER_DZ, R_BM, marker_corners_marker


def pnp_solutions(uv, K, size):
    """Both IPPE solutions -> list of (R_cm, t_cm, reprojection error [px]); [] if the corners are unusable."""
    import cv2
    uv = np.asarray(uv, dtype=float).reshape(4, 1, 2)
    if not np.all(np.isfinite(uv)):
        return []
    err = np.zeros((0, 1), dtype=np.float64)          # OpenCV 4.2 (Foxy) needs it allocated
    out = cv2.solvePnPGeneric(marker_corners_marker(size), uv, np.asarray(K, float), None,
                              flags=cv2.SOLVEPNP_IPPE_SQUARE, reprojectionError=err)
    n, rv, tv = out[0], out[1], out[2]
    errs = np.asarray(out[3], float).ravel() if len(out) > 3 and out[3] is not None and len(out[3]) else np.zeros(n)
    sols = []
    for k in range(n):
        r, t = np.asarray(rv[k], float).ravel(), np.asarray(tv[k], float).ravel()
        if np.all(np.isfinite(r)) and np.all(np.isfinite(t)) and np.isfinite(errs[k]) and t[2] > 0:
            sols.append((cv2.Rodrigues(r)[0], t, float(errs[k])))
    return sols


def choose(sols):
    """The solution whose marker normal points toward the camera, else the smaller reprojection error."""
    if not sols:
        return None
    facing = [s for s in sols if float(s[0][:, 2] @ s[1]) < 0.0]       # normal . (marker - camera) < 0: seen from the front
    return min(facing or sols, key=lambda s: s[2])


def base_link_pose(R_cm, t_cm, R_wc, c, dz=MARKER_DZ):
    """Marker pose in the camera -> (R_wb, p_wb): the drone base_link in the world."""
    R_wm = R_wc @ R_cm
    p_wm = R_wc @ t_cm + c
    return R_wm @ R_BM.T, p_wm - dz * R_wm[:, 2]


def base_link_in_camera(R_cm, t_cm, dz=MARKER_DZ):
    """Marker pose in the camera -> (R_cb, p_cb): the drone base_link in the camera optical frame (x right, y down, z forward).
    No camera pose file is involved: this is what the extrinsics calibration needs. The inverse is marker_in_camera()."""
    return R_cm @ R_BM.T, t_cm - dz * R_cm[:, 2]


def marker_in_camera(R_cb, p_cb, dz=MARKER_DZ):
    """Inverse of base_link_in_camera: the base_link pose in the camera -> the marker pose in the camera (R_cm, t_cm)."""
    R_cm = R_cb @ R_BM
    return R_cm, p_cb + dz * R_cm[:, 2]


def raw_pose(uv, K, size, R_wc, c):
    """corners -> (R_wb, p_wb, reprojection error) or None."""
    best = choose(pnp_solutions(uv, K, size))
    if best is None:
        return None
    R_wb, p_wb = base_link_pose(best[0], best[1], R_wc, c)
    return R_wb, p_wb, best[2]
