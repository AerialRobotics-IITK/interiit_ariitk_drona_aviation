"""Render a printed sheet (the generated board PNG) seen by a distorted pinhole camera, for testing the calibration tools
without cameras. Independent of the code under test: the room geometry comes from aruco_detection.geometry (validated
against Gazebo), the lens model is OpenCV's plumb-bob.
"""
import os
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CAL = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(CAL))
sys.path.insert(0, CAL)
sys.path.insert(0, os.path.join(REPO, "localization", "aruco_detection"))

from aruco_detection.geometry import look_rotation  # noqa: E402,F401  (optical frame helper)


def load_sheet(stem):
    """(gray page image, sidecar dict) of a generated board in localization/calibration/boards/."""
    img = cv2.imread(os.path.join(CAL, "boards", stem + ".png"), cv2.IMREAD_GRAYSCALE)
    with open(os.path.join(CAL, "boards", stem + ".yaml")) as f:
        meta = yaml.safe_load(f)
    return img, meta


def render_plane(sheet, meta, K, dist, size, R_cb, t_cb, blur=0.7, noise=1.5, jpeg=92, seed=1, bg=150):
    """Image of the sheet whose BOARD frame (origin = top-left of the square grid, x right, y down, z into the sheet) is
    at (R_cb, t_cb) in the camera frame (p_cam = R_cb p_board + t_cb)."""
    w, h = size
    dpi = meta["paper"]["dpi"]
    mm_per_px = 25.4 / dpi
    ox, oy = meta["origin_on_sheet_mm"]["x"], meta["origin_on_sheet_mm"]["y"]
    uu, vv = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    pts = np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2)
    xn = cv2.undistortPoints(pts, K, dist if dist is not None else None).reshape(-1, 2)     # normalised, undistorted
    d = np.column_stack([xn, np.ones(len(xn))])
    Rt = R_cb.T
    n_z = Rt[2]
    s = (Rt @ t_cb)[2] / (d @ n_z)
    p_c = d * s[:, None]
    p_b = (p_c - t_cb) @ R_cb                                  # R_cb^T (p_c - t_cb), row-wise
    valid = (s > 0)
    # sheet pixel of each board-frame point
    sx = (p_b[:, 0] * 1000.0 + ox) / mm_per_px
    sy = (p_b[:, 1] * 1000.0 + oy) / mm_per_px
    # pre-shrink the texture to about 1.5x the image sampling to avoid aliasing
    centre = np.array([sx[(h // 2) * w + w // 2], sy[(h // 2) * w + w // 2]])
    step = np.array([sx[(h // 2) * w + w // 2 + 1], sy[(h // 2) * w + w // 2 + 1]])
    ratio = float(np.linalg.norm(step - centre))                # texture px per image px at the centre
    f = max(1.0, ratio / 1.5)
    tex = sheet if f <= 1.05 else cv2.resize(sheet, None, fx=1.0 / f, fy=1.0 / f, interpolation=cv2.INTER_AREA)
    mapx = (sx / f - 0.5 * 0).astype(np.float32).reshape(h, w)
    mapy = (sy / f).astype(np.float32).reshape(h, w)
    mapx[~valid.reshape(h, w)] = -1
    img = cv2.remap(tex, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=bg)
    if blur > 0:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    rng = np.random.RandomState(seed)
    if noise > 0:
        img = np.clip(img.astype(np.float32) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)
    if jpeg:
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, jpeg])
        img = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
    return img


def board_pose_in_camera(rvec, tvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    return R, np.asarray(tvec, dtype=np.float64).ravel()


def cam_from_world_pose(R_wc, c_w, R_wb, t_wb):
    """Board frame -> camera frame given the camera pose in the world (optical->world rotation, centre) and the board pose
    in the world."""
    R_cw = R_wc.T
    return R_cw @ R_wb, R_cw @ (t_wb - c_w)
