"""Synthetic camera frames: a marker drawn through the camera model (no ROS imports).

Used by the unit tests and by fake_cameras (the real software path without hardware or Gazebo).
"""
import math

import cv2
import numpy as np

from .detection import draw_marker
from .geometry import R_BM, marker_corners_body, marker_corners_marker


def marker_texture(marker_id, cell_px=16, dictionary="DICT_4X4_50"):
    """Marker plus a one-cell white quiet zone (8x8 cells)."""
    bits = draw_marker(dictionary, marker_id, 6 * cell_px)
    return cv2.copyMakeBorder(bits, cell_px, cell_px, cell_px, cell_px, cv2.BORDER_CONSTANT, value=255)


def render_marker(img, cam, p, R, marker_id, size=0.05, dz=0.032, tex=None, ss=4):
    """Draw the marker plate of a drone at world position p, attitude R into `img` (uint8, in place),
    supersampled ss x inside a small window. Returns the true corner pixels (4,2), or None if off-frame."""
    tex = marker_texture(marker_id) if tex is None else tex
    n = tex.shape[0]
    quiet = size * 8.0 / 6.0
    qb = marker_corners_marker(quiet) @ R_BM.T + [0, 0, dz]
    uv, z = cam.project(p + qb @ R.T)
    truth, _ = cam.project(p + marker_corners_body(size, dz) @ R.T)
    h, w = img.shape[:2]
    if np.any(z < 0.1):
        return None
    x0, y0 = int(math.floor(uv[:, 0].min())) - 3, int(math.floor(uv[:, 1].min())) - 3
    x1, y1 = int(math.ceil(uv[:, 0].max())) + 4, int(math.ceil(uv[:, 1].max())) + 4
    if x0 < 0 or y0 < 0 or x1 > w or y1 > h:
        return None
    src = np.array([[-0.5, -0.5], [n - 0.5, -0.5], [n - 0.5, n - 0.5], [-0.5, n - 0.5]], dtype=np.float32)
    dst = (((uv - [x0, y0]) + 0.5) * ss - 0.5).astype(np.float32)
    Hm = cv2.getPerspectiveTransform(src, dst)
    bw, bh = (x1 - x0) * ss, (y1 - y0) * ss
    bg = np.repeat(img[y0:y1, x0:x1], ss, axis=0).repeat(ss, axis=1)
    mask = cv2.warpPerspective(np.full(tex.shape, 255, np.uint8), Hm, (bw, bh), flags=cv2.INTER_NEAREST)
    big = cv2.warpPerspective(tex, Hm, (bw, bh), flags=cv2.INTER_LINEAR)
    big = np.where(mask > 0, big, bg)
    img[y0:y1, x0:x1] = cv2.resize(big, (x1 - x0, y1 - y0), interpolation=cv2.INTER_AREA)
    return truth


def background(width=1920, height=1080, level=200):
    return np.full((height, width), level, dtype=np.uint8)
