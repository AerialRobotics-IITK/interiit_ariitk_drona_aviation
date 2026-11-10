import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
cv2 = pytest.importorskip("cv2")
if not hasattr(getattr(cv2, "aruco", None), "DetectorParameters_create"):
    pytest.skip("needs the OpenCV 4.5 aruco API (the image has it)", allow_module_level=True)
from magis_apriltag import tag_detect  # noqa: E402

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def _tag_image(tag_id=1, px=2000):
    """A tag36h11 with a 2 cell white margin, rendered large (cells are exact)."""
    img = cv2.aruco.drawMarker(DICT, tag_id, px // 8 * 8)                      # the 8 x 8 cell tag, 6 x 6 data + black border
    cell = img.shape[0] // 8
    return cv2.copyMakeBorder(img, 2 * cell, 2 * cell, 2 * cell, 2 * cell, cv2.BORDER_CONSTANT, value=255)


def _scene(tag, side, cx, cy, size=(720, 1280)):
    """The tag (black square `side` px wide) on a grey floor with its centre at (cx, cy), sampled like a camera does (area average)."""
    big_side = tag.shape[0] * 8 / 12                                           # black square in the big image = 8 of 12 cells
    scale = side / big_side
    M = np.float32([[scale, 0, cx - tag.shape[1] * scale / 2], [0, scale, cy - tag.shape[0] * scale / 2]])
    floor = np.full(size, 85, np.uint8)
    warped = cv2.warpAffine(tag, M, (size[1], size[0]), flags=cv2.INTER_AREA, borderValue=85)
    mask = cv2.warpAffine(np.full(tag.shape, 255, np.uint8), M, (size[1], size[0]), flags=cv2.INTER_AREA, borderValue=0)
    return np.where(mask > 127, warped, floor).astype(np.uint8)


def test_finds_a_normal_tag():
    img = _scene(_tag_image(3), 60.0, 640.3, 360.2)
    found = tag_detect.detect(cv2, img, DICT, cv2.aruco.DetectorParameters_create())
    assert [i for i, _ in found] == [3]
    c = found[0][1]
    assert abs(c[:, 0].mean() - 640.3) < 1.0 and abs(c[:, 1].mean() - 360.2) < 1.0


def test_real_small_tag_lost_by_the_plain_detector_is_rescued():
    """A real frame of the simulation: tag 1 (8 cm) at 4 m, exactly on the image centre, ~18.7 px wide. OpenCV finds the square
    but cannot decode it (2.3 px per cell, an unlucky sub-pixel phase); shift the image 0.25 px and it decodes. data/ holds a
    320 x 320 crop of that frame. Synthetic renderings never reproduce the loss, so this fixture is the regression test."""
    crop = cv2.imread(os.path.join(os.path.dirname(__file__), "data", "tag_lost_crop.png"), cv2.IMREAD_GRAYSCALE)
    assert crop is not None and crop.shape == (320, 320)
    params = cv2.aruco.DetectorParameters_create()
    _, ids, rejected = cv2.aruco.detectMarkers(crop, DICT, parameters=params)
    assert ids is None and len(rejected) >= 1                                   # the premise: found as a square, not decoded
    assert tag_detect.detect(cv2, crop, DICT, params, rescue=False) == []
    found = tag_detect.detect(cv2, crop, DICT, params)
    assert [i for i, _ in found] == [1]
    c = found[0][1]
    assert abs(c[:, 0].mean() - 160.0) < 1.5 and abs(c[:, 1].mean() - 160.0) < 1.5      # the tag is at the centre of the crop
    side = float(np.linalg.norm(c[0] - c[1]))
    assert 16.5 < side < 21.0                                                    # and has the size it should: 924 * 0.08 / 3.96 = 18.7 px


def test_big_squares_are_not_chased():
    """The arena grid: big empty squares are rejected candidates, but far above tag size, so no crops are made."""
    img = np.full((720, 1280), 85, np.uint8)
    for x in range(100, 1280, 231):
        img[:, x:x + 5] = 255
    for y in range(40, 720, 231):
        img[y:y + 5, :] = 255
    assert tag_detect.detect(cv2, img, DICT, cv2.aruco.DetectorParameters_create()) == []
