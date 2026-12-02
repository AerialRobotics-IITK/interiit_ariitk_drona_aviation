from types import SimpleNamespace

import numpy as np
import pytest

from aruco_detection.nodes_common import gray_from_image


def _msg(pixels, encoding, step=None):
    """A sensor_msgs/Image look-alike from an (h, w, c) uint8 array; step > w * c adds padding bytes at the end of every row."""
    h, w = pixels.shape[:2]
    row = pixels.reshape(h, -1)
    if step is not None and step > row.shape[1]:
        row = np.hstack([row, np.zeros((h, step - row.shape[1]), dtype=np.uint8)])
    return SimpleNamespace(height=h, width=w, step=row.shape[1], encoding=encoding, data=row.tobytes())


def _reference(pixels, r, g, b):
    p = pixels.astype(np.float64)
    return 0.299 * p[:, :, r] + 0.587 * p[:, :, g] + 0.114 * p[:, :, b]


def test_white_stays_white():
    # the old uint16 sum wrapped around for 255 * 299 and turned every white above 219 dark
    white = np.full((4, 6, 3), 255, dtype=np.uint8)
    for enc in ("rgb8", "bgr8"):
        assert gray_from_image(_msg(white, enc)).min() >= 254


@pytest.mark.parametrize("enc,r,b,channels", [("rgb8", 0, 2, 3), ("bgr8", 2, 0, 3), ("rgba8", 0, 2, 4), ("bgra8", 2, 0, 4)])
def test_matches_the_luma_formula(enc, r, b, channels):
    rng = np.random.default_rng(3)
    pixels = rng.integers(0, 256, size=(8, 10, channels), dtype=np.uint8)
    gray = gray_from_image(_msg(pixels, enc))
    assert gray.shape == (8, 10) and gray.dtype == np.uint8
    assert np.abs(gray.astype(float) - _reference(pixels, r, 1, b)).max() <= 1.0


def test_colours_are_weighted():
    rgb = np.array([[[255, 0, 0], [0, 255, 0], [0, 0, 255]]], dtype=np.uint8)
    assert gray_from_image(_msg(rgb, "rgb8")).tolist() == [[76, 150, 29]]          # 0.299, 0.587, 0.114 of 255 (+-1)
    assert gray_from_image(_msg(rgb[:, :, ::-1].copy(), "bgr8")).tolist() == [[76, 150, 29]]


def test_row_padding_is_ignored():
    rng = np.random.default_rng(4)
    pixels = rng.integers(0, 256, size=(5, 7, 3), dtype=np.uint8)
    plain = gray_from_image(_msg(pixels, "rgb8"))
    padded = gray_from_image(_msg(pixels, "rgb8", step=7 * 3 + 5))
    assert padded.shape == (5, 7) and np.array_equal(plain, padded)


def test_mono8_passes_through_and_unknown_encoding_raises():
    mono = np.arange(12, dtype=np.uint8).reshape(3, 4, 1)
    assert np.array_equal(gray_from_image(_msg(mono, "mono8")), mono[:, :, 0])
    with pytest.raises(ValueError):
        gray_from_image(_msg(mono, "16UC1"))
