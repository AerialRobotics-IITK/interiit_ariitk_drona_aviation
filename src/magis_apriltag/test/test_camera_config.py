import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from magis_apriltag import camera_config as cc  # noqa: E402


def test_datasheet_color_modes():
    assert cc.check_color_mode(1280, 720, 30) is None
    assert cc.check_color_mode(640, 480, 60) is None
    assert cc.check_color_mode(1920, 1080, 30) is None
    assert "no 1280x720@60 mode" in cc.check_color_mode(1280, 720, 60)       # not a colour mode of the D435i
    assert "1280x720x6/15/30" in cc.check_color_mode(1280, 720, 60)
    assert cc.check_color_mode(1000, 700, 30) is not None


def test_resolution_and_fov():
    assert cc.parse_resolution("1280x720x30") == (1280, 720, 30)
    assert cc.parse_resolution("640x480") == (640, 480, None)
    # the datasheet: 69.4 deg horizontal for the 16:9 colour image
    import math
    assert abs(math.degrees(cc.hfov(924.3, 1280)) - 69.4) < 0.05


def test_shipped_intrinsics_match_the_datasheet_fov():
    import math
    path = os.path.join(os.path.dirname(__file__), "..", "config", "d435i.yaml")
    for (w, h) in ((1920, 1080), (1280, 720), (960, 540), (640, 360)):     # exactly 16:9: the full 69.4 x 42.5
        k = cc.intrinsics(path, w, h)
        assert abs(math.degrees(2 * math.atan2(w / 2, k["fx"])) - 69.4) < 0.1, (w, h)
        assert abs(math.degrees(2 * math.atan2(h / 2, k["fy"])) - 42.5) < 0.2, (w, h)
        assert abs(k["cx"] - w / 2) < 1 and abs(k["cy"] - h / 2) < 1


def test_mode_entry_is_plain_yaml_even_for_numpy_input(tmp_path):
    # rclpy delivers CameraInfo.k / .d as numpy arrays: the first version of camera-dump crashed on them in yaml.safe_dump
    import numpy as np
    import yaml
    e = cc.mode_entry(np.array([924.31, 0, 640.2, 0, 925.1, 360.7, 0, 0, 1.0]), np.array([0.01, -0.02, 0, 0, 0.003]),
                      "plumb_bob", "test")
    path = tmp_path / "d435i.yaml"
    path.write_text(yaml.safe_dump({"modes": {"1280x720": e}}, sort_keys=False))       # must not raise
    back = yaml.safe_load(path.read_text())["modes"]["1280x720"]
    assert back["fx"] == 924.31 and back["fy"] == 925.1 and back["cx"] == 640.2 and back["cy"] == 360.7
    assert back["d"] == [0.01, -0.02, 0.0, 0.0, 0.003] and back["distortion_model"] == "plumb_bob"
    # and what it writes is readable by the loader the simulation uses
    assert cc.intrinsics(str(path), 1280, 720)["fx"] == 924.31
