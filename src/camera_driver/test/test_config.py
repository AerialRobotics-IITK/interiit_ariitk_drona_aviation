"""config/camera_driver.yaml -> the mode, the node and its parameters (no ROS needed)."""
import os

import pytest

from camera_driver import config

CONFIG = os.path.join(os.path.dirname(__file__), "..", "config", "camera_driver.yaml")


def cfg():
    return config.load(CONFIG)


def test_the_default_mode_is_usb_and_has_the_usb_settings():
    mode, exe, p = config.parameters(cfg())
    assert (mode, exe) == ("usb", "camera_driver_node")
    assert p["device"] == "/dev/cam1" and p["fourcc"] == "MJPG" and p["topic_prefix"] == "/real/camera"
    assert "port" not in p and p["uvc_controls"] == [""]            # an empty list is typed for ROS


def test_browser_mode_has_the_browser_settings_only():
    mode, exe, p = config.parameters(cfg(), "browser")
    assert (mode, exe) == ("browser", "browser_camera_driver_node")
    assert p["port"] == 8080 and p["host"] == "0.0.0.0" and p["width"] == 1920
    assert "device" not in p and "fourcc" not in p


def test_overrides_are_typed_like_the_config_and_empty_ones_are_ignored():
    _, _, p = config.parameters(cfg(), "browser", {"port": "8081", "publish_raw": "true", "strict": "", "device": ""})
    assert p["port"] == 8081 and p["publish_raw"] is True and p["strict"] is True


def test_a_wrong_mode_an_unknown_key_or_a_missing_key_is_refused():
    with pytest.raises(ValueError, match="mode must be"):
        config.parameters(cfg(), "firewire")
    with pytest.raises(ValueError, match="not a setting of mode usb"):
        config.parameters(cfg(), "usb", {"port": "1"})
    c = cfg()
    c["usb"]["gain_typo"] = 1
    with pytest.raises(ValueError, match="unknown key"):
        config.parameters(c, "usb")
    c = cfg()
    del c["fps"]
    with pytest.raises(ValueError, match="missing key"):
        config.parameters(c, "usb")
