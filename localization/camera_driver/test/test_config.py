"""config/camera_driver.yaml -> the mode, the node and its parameters (no ROS needed)."""
import os

import pytest

from camera_driver import config

CONFIG = os.path.join(os.path.dirname(__file__), "..", "..", "..", "config", "localization", "camera_driver", "camera_driver.yaml")


def cfg():
    return config.load(CONFIG)


def test_the_default_mode_is_auto_and_the_jetson_section_has_the_udp_receiver_settings():
    assert cfg()["mode"] == "auto"
    mode, exe, p = config.parameters(cfg(), "jetson")
    assert (mode, exe) == ("jetson", "jetson_camera_driver_node")
    assert (p["host"], p["bind"], p["port"]) == ("192.168.10.2", "0.0.0.0", 5600)
    assert p["stamp"] == "arrival" and p["rcvbuf_mb"] > 0 and p["topic_prefix"] == "/real/camera"
    assert "path" not in p and "retry_s" not in p and "device" not in p


def test_the_http_test_server_is_its_own_mode_with_its_own_address():
    mode, exe, p = config.parameters(cfg(), "jetson_http")
    assert (mode, exe) == ("jetson_http", "jetson_http_camera_driver_node")
    assert (p["host"], p["port"], p["path"]) == ("192.168.55.1", 8080, "/stream")
    assert "bind" not in p and "stamp" not in p


def test_the_jetson_sections_replace_calibration_latency_and_size_of_the_top_level():
    top = cfg()
    for mode in ("jetson", "jetson_http"):
        _, _, p = config.parameters(top, mode)
        assert "usb" not in p["intrinsics_file"] and "c920" not in p["intrinsics_file"]
        assert p["latency_s"] == top[mode]["latency_s"] != top["latency_s"]
    assert "cam1_pole" in config.parameters(top, "jetson")[2]["intrinsics_file"]
    _, _, u = config.parameters(top, "usb")                         # the other modes keep the top-level values
    assert u["intrinsics_file"] == top["intrinsics_file"] and u["latency_s"] == top["latency_s"]


def test_jetson_address_can_be_overridden_for_one_run():
    _, _, p = config.parameters(cfg(), "jetson", {"host": "10.0.0.7", "port": "5601", "bind": "10.0.0.1", "path": "", "device": ""})
    assert (p["host"], p["port"], p["bind"]) == ("10.0.0.7", 5601, "10.0.0.1")
    _, _, h = config.parameters(cfg(), "jetson_http", {"host": "10.0.0.8", "port": "9000", "path": "/video"})
    assert (h["host"], h["port"], h["path"]) == ("10.0.0.8", 9000, "/video")
    with pytest.raises(ValueError, match="not a setting of mode jetson"):
        config.parameters(cfg(), "jetson", {"device": "/dev/video0"})
    with pytest.raises(ValueError, match="not a setting of mode jetson"):
        config.parameters(cfg(), "jetson", {"path": "/stream"})            # a UDP camera has no path


def test_the_usb_mode_is_still_there_with_the_usb_settings():
    mode, exe, p = config.parameters(cfg(), "usb")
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
    c["jetson"]["hots"] = "typo"
    with pytest.raises(ValueError, match="unknown key"):
        config.parameters(c, "jetson")
    c = cfg()
    del c["jetson"]["port"]
    with pytest.raises(ValueError, match="missing key"):
        config.parameters(c, "jetson")
    c = cfg()
    del c["jetson_http"]["path"]
    with pytest.raises(ValueError, match="missing key"):
        config.parameters(c, "jetson_http")
    c = cfg()
    del c["fps"]
    with pytest.raises(ValueError, match="missing key"):
        config.parameters(c, "usb")


def test_udp_is_the_name_of_the_jetson_mode_and_the_case_does_not_matter():
    for word in ("udp", "UDP", " Udp ", "jetson", "JETSON"):
        mode, exe, p = config.parameters(cfg(), word)
        assert (mode, exe) == ("jetson", "jetson_camera_driver_node") and p["port"] == 5600
    for word in ("usb", "USB"):
        assert config.parameters(cfg(), word)[:2] == ("usb", "camera_driver_node")
    c = cfg()
    c["mode"] = "UDP"                                              # the config file may say it too
    assert config.parameters(c)[0] == "jetson"


def test_auto_is_decided_by_make_not_by_the_launch_file_and_its_settings_are_checked():
    with pytest.raises(ValueError, match="decided by make"):
        config.parameters(cfg())                                    # the default mode is auto
    with pytest.raises(ValueError, match="decided by make"):
        config.parameters(cfg(), "AUTO")
    assert config.auto_settings(cfg()) == (["udp", "usb"], 3.0)     # udp first, then usb
    c = cfg()
    c["auto"] = {"order": ["USB", "jetson"], "udp_wait_s": 5}
    assert config.auto_settings(c) == (["usb", "udp"], 5.0)
    for bad in ({"order": ["udp", "firewire"]}, {"order": []}, {"orders": ["udp"]}):
        c["auto"] = bad
        with pytest.raises(ValueError):
            config.auto_settings(c)
    c = cfg()
    del c["auto"]
    assert config.auto_settings(c) == (["udp", "usb"], 3.0)          # defaults without the section
    assert config.parameters(c, "usb")[0] == "usb"                  # and the other modes are not affected
