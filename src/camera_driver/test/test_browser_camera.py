"""Browser webcam node: frame stamps (the parts that do not need ROS running)."""
import pytest

pytest.importorskip("rclpy")
from camera_driver.browser_camera_driver_node import frame_stamp  # noqa: E402


def test_camera_capture_time_is_used_as_is():
    assert frame_stamp(100.0, 99_950.0, "camera", 0.1, 0.004) == pytest.approx(99.95 + 0.002)


def test_draw_time_minus_latency():
    assert frame_stamp(100.0, 99_950.0, "draw", 0.1, 0.004) == pytest.approx(99.85 + 0.002)


def test_missing_or_skewed_browser_time_falls_back_to_receive_time():
    assert frame_stamp(100.0, None, "camera", 0.1, 0.0) == pytest.approx(99.9)
    assert frame_stamp(100.0, 50_000.0, "camera", 0.1, 0.0) == pytest.approx(99.9)   # 50 s off: another clock
