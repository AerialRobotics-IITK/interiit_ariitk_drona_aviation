"""The lift-off logic of MagisRosNode (hand-off decided on odom z, odom lost, timeout, "already flying" from odom), without ROS or an FCU:
the methods are called on a small stand-in object that has the members they use."""
import threading
import time
import types

import pytest

pytest.importorskip("rclpy")
from magisros import node as nodemod  # noqa: E402

N = nodemod.MagisRosNode


class Log:
    def __init__(self):
        self.lines = []

    def info(self, m):
        self.lines.append(("info", m))

    def warn(self, m):
        self.lines.append(("warn", m))


class Pub:
    def __init__(self):
        self.sent = []

    def get_subscription_count(self):
        return 1

    def publish(self, msg):
        self.sent.append(msg)


def fake(odom_z=0.07, armed=True, source="odom", altitude=0.0):
    f = types.SimpleNamespace()
    params = {"liftoff_source": source, "odom_timeout": 0.3, "liftoff_odom_lost": 0.4, "flying_height": 0.10}
    f.get_parameter = lambda n: types.SimpleNamespace(value=params[n])
    f.state_lock = threading.Lock()
    f.armed = armed
    f.arm_enabled = armed
    f._motion_gen = 1
    f._phase = nodemod.TAKING_OFF
    f._sticks = {}
    f.altitude = altitude
    f.odom = (time.monotonic(), 0.0, 0.0, odom_z, 0.0)
    f.ground_z = 0.07
    f.log = Log()
    f.get_logger = lambda: f.log
    f.cmd_pos_pub = Pub()
    f.tag = "drone9"
    f._odom_fresh_locked = lambda: N._odom_fresh_locked(f)
    f._flying_locked = lambda: N._flying_locked(f)
    return f


def run_climb(f, target, tol=0.02, use_odom=True, timeout=2.0):
    hold = (0.1, 0.2, 0.57, 0.0)
    N._climb_to(f, target, 0.4, 1, hold, use_odom, tol, timeout)


def test_hand_off_when_odom_reaches_the_lift_off_height():
    f = fake(odom_z=0.07)

    def rise():
        time.sleep(0.3)
        f.odom = (time.monotonic(), 0.0, 0.0, 0.10, 0.0)      # +3 cm: not yet (needs z0 + 0.08 - 0.02 = 0.13)
        time.sleep(0.3)
        f.odom = (time.monotonic(), 0.0, 0.0, 0.14, 0.0)      # reached
    threading.Thread(target=rise, daemon=True).start()

    def keep_fresh():
        while True:
            time.sleep(0.05)
            f.odom = (time.monotonic(),) + f.odom[1:]
    threading.Thread(target=keep_fresh, daemon=True).start()
    run_climb(f, target=0.15)
    assert len(f.cmd_pos_pub.sent) == 1
    assert "takeoff" not in f._sticks and f._phase is None
    assert any("lift-off done" in m and "odom" in m for _, m in f.log.lines)


def test_no_hand_off_when_the_drone_does_not_rise():
    f = fake(odom_z=0.07)
    stop = threading.Event()

    def keep_fresh():
        while not stop.is_set():
            time.sleep(0.05)
            f.odom = (time.monotonic(),) + f.odom[1:]
    threading.Thread(target=keep_fresh, daemon=True).start()
    run_climb(f, target=0.15, timeout=0.8)
    stop.set()
    assert f.cmd_pos_pub.sent == []
    assert any(k == "warn" and "timeout" in m for k, m in f.log.lines)
    assert "takeoff" not in f._sticks


def test_odom_lost_during_the_climb_aborts_without_hand_off():
    f = fake(odom_z=0.07)          # odom is never refreshed: stale after 0.3 s, lost after 0.4 s more
    run_climb(f, target=0.15, timeout=3.0)
    assert f.cmd_pos_pub.sent == []
    assert any(k == "warn" and "odom lost" in m for k, m in f.log.lines)


def test_barometer_does_not_decide_when_the_source_is_odom():
    f = fake(odom_z=0.07, altitude=-0.85)      # firmware altitude far below: irrelevant
    f.odom = (time.monotonic(), 0.0, 0.0, 0.20, 0.0)
    run_climb(f, target=0.15)
    assert len(f.cmd_pos_pub.sent) == 1


def test_fc_source_still_works():
    f = fake(source="fc", altitude=0.30)
    run_climb(f, target=0.32, tol=0.05, use_odom=False)
    assert len(f.cmd_pos_pub.sent) == 1


def test_already_flying_comes_from_odom_not_from_the_barometer():
    f = fake(odom_z=0.08, altitude=0.25)        # baro says +0.25 m on the floor after the motors stopped
    assert N._flying_locked(f) is False         # odom: only 1 cm above the floor
    f.odom = (time.monotonic(), 0.0, 0.0, 0.30, 0.0)
    assert N._flying_locked(f) is True          # odom: 23 cm above the floor


def test_flying_falls_back_to_the_barometer_without_fresh_odom():
    f = fake(odom_z=0.30, altitude=0.25)
    f.odom = (time.monotonic() - 5.0, 0.0, 0.0, 0.30, 0.0)      # stale
    assert N._flying_locked(f) is True
