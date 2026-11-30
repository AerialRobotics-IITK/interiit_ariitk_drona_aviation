"""The take-off / lift-off logic of MagisRosNode ("already flying" from odom, the lift-off watcher), without ROS
or an FCU: the methods are called on a small stand-in object that has the members they use."""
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
    params = {"liftoff_source": source, "odom_timeout": 0.3, "flying_height": 0.10,
              "liftoff_height": 0.10, "liftoff_tolerance": 0.02}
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


def test_watch_liftoff_logs_the_crossing_and_clears_phase():
    """cmd_pos is sent by request_takeoff itself (not tested here, it needs the full service plumbing);
    this watcher only logs the crossing and clears TAKING_OFF, it never touches cmd_pos_pub."""
    f = fake(odom_z=0.07)

    def rise():
        time.sleep(0.2)
        f.odom = (time.monotonic(), 0.0, 0.0, 0.18, 0.0)       # z0 (0.07) + liftoff_height (0.10) = 0.17
    threading.Thread(target=rise, daemon=True).start()

    def keep_fresh():
        while True:
            time.sleep(0.05)
            f.odom = (time.monotonic(),) + f.odom[1:]
    threading.Thread(target=keep_fresh, daemon=True).start()
    N._watch_liftoff(f, 1, 0.07, 1.0, True, timeout=2.0)
    assert f.cmd_pos_pub.sent == []
    assert f._phase is None
    assert any(k == "info" and "lift-off crossed" in m for k, m in f.log.lines)


def test_watch_liftoff_warns_and_clears_phase_on_timeout():
    f = fake(odom_z=0.07)

    def keep_fresh():
        while True:
            time.sleep(0.05)
            f.odom = (time.monotonic(),) + f.odom[1:]
    threading.Thread(target=keep_fresh, daemon=True).start()
    N._watch_liftoff(f, 1, 0.07, 1.0, True, timeout=0.5)
    assert f._phase is None
    assert any(k == "warn" and "not confirmed" in m for k, m in f.log.lines)


def test_watch_liftoff_cancelled_leaves_whoever_cancelled_it_in_charge():
    """land / disarm / FCU-lost bump _motion_gen: the watcher must not touch _phase or log anything then."""
    f = fake(odom_z=0.07)
    f._motion_gen = 2       # already moved on from gen 1
    N._watch_liftoff(f, 1, 0.07, 1.0, True, timeout=0.3)
    assert f._phase is nodemod.TAKING_OFF    # untouched: whoever bumped the generation owns _phase
    assert f.log.lines == []


def test_already_flying_comes_from_odom_not_from_the_barometer():
    f = fake(odom_z=0.08, altitude=0.25)        # baro says +0.25 m on the floor after the motors stopped
    assert N._flying_locked(f) is False         # odom: only 1 cm above the floor
    f.odom = (time.monotonic(), 0.0, 0.0, 0.30, 0.0)
    assert N._flying_locked(f) is True          # odom: 23 cm above the floor


def test_flying_falls_back_to_the_barometer_without_fresh_odom():
    f = fake(odom_z=0.30, altitude=0.25)
    f.odom = (time.monotonic() - 5.0, 0.0, 0.0, 0.30, 0.0)      # stale
    assert N._flying_locked(f) is True


def test_rpty_timeout_releases_sticks_only_when_a_message_is_overdue():
    """rc_io: no rpty for rpty_timeout -> override released (sticks centred, altitude hold); nothing happens without an override."""
    from magisros.plugins import rc_io

    released, applied, warned = [], [], []
    node = types.SimpleNamespace(
        get_parameter=lambda n: types.SimpleNamespace(value=0.5),
        release_sticks=lambda src: released.append(src),
        set_sticks=lambda *a: applied.append(a),
        warn_throttled=lambda *a: warned.append(a))
    plug = types.SimpleNamespace(node=node, rpty=[1500, 1560, 1500, 1500], rpty_time=time.monotonic())
    plug._apply_rpty = lambda: rc_io.RcIoPlugin._apply_rpty(plug)

    rc_io.RcIoPlugin._hold_rpty(plug)             # fresh message: re-applied, not released
    assert applied and not released
    plug.rpty_time = time.monotonic() - 0.6       # 0.6 s old > 0.5 s timeout
    rc_io.RcIoPlugin._hold_rpty(plug)
    assert released == ["rpty"] and plug.rpty is None and warned
    released.clear()
    rc_io.RcIoPlugin._hold_rpty(plug)             # no override (controller let go): the timeout does not fire
    assert not released
