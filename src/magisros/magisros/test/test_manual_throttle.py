"""Manual throttle in flight (set_mode ANGLE while flying): the RC composition rules of
MagisRosNode, called on a stand-in object (no ROS node, no FCU)."""
import threading
import time
import types

import pytest

node_mod = pytest.importorskip("magisros.node")
from magisros.rc import AUX3_ALTHOLD, AUX3_MANUAL, NEUTRAL, THROTTLE_LOW  # noqa: E402

N = node_mod.MagisRosNode


class Logger:
    def info(self, *_):
        pass

    warn = info


def fake(altitude=1.0):
    n = types.SimpleNamespace()
    n.state_lock = threading.RLock()
    n.fcu = types.SimpleNamespace(connected=True)
    n.armed, n.arm_enabled, n.pluto_latch = True, True, False
    n._phase, n.altitude = None, altitude
    n.aux = [1800, 1000, AUX3_ALTHOLD, 1500]
    n._sticks, n._full, n._force_low_until = {}, None, 0.0
    n._manual_in_flight = False
    n.rc_timeout, n.tag = 0.5, "drone1"
    n.get_logger = lambda: Logger()
    n.warn_throttled = lambda *a, **k: None
    for name in ("_state_locked", "_assemble_rc_locked", "compute_rc", "request_manual_throttle",
                 "request_althold", "set_sticks", "release_sticks"):
        setattr(n, name, types.MethodType(getattr(N, name), n))
    return n


def test_manual_needs_flight_and_a_throttle_source():
    n = fake(altitude=0.05)                                    # on the ground
    n.set_sticks("rpty", 1500, 1500, 1500, 1500)
    assert n.request_manual_throttle()[0] is False
    n = fake()
    assert n.request_manual_throttle()[0] is False             # flying, but no throttle source
    n.set_sticks("rpty", 1500, 1500, None, 1500)               # source without throttle
    assert n.request_manual_throttle()[0] is False
    n.set_sticks("rpty", 1500, 1500, 1500, 1500)
    assert n.request_manual_throttle()[0] is True
    rc = n.compute_rc()
    assert rc[6] == AUX3_MANUAL and rc[2] == 1500              # mode and throttle in one frame


def test_release_reverts_to_althold_and_holds_instead_of_low_throttle():
    n = fake()
    n.set_sticks("rpty", 1500, 1500, 1520, 1500)
    assert n.request_manual_throttle()[0]
    assert n.compute_rc()[2] == 1520
    n.release_sticks("rpty")                                   # controller idle / rpty released
    rc = n.compute_rc()
    assert rc[6] == AUX3_ALTHOLD and rc[2] == NEUTRAL and not n._manual_in_flight
    assert rc[2] != THROTTLE_LOW


def test_stale_source_and_disarm_revert():
    n = fake()
    n.set_sticks("rpty", 1500, 1500, 1520, 1500)
    assert n.request_manual_throttle()[0]
    n._sticks["rpty"] = (time.monotonic() - 1.0, n._sticks["rpty"][1])   # older than rc_timeout
    assert n.compute_rc()[6] == AUX3_ALTHOLD
    n = fake()
    n.set_sticks("rpty", 1500, 1500, 1520, 1500)
    assert n.request_manual_throttle()[0]
    n.armed = False
    assert n.compute_rc()[6] == AUX3_ALTHOLD and not n._manual_in_flight


def test_ground_angle_unchanged():
    """ANGLE set on the ground (old use, set_aux) is not touched by the in-flight rule."""
    n = fake(altitude=0.0)
    n.armed = False
    n.aux[2] = AUX3_MANUAL
    rc = n.compute_rc()
    assert rc[6] == AUX3_MANUAL and rc[2] == THROTTLE_LOW
