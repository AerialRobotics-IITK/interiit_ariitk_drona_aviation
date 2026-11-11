"""The stick arbitration of the magisros node while a take-off climb is running (needs ROS: runs in the image)."""
import os
import sys
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
pytest.importorskip("rclpy")
pytest.importorskip("geometry_msgs")
node_mod = pytest.importorskip("magisros.node")

NEUTRAL, CLIMB = 1500, 1660


def _stub(sticks):
    """Just what MagisRosNode._assemble_rc_locked reads."""
    return types.SimpleNamespace(
        _full=None, aux=[1500, 1500, 1500, 1500], _sticks=sticks, rc_timeout=0.5, armed=True, _force_low_until=0.0,
        pluto_latch=True, tag="drone1", get_logger=lambda: types.SimpleNamespace(warn=lambda *_: None))


def _rc(sticks, now=100.0):
    return node_mod.MagisRosNode._assemble_rc_locked(_stub(sticks), now, True)[:4]


def test_takeoff_owns_the_throttle_but_the_controller_steers():
    """Lift-off: throttle from the take-off climb, roll / pitch / yaw from the position controller (rpty)."""
    sticks = {"takeoff": (99.99, [NEUTRAL, NEUTRAL, CLIMB, NEUTRAL]),
              "rpty": (99.995, [1530, 1470, 1500, 1510])}              # the controller's rpty is even the NEWER source
    assert _rc(sticks) == [1530, 1470, CLIMB, 1510]
    sticks["rpty"] = (99.90, [1530, 1470, 1500, 1510])                  # ... or the older one: the same
    assert _rc(sticks) == [1530, 1470, CLIMB, 1510]


def test_takeoff_alone_is_neutral_with_the_climb_throttle():
    assert _rc({"takeoff": (99.99, [NEUTRAL, NEUTRAL, CLIMB, NEUTRAL])}) == [NEUTRAL, NEUTRAL, CLIMB, NEUTRAL]


def test_a_stale_takeoff_stick_is_ignored():
    sticks = {"takeoff": (99.0, [NEUTRAL, NEUTRAL, CLIMB, NEUTRAL]),     # 1 s old, rc_timeout is 0.5 s
              "rpty": (99.99, [1530, 1470, 1620, 1510])}
    assert _rc(sticks) == [1530, 1470, 1620, 1510]                       # the controller owns everything again


def test_without_a_takeoff_the_newest_source_still_wins_entirely():
    sticks = {"rpty": (99.90, [1530, 1470, 1620, 1510]), "rc_override": (99.99, [1400, 1600, 1550, 1450])}
    assert _rc(sticks) == [1400, 1600, 1550, 1450]
    nothing = _rc({})                                                    # no source at all: neutral sticks, hold or low throttle
    assert nothing[0] == nothing[1] == nothing[3] == NEUTRAL and nothing[2] in (1000, 1500)
