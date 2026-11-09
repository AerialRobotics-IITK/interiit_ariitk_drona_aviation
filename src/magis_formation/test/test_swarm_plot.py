"""SwarmData (swarm_plot.py, no ROS): pairing of formation command and drone, stats, take-off."""
import math

import pytest

core = pytest.importorskip("magis_control.core")   # the row layout comes from magis_control
from magis_formation.swarm_plot import SwarmData  # noqa: E402

F = {name: i for i, name in enumerate(core.TRACKING_FIELDS)}


def row(t, mode, ref_pos, pos, ref_vel, vel):
    r = [0.0] * len(core.TRACKING_FIELDS)
    r[F["t"]], r[F["mode"]] = t, mode
    for k, a in enumerate("xyz"):
        r[F["ref_pos_" + a]], r[F["meas_pos_" + a]] = ref_pos[k], pos[k]
        r[F["ref_vel_" + a]], r[F["meas_vel_" + a]] = ref_vel[k], vel[k]
    return r


def test_take_off_rows_open_but_do_not_count():
    d = SwarmData(["drone1", "drone2"])
    assert not d.any_flying
    d.add_row("drone1", row(10.0, 0.0, (0, 0, 1), (0, 0, 0.3), (0, 0, 0.4), (0, 0, 0.4)))   # take-off
    snap = d.snapshot()
    assert d.any_flying and snap["drone1"]["flying"] and not snap["drone1"]["formation"]
    assert snap["drone1"]["stats"].n == 0 and not snap["drone2"]["flying"]


def test_position_mode_counts_once_the_formation_has_started():
    """magis_formation sends cmd_pos while a drone waits, settles and holds: those rows count once any
    drone has flown a velocity profile (before that, position mode is the take-off)."""
    d = SwarmData(["drone1", "drone2"])
    d.add_row("drone2", row(10.0, 0.0, (0, 0, 1), (0, 0, 0.9), (0, 0, 0), (0, 0, 0)))      # take-off: skipped
    d.add_row("drone1", row(10.1, 1.0, (0.5, 0, 1), (0.5, 0, 1), (0.2, 0, 0), (0.2, 0, 0)))  # drone1 moves
    d.add_row("drone2", row(10.2, 0.0, (0, 0, 1), (0.03, 0, 1), (0, 0, 0), (0, 0, 0)))    # drone2 waits on cmd_pos
    d.add_row("drone1", row(10.3, 0.0, (1, 0, 1), (0.98, 0, 1), (0, 0, 0), (0, 0, 0)))    # drone1 settles on cmd_pos
    s = d.snapshot()
    assert s["drone2"]["formation"] and s["drone2"]["stats"].n == 1
    assert math.isclose(s["drone2"]["stats"].max_pos, 0.03)
    assert s["drone1"]["stats"].n == 2


def test_errors_are_command_minus_drone():
    d = SwarmData(["drone1"])
    for k in range(100):
        d.add_row("drone1", row(10.0 + 0.02 * k, 1.0, (1.0, 0.0, 1.0), (0.97, 0.04, 1.0),
                                (0.2, 0.0, 0.0), (0.2, 0.05, 0.0)))
    s = d.snapshot()["drone1"]
    assert s["formation"] and s["stats"].n == 100
    assert math.isclose(s["stats"].rms_pos, 0.05) and math.isclose(s["stats"].max_pos, 0.05)
    assert math.isclose(s["stats"].rms_vel, 0.05)
    assert math.isclose(s["window"][0].t, 0.0) and len(s["window"]) == 100
    assert "drone1" in "\n".join(d.summary())


def test_rolling_window_and_restart():
    d = SwarmData(["drone1"], window_sec=5.0)
    for k in range(1000):                                      # 20 s at 50 Hz
        d.add_row("drone1", row(0.02 * k, 1.0, (0, 0, 1), (0, 0, 1), (0, 0, 0), (0, 0, 0)))
    w = d.snapshot()["drone1"]["window"]
    assert w[-1].t - w[0].t <= 5.0 and d.snapshot()["drone1"]["stats"].n == 1000
    d.add_row("drone1", row(0.5, 1.0, (0, 0, 1), (0, 0, 1), (0, 0, 0), (0, 0, 0)))   # sim restarted
    assert d.snapshot()["drone1"]["stats"].n == 1


def test_unknown_drone_and_short_row_ignored():
    d = SwarmData(["drone1"])
    d.add_row("drone9", row(1.0, 1.0, (0, 0, 1), (0, 0, 1), (0, 0, 0), (0, 0, 0)))
    d.add_row("drone1", [1.0, 1.0])
    assert not d.any_flying


def test_trail_and_latest_position_include_take_off():
    d = SwarmData(["drone1"])
    for k in range(50):                                       # 1 s take-off at 50 Hz -> 10 trail points
        d.add_row("drone1", row(0.02 * k, 0.0, (0, 0, 1), (0.5, 0.2, 0.02 * k), (0, 0, 0), (0, 0, 0.5)))
    s = d.snapshot()["drone1"]
    assert len(s["trail"]) == 10 and s["trail"][0] == (0.5, 0.2)
    assert s["pos"] == (0.5, 0.2, 0.98) and s["ref"] is None   # no formation reference yet
    d.add_row("drone1", row(1.0, 1.0, (0.3, 0.0, 1.0), (0.5, 0.2, 1.0), (0, 0, 0), (0, 0, 0)))
    assert d.snapshot()["drone1"]["ref"] == (0.3, 0.0, 1.0)


def test_closest_pair_and_in_slots():
    from magis_formation.swarm_plot import closest_pair, in_slots
    pos = {"drone1": (0.0, 0.0, 1.0), "drone2": (0.3, 0.0, 1.0), "drone3": (1.0, 0.0, 1.0), "drone4": None}
    assert closest_pair(pos) == (0.3, "drone1", "drone2")
    assert closest_pair({"drone1": (0, 0, 1)}) is None
    slots = [(0.0, 0.05, 1.0), (1.0, 0.0, 1.0), (5.0, 5.0, 1.0)]
    assert in_slots(pos, slots, 0.10) == 2
