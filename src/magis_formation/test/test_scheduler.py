"""scheduler.py: a drone that clashes with another starts only when that one has arrived."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from magis_formation.scheduler import DONE, MOVE, SETTLE, WAIT, PhaseScheduler  # noqa: E402


def sched(paths, w_max=10):
    return PhaseScheduler(paths, d_safe=0.35, d_pair=0.35, dz_layer=0.20, ds=0.05, w_max=w_max)


def finish(s, k):
    s.profile_done(k)
    assert s.state[k] == SETTLE
    s.arrived(k)
    assert s.state[k] == DONE


def test_drones_that_do_not_clash_fly_together():
    s = sched([[(-1, -1, 1), (-1, 0, 1)], [(1, -1, 1), (1, 0, 1)]])
    assert sorted(s.ready()) == [0, 1]
    s.start(0)
    assert s.ready() == [1]


def test_crossing_paths_one_after_the_other():
    s = sched([[(-1, -1, 1), (1, 1, 1)], [(-1, 1, 1), (1, -1, 1)]])   # an X: the paths cross at (0, 0)
    assert s.clash[0][1] and not s.after[0] and not s.after[1]       # no order, just not together
    first = s.ready()[0]
    other = 1 - first
    s.start(first)
    assert s.ready() == [] and "crosses" in s.why_not(other)
    s.profile_done(first)
    assert s.ready() == []                                            # still settling: still waits
    s.arrived(first)
    assert s.ready() == [other]


def test_path_over_a_start_waits_until_that_drone_has_arrived():
    # drone 0 flies along y = 0 right through drone 1's start (0, 0); drone 1 flies away along +y
    s = sched([[(-1, 0, 1), (1, 0, 1)], [(0, 0, 1), (0, 2, 1)]])
    assert s.after[0] == {1} and not s.after[1]
    assert s.ready() == [1] and "waits for drone 1 to arrive" in s.why_not(0)
    s.start(1)
    assert s.ready() == []
    finish(s, 1)
    assert s.ready() == [0]
    s.start(0)
    finish(s, 0)
    assert s.finished


def test_path_over_a_slot_goes_first():
    # drone 1 lands at (0, 0), right on drone 0's path: drone 0 must pass before drone 1 arrives
    s = sched([[(-1, 0, 1), (1, 0, 1)], [(0, 2, 1), (0, 0, 1)]])
    assert s.after[1] == {0}
    assert s.ready() == [0]
    s.start(0)
    finish(s, 0)
    assert s.ready() == [1]


def test_w_max_one_is_strictly_one_at_a_time():
    s = sched([[(-1, -1, 1), (-1, 0, 1)], [(1, -1, 1), (1, 0, 1)]], w_max=1)
    k = s.ready()[0]
    s.start(k)
    assert s.ready() == [] and "w_max" in s.why_not(1 - k)


def test_drone_that_stays_put_is_done_from_the_start():
    s = sched([[(0, 0, 1)], [(1, -1, 1), (1, 0, 1)]])
    assert s.state[0] == DONE and s.ready() == [1]


def test_swap_is_refused():
    with pytest.raises(ValueError):
        sched([[(0, 0, 1), (2, 0, 1)], [(2, 0, 1), (0, 0, 1)]])


def test_states_are_checked():
    s = sched([[(-1, -1, 1), (-1, 0, 1)]])
    with pytest.raises(AssertionError):
        s.arrived(0)
    assert s.state[0] == WAIT
    s.start(0)
    assert s.state[0] == MOVE
