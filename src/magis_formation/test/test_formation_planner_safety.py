"""formation.py (circle / line, 0.40 m), planner.py (plan_cli wrapper) and safety.py (run-time checks)."""
import glob
import math
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))

from magis_formation import formation, planner, safety  # noqa: E402


def find_cli():
    ws = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
    cands = [os.environ.get("PLAN_CLI", "")]
    cands += glob.glob(os.path.join(ws, "install", "magis_formation", "lib", "magis_formation", "plan_cli"))
    cands += glob.glob(os.path.join(ws, "build", "magis_formation", "plan_cli"))
    return next((c for c in cands if c and os.access(c, os.X_OK)), None)


CLI = find_cli()
needs_cli = pytest.mark.skipif(CLI is None, reason="plan_cli not built (colcon build first)")
P = {"D": 0.20, "min_gap": 0.15, "h": 1.0, "z_min": 0.5, "z_max": 2.3, "dz_safe": 0.8, "e_z": 0.05,
     "W_max": 1, "ds": 0.05, "park_radius": 2.0}


# ---- formation ----------------------------------------------------------------------------------
def test_only_circle_and_line():
    assert sorted(formation.SHAPES) == ["circle", "line"]
    assert formation.SPACING == pytest.approx(0.40)
    for bad in ("square", "grid", "star"):
        with pytest.raises(ValueError):
            formation.slots(bad, 4)


def test_placement_centre_heading_height():
    line = formation.slots("line", 3, centre=(1.0, 2.0), h=1.2)
    for got, want in zip(line, [(0.6, 2.0, 1.2), (1.0, 2.0, 1.2), (1.4, 2.0, 1.2)]):
        assert got == pytest.approx(want)
    rot = formation.slots("line", 2, theta=math.pi / 2)
    assert rot[0][:2] == pytest.approx((0.0, -0.2), abs=1e-9)
    assert formation.slots("circle", 1) == [(0.0, 0.0, 1.0)]          # one drone: the centre


@pytest.mark.parametrize("n", range(2, 11))
def test_circle_neighbours_are_40cm_apart(n):
    pts = formation.slots("circle", n, h=1.0)
    r = formation.circle_radius(n)
    for k in range(n):
        a, b = pts[k], pts[(k + 1) % n]
        assert math.dist(a, b) == pytest.approx(0.40)                  # equal neighbour spacing
        assert math.hypot(a[0], a[1]) == pytest.approx(r)              # centred on (0, 0)
        assert a[2] == 1.0                                            # at the formation height
    assert min(math.dist(p, q) for i, p in enumerate(pts) for q in pts[i + 1:]) == pytest.approx(0.40)


@pytest.mark.parametrize("n", range(1, 11))
def test_line_is_centred_and_40cm_apart(n):
    xs = [p[0] for p in formation.slots("line", n)]
    assert sum(xs) == pytest.approx(0.0)
    assert all(b - a == pytest.approx(0.40) for a, b in zip(xs, xs[1:]))


# ---- planner wrapper ------------------------------------------------------------------------------
def test_parse():
    txt = ("plan 1 2 0 0 2 -1 0.12 3.5 4\nreason -\nassign 1 0\nphase cross 1 0.2\nwave 0 1\n"
           "path 0 2 0 0 1 1 0 1\npath 1 1 1 0 1\nend\n")
    pl = planner.parse(txt)
    assert pl.ok and pl.level == 2 and pl.layers == 2 and pl.assign == [1, 0] and pl.reason == ""
    assert pl.phases[0].waves == [[0, 1]] and pl.phases[0].paths[1] == [(1.0, 0.0, 1.0)]
    assert "L2" in planner.describe(pl, ["a", "b"])


@needs_cli
def test_far_apart_is_l1():
    starts = [(-2.0, 1.5, 1.0), (2.0, 1.5, 1.0), (-2.0, -1.5, 1.0), (2.0, -1.5, 1.0)]
    pl = planner.plan(CLI, P, starts, formation.slots("circle", 4, h=1.0))
    assert pl.ok and pl.level == 1 and sorted(pl.assign) == [0, 1, 2, 3]


@needs_cli
def test_crossing_pair_planned_in_the_arena_frame():
    slots = formation.slots("line", 2, centre=(5.0, 5.0), h=1.0)
    pl = planner.plan(CLI, P, [(5.0, 5.6, 1.0), (5.0, 4.4, 1.0)], slots, centre=(5.0, 5.0))
    assert pl.ok
    for ph in pl.phases:
        for path in ph.paths:
            assert all(3.0 < q[0] < 7.0 and 3.0 < q[1] < 7.0 for q in path)


@needs_cli
def test_ten_drones_scale():
    starts = [(-2.0 + 0.9 * (k % 5), -1.6 + 3.2 * (k // 5), 1.0) for k in range(10)]
    pl = planner.plan(CLI, P, starts, formation.slots("circle", 10, h=1.0))
    assert pl.ok and len(pl.assign) == 10


@needs_cli
def test_refuses_overlapping_starts():
    starts = [(0.0, 0.0, 1.0), (0.05, 0.0, 1.0), (2.0, 2.0, 1.0), (-2.0, 2.0, 1.0)]
    pl = planner.plan(CLI, P, starts, formation.slots("circle", 4, h=1.0))
    assert not pl.ok and pl.reason


# ---- safety -------------------------------------------------------------------------------------
S = safety.SafetyParams()


def test_margin_vertical_separation_counts():
    assert safety.margin((0, 0, 1), (0.1, 0, 2), 0.35, 0.9) == pytest.approx(0.1)
    assert safety.margin((0, 0, 1), (0.1, 0, 1.5), 0.35, 0.9) < 0


def test_blocked_and_fence():
    path = {"d1": [(0, 0, 1), (2, 0, 1)]}
    assert safety.blocked(path, {"d2": (1.0, 0.1, 1.0)}, S)
    assert not safety.blocked(path, {"d2": (1.0, 1.0, 1.0)}, S)
    assert not safety.blocked(path, {"d2": (1.0, 0.1, 2.0)}, S)        # one layer up
    assert safety.in_fence((0, 0, 1), S) and not safety.in_fence((4, 0, 1), S)


def test_freeze_reasons():
    paths = {"a": [(0, 0, 1), (2, 0, 1)]}
    ok = safety.freeze_reason({"a": (0.5, 0, 1), "b": (0.5, 2, 1)}, ["a"], paths, {"a": (0.6, 0, 1)}, S)
    assert ok == ""
    assert "apart" in safety.freeze_reason({"a": (0.5, 0, 1), "b": (0.6, 0.1, 1)}, ["a"], paths, {"a": (0.6, 0, 1)}, S)
    assert "off its path" in safety.freeze_reason({"a": (0.5, 0.5, 1)}, ["a"], paths, {"a": (0.5, 0, 1)}, S)
    assert "behind" in safety.freeze_reason({"a": (0.1, 0, 1)}, ["a"], paths, {"a": (1.0, 0, 1)}, S)
    assert safety.freeze_reason({"a": (0.1, 0, 1)}, ["a"], paths, None, S) == ""   # no carrot: no lag rule
    # two standing drones close together do not freeze a mover elsewhere
    assert safety.freeze_reason({"a": (0.5, 0, 1), "b": (3, 3, 1), "c": (3.1, 3, 1)}, ["a"], paths,
                                {"a": (0.5, 0, 1)}, S) == ""
