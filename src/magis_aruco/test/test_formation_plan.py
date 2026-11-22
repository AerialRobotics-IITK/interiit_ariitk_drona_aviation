"""Formation planning of aruco_formation_check: shape geometry and the occlusion-aware assignment (no simulation)."""
import math

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from magis_aruco.formation_check import FormationCheck   # noqa: E402


@pytest.fixture(scope="module")
def node():
    rclpy.init(args=["--ros-args", "-p", "center_x:=-0.08", "-p", "center_y:=0.23"])
    n = FormationCheck()
    yield n
    n.destroy_node()
    rclpy.shutdown()


GRID = [(-0.58, -0.27), (0.42, -0.27), (-0.58, 0.73), (0.42, 0.73)]       # the 4-drone take-off grid, 1 m apart around the centre


def test_shapes(node):
    c = np.array([-0.08, 0.23])
    circle = node.slots("circle")
    assert np.allclose([np.linalg.norm(s - c) for s in circle], node.p["circle_r"])
    rot = node.slots("circle_45")
    assert abs(math.degrees(math.atan2(*(rot[0] - c)[::-1])) - math.degrees(math.atan2(*(circle[0] - c)[::-1])) - 45.0) < 1e-6
    lx = node.slots("line_x")
    assert np.allclose([s[1] for s in lx], 0.23) and np.allclose(np.diff([s[0] for s in lx]), node.p["line_dx"])
    ly = node.slots("line_y")
    assert np.allclose([s[0] for s in ly], -0.08) and np.allclose(np.diff([s[1] for s in ly]), node.p["line_dy"])


def test_planned_assignment_keeps_clearance_and_layers(node):
    for k, (x, y) in enumerate(GRID):
        node.truth[k + 1] = np.array([x, y, 1.0])
    for name in ("line_x", "circle", "circle_45", "line_y", "line_x"):
        identity = node.min_clearance([node.truth[d][:2] for d in node.drones], node.slots(name))
        t = node.assign(name)
        assert node.clear_planned[name] >= max(identity, node.p["clearance"]) - 1e-9, (name, identity, node.clear_planned[name])
        assert sorted(round(p[2], 3) for p in t.values()) == sorted(round(node.z(k), 3) for k in range(node.n))      # one altitude layer each
        assert len({tuple(np.round(p[:2], 3)) for p in t.values()}) == node.n                                         # every slot taken once
        for d in node.drones:
            node.truth[d] = t[d]
