"""evaluation.py on synthetic desired/actual trajectories with known errors."""
import csv
import math
import os

import numpy as np
import pytest

from magis_formation import evaluation


def _write(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(evaluation.COLS)
        w.writerows(rows)


def _flight(name, t, ref, act, state):
    rv = np.gradient(ref, t, axis=0)
    av = np.gradient(act, t, axis=0)
    return [[t[i], name, state[i]] + list(ref[i]) + list(rv[i]) + list(act[i]) + list(av[i]) for i in range(len(t))]


def _line(t, t0, T, a, b):
    """Min-jerk move a -> b starting at t0, lasting T."""
    tau = np.clip((t - t0) / T, 0.0, 1.0)
    s = tau ** 3 * (10 - 15 * tau + 6 * tau * tau)
    return np.asarray(a) + s[:, None] * (np.asarray(b) - np.asarray(a))


def test_known_lag_offset_and_pair_distance(tmp_path):
    t = np.arange(0.0, 20.0, 0.05)
    state = np.where((t >= 2.0) & (t <= 12.0), "wave", "hold")
    # drone1: x from 0 to 2 m; actual = desired delayed 0.3 s, plus 0.04 m sideways (y) and 0.02 m low
    ref1 = _line(t, 2.0, 10.0, (0, 0, 1), (2, 0, 1))
    act1 = _line(t, 2.3, 10.0, (0, 0, 1), (2, 0, 1)) + np.array([0.0, 0.04, -0.02])
    # drone2: holds 1 m away in y, tracked perfectly
    ref2 = np.tile([1.0, 1.0, 1.0], (len(t), 1))
    _write(os.path.join(str(tmp_path), "trajectory.csv"),
           _flight("drone1", t, ref1, act1, state) + _flight("drone2", t, ref2, ref2.copy(), ["hold"] * len(t)))

    data = evaluation.load(os.path.join(str(tmp_path), "trajectory.csv"))
    per, swarm = evaluation.evaluate(data)
    m1, m2 = per["drone1"], per["drone2"]

    assert m1["moves"] == 1 and m2["moves"] == 0
    assert m1["lag_s"] == pytest.approx(0.3, abs=0.03)
    # path deviation ignores the lag along the line: only the 0.04 sideways + 0.02 low remain
    assert m1["path_dev"]["max"] == pytest.approx(math.hypot(0.04, 0.02), abs=0.005)
    assert m1["cross"]["max"] == pytest.approx(math.hypot(0.04, 0.02), abs=0.005)
    assert m1["err_z"]["max"] == pytest.approx(0.02, abs=1e-6)
    assert m1["err_3d"]["max"] > m1["path_dev"]["max"]           # the lag shows up in the plain error
    assert m1["final_err"] == pytest.approx(math.hypot(0.04, 0.02), abs=1e-3)
    assert m2["err_3d"]["max"] == pytest.approx(0.0, abs=1e-9)
    # closest approach: drone1 passes x = 1 at y ~ 0.04 vs drone2 at (1, 1): about 0.96 m
    assert swarm["min_pair_actual"] == pytest.approx(0.96, abs=0.01)
    assert swarm["min_pair_desired"] == pytest.approx(1.0, abs=0.01)

    text = evaluation.run(str(tmp_path), plots=False)
    assert "drone1" in text and os.path.exists(os.path.join(str(tmp_path), "report.txt"))


def test_segments():
    assert evaluation.segments(["hold", "wave", "wave", "hold", "wave"]) == [(1, 3), (4, 5)]


def test_plots(tmp_path):
    pytest.importorskip("matplotlib")
    t = np.arange(0.0, 6.0, 0.05)
    ref = _line(t, 1.0, 4.0, (0, 0, 1), (1, 1, 1))
    st = np.where((t >= 1.0) & (t <= 5.0), "wave", "hold")
    _write(os.path.join(str(tmp_path), "trajectory.csv"),
           _flight("drone1", t, ref, ref + 0.01, st) + _flight("drone2", t, ref + [0, 1, 0], ref + [0, 1, 0], st))
    evaluation.run(str(tmp_path))
    for f in ("top_view.png", "xyz_vs_time.png", "error_vs_time.png", "pair_distance.png"):
        assert os.path.getsize(os.path.join(str(tmp_path), f)) > 1000


def test_recorder_interpolation():
    rec = pytest.importorskip("magis_formation.recorder")      # needs rclpy (dev container)
    ts = [0.0, 0.01, 0.02]
    vs = [(0.0,) * 6, (1.0,) * 6, (2.0,) * 6]
    assert rec.interpolate(ts, vs, 0.015)[0] == pytest.approx(1.5)
    assert rec.interpolate(ts, vs, -0.1) is None
    assert rec.interpolate(ts, vs, 0.5) is None
