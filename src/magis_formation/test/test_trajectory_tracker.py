"""trajectory.py: min-jerk, synchronised waves, freeze ramp, and the velocity setpoints it produces."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from magis_formation.trajectory import (PEAK_ACCEL, PEAK_SPEED, Progress, WaveTrajectory, direction_at,  # noqa: E402
                                        dist_to_path, duration, min_jerk, path_length, point_at)


def test_polyline_helpers():
    path = [(0, 0, 1), (1, 0, 1), (1, 1, 1)]
    assert path_length(path) == pytest.approx(2.0)
    assert point_at(path, 1.5) == pytest.approx((1.0, 0.5, 1.0))
    assert direction_at(path, 0.5) == pytest.approx((1, 0, 0))
    assert direction_at(path, 1.5) == pytest.approx((0, 1, 0))
    assert direction_at(path, 9.0) == pytest.approx((0, 1, 0))
    assert dist_to_path((0.5, 0.2, 1), path) == pytest.approx(0.2)


def test_min_jerk_profile():
    assert min_jerk(0) == (0, 0, 0) and min_jerk(1) == pytest.approx((1, 0, 0))
    assert min_jerk(0.5)[1] == pytest.approx(PEAK_SPEED)
    peak_acc = max(abs(min_jerk(k / 1000)[2]) for k in range(1001))
    assert peak_acc == pytest.approx(PEAK_ACCEL, rel=1e-3)


def test_duration_respects_speed_and_accel():
    T = duration(1.0, v_max=0.25, a_max=0.25)
    assert PEAK_SPEED * 1.0 / T <= 0.25 + 1e-9 and PEAK_ACCEL * 1.0 / T ** 2 <= 0.25 + 1e-9
    assert duration(0.0, 0.25, 0.25) == 0.0


def test_wave_is_synchronised_and_smooth():
    w = WaveTrajectory({0: [(0, 0, 1), (2, 0, 1)], 1: [(0, 1, 1), (0, 1.5, 1)]}, v_max=0.25, a_max=0.25)
    for d in (0, 1):                                   # start and end at rest, on the path ends
        p0, v0 = w.sample(d, 0.0)
        p1, v1 = w.sample(d, 1.0)
        assert p0 == pytest.approx(w.paths[d][0]) and p1 == pytest.approx(w.paths[d][-1])
        assert math.hypot(*v0) == 0 and math.hypot(*v1) == pytest.approx(0)
    dt, n = 0.01, int(w.T / 0.01)
    speeds = [math.hypot(*w.sample(0, k * dt / w.T)[1]) for k in range(n + 1)]
    assert max(speeds) <= 0.25 + 1e-6                  # the longest path sets the pace
    acc = [abs(b - a) / dt for a, b in zip(speeds, speeds[1:])]
    assert max(acc) <= 0.25 + 1e-2
    assert w.sample(1, 0.5)[0][1] == pytest.approx(1.25)   # the short path is halfway too


def test_progress_freeze_ramps_down_and_up():
    pr = Progress(T=10.0, ramp=0.5)
    for _ in range(20):
        pr.step(0.05, go=True)
    tau_before = pr.tau
    scales = []
    for _ in range(20):                                # frozen: scale ramps to 0 over 0.5 s
        pr.step(0.05, go=False)
        scales.append(pr.scale)
    assert scales[0] == pytest.approx(0.9) and scales[-1] == 0.0
    frozen_tau = pr.tau
    pr.step(0.05, go=False)
    assert pr.tau == frozen_tau and frozen_tau > tau_before
    for _ in range(400):
        pr.step(0.05, go=True)
    assert pr.finished


def _fly_velocity_setpoints(path, drift=(0.0, 0.0, 0.0), lag=0.3, dt=0.05):
    """Point mass whose velocity follows the setpoint with a first-order lag (like magis_control's
    velocity loop), plus a constant drift (wind). Only the ideal velocity is sent: no error term."""
    w = WaveTrajectory({0: path}, v_max=0.25, a_max=0.25)
    pr = Progress(w.T)
    pos, vel = list(path[0]), [0.0, 0.0, 0.0]
    worst, prev, max_jump = 0.0, (0.0, 0.0, 0.0), 0.0
    for _ in range(int((w.T + 5) / dt)):
        _, v_sp = w.sample(0, pr.tau, pr.scale)
        max_jump = max(max_jump, math.dist(v_sp, prev))
        prev = v_sp
        for k in range(3):
            vel[k] += dt / lag * (v_sp[k] - vel[k])
            pos[k] += (vel[k] + drift[k]) * dt
        worst = max(worst, dist_to_path(tuple(pos), w.paths[0]))
        pr.step(dt, go=True)
    return pos, worst, max_jump, w.T


def test_velocity_setpoints_alone_reach_the_slot_without_disturbance():
    pos, worst, max_jump, _ = _fly_velocity_setpoints([(0, 0, 1), (1.5, 0.5, 1)])
    assert math.dist(pos, (1.5, 0.5, 1)) < 0.01        # the lag delays, it does not shorten the move
    assert worst < 0.01
    assert max_jump < 0.02                             # smooth setpoints: no velocity steps


def test_velocity_setpoints_alone_drift_off_the_slot():
    """Why the drone gets cmd_pos at its slot when the profile ends: with no error term a 2 cm/s
    drift moves it 2 cm per second of flight, and nothing brings it back."""
    pos, _, _, T = _fly_velocity_setpoints([(0, 0, 1), (1.5, 0.5, 1)], drift=(0.0, 0.02, 0.0))
    assert math.dist(pos, (1.5, 0.5, 1)) == pytest.approx(0.02 * (T + 5), rel=0.05)
    assert math.dist(pos, (1.5, 0.5, 1)) > 0.10        # outside tol_goal: would never "arrive"
