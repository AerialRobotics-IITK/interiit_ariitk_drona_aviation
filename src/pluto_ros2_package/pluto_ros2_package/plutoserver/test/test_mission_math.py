"""Unit tests for the Task 1 math: assignment, shapes, trajectories, safety.

These do not start ROS nodes; they only exercise the pure functions that the
formation and trajectory nodes are built on.
"""

import itertools
import math
import random

from plutoserver.formations import (
    hungarian,
    make_formation,
    squared_distance_cost,
)
from plutoserver.safety import CbfVelocityFilter, minimum_pair_distance
from plutoserver.trajectory import MinJerkTrajectory
from plutoserver.wave import feasible_omega, smoothstep, wave_offset


SHAPE_PARAMS = {
    "formation_z": 1.5,
    "formation_min_spacing": 1.0,
    "line_axis": "x",
    "line_spacing": 1.2,
    "line_center_x": 0.0,
    "line_center_y": 0.0,
    "line_z_spacing": 0.0,
    "circle_radius": 1.5,
    "circle_center_x": 0.0,
    "circle_center_y": 0.0,
    "circle_start_angle": 0.0,
    "square_spacing": 2.0,
    "square_center_x": 0.0,
    "square_center_y": 0.0,
    "grid_spacing": 1.2,
    "grid_center_x": 0.0,
    "grid_center_y": 0.0,
}


def test_hungarian_matches_brute_force():
    rng = random.Random(7)
    n = 5
    for _ in range(100):
        cost = [[rng.random() for _ in range(n)] for _ in range(n)]
        assignment = hungarian(cost)
        assert sorted(assignment) == list(range(n))
        got = sum(cost[i][assignment[i]] for i in range(n))
        best = min(
            sum(cost[i][p[i]] for i in range(n))
            for p in itertools.permutations(range(n))
        )
        assert abs(got - best) < 1.0e-9


def test_hungarian_keeps_matching_starts():
    starts = [(0.0, 0.0, 1.5), (2.0, 0.0, 1.5), (4.0, 0.0, 1.5), (6.0, 0.0, 1.5)]
    assert hungarian(squared_distance_cost(starts, starts)) == [0, 1, 2, 3]


def test_shapes_have_the_right_size_and_spacing():
    for shape, count in (("line", 4), ("circle", 4), ("square", 4),
                         ("grid", 4), ("line", 1), ("circle", 1), ("grid", 7)):
        slots, _ = make_formation(shape, count, SHAPE_PARAMS, 3.4)
        assert len(slots) == count
        assert all(len(slot) == 3 for slot in slots)
        if count > 1:
            spacing = min(
                math.dist(a, b)
                for i, a in enumerate(slots)
                for b in slots[i + 1:]
            )
            assert spacing > 0.0


def test_line_slots_match_the_documented_example():
    slots, _ = make_formation("line", 4, SHAPE_PARAMS, 3.4)
    assert [round(slot[0], 2) for slot in slots] == [-1.8, -0.6, 0.6, 1.8]
    assert [round(slot[2], 2) for slot in slots] == [1.5, 1.5, 1.5, 1.5]


def test_min_jerk_obeys_limits_and_boundary_conditions():
    for target, v_max, a_max in (((3.0, 4.0, 1.0), 2.5, 2.0),
                                 ((1.0, 0.0, 1.0), 2.0, 2.0),
                                 ((10.0, 10.0, 1.0), 3.5, 2.0)):
        traj = MinJerkTrajectory((0.0, 0.0, 1.0), target, v_max, a_max,
                                 duration_safety=1.3, min_duration=0.5)
        samples = [traj.sample(traj.T * k / 400.0) for k in range(401)]
        speeds = [math.hypot(*sample[1]) for sample in samples]
        accels = [math.hypot(*sample[2]) for sample in samples]
        assert max(speeds) <= v_max + 1.0e-6
        assert max(accels) <= a_max + 1.0e-6

        p0, v0, a0 = samples[0]
        p1, v1, a1 = samples[-1]
        assert all(abs(p0[k] - (0.0, 0.0, 1.0)[k]) < 1.0e-9 for k in range(3))
        assert all(abs(c) < 1.0e-9 for c in tuple(v0) + tuple(a0) + tuple(v1) + tuple(a1))
        assert all(abs(p1[k] - target[k]) < 1.0e-9 for k in range(3))


def test_cbf_projection_separates_a_head_on_pair():
    safety = CbfVelocityFilter(d_safe=1.0, sensing_radius=5.0, gamma=1.5,
                               iterations=5, v_max=3.0)
    positions = [[-0.4, 0.0, 1.5], [0.4, 0.0, 1.5]]
    velocities = [[0.5, 0.0, 0.0], [-0.5, 0.0, 0.0]]
    nominal = [[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]]
    filtered = safety.filter(positions, velocities, nominal)
    # Relative velocity along the separation axis must no longer close the gap.
    assert filtered[1][0] - filtered[0][0] >= -1.0e-9


def test_pairwise_distance():
    assert minimum_pair_distance([[0.0, 0.0, 0.0], [3.0, 4.0, 0.0], [0.0, 0.0, 10.0]]) == 5.0
    assert minimum_pair_distance([[0.0, 0.0, 0.0]]) == float("inf")


def test_smoothstep_boundaries():
    assert smoothstep(-1.0) == 0.0
    assert smoothstep(0.0) == 0.0
    assert smoothstep(1.0) == 1.0
    assert smoothstep(2.0) == 1.0


def test_wave_starts_at_the_formation_position():
    # env(0) == 0, so the first wave setpoint is exactly the base slot.
    assert wave_offset(0, 0.0, 0.35, 1.885, 1.57, 3.0) == (0.0, 0.0, 0.0)
    assert wave_offset(3, 0.0, 0.35, 1.885, 1.57, 3.0) == (0.0, 0.0, 0.0)


def test_wave_offset_stays_inside_the_amplitude():
    amplitude = 0.35
    omega = 2.0 * math.pi * 0.3
    ramp = 3.0
    peak_velocity = 0.0
    peak_accel = 0.0
    dt = 1.0e-3
    previous = None
    previous_velocity = 0.0
    # Steady state (after the ramp): only the sinusoid remains.
    for k in range(6000):
        _, _, dz = wave_offset(0, ramp + k * dt, amplitude, omega, 1.57, ramp)
        assert abs(dz) <= amplitude + 1.0e-9
        if previous is not None:
            velocity = (dz - previous) / dt
            peak_velocity = max(peak_velocity, abs(velocity))
            if k > 10:
                peak_accel = max(peak_accel, abs(velocity - previous_velocity) / dt)
            previous_velocity = velocity
        previous = dz
    assert peak_velocity <= amplitude * omega + 0.02
    assert peak_accel <= amplitude * omega * omega + 0.10


def test_feasible_omega_respects_limits():
    # 1 m amplitude: 2*pi rad/s would need 6.28 m/s and 39.5 m/s^2.
    omega = feasible_omega(1.0, 2.0 * math.pi, 2.5, 2.0)
    assert omega <= 2.5 + 1.0e-9
    assert omega * omega <= 2.0 + 1.0e-9
    # Small amplitudes are not slowed down.
    assert feasible_omega(0.01, 1.0, 2.5, 2.0) == 1.0
