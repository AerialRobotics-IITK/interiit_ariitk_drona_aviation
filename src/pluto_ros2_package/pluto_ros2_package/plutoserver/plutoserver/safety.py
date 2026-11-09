#!/usr/bin/env python3
"""Safety filters for the swarm.

Layer B (implemented here): pairwise control-barrier-function style velocity
projection.

For two drones i and j, with d = p_i - p_j and safety distance d_safe:

    h   = ||d||^2 - d_safe^2
    hdot = 2 d . (v_i - v_j)

The first-order CBF condition is

    hdot + gamma * h >= 0
    =>  d . (v_i - v_j) >= -gamma * h / 2

If a nominal velocity pair violates it, both velocities are projected apart:

    v_i += lambda * d
    v_j -= lambda * d
    lambda = (rhs - d . (v_i - v_j)) / (2 ||d||^2)

This gives smooth reciprocal avoidance (both agents share the correction), and
is a building block for the later ORCA/BVC + full HOCBF QP layer.
"""

import math


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _norm(a):
    return math.sqrt(_dot(a, a))


def minimum_pair_distance(positions):
    """Smallest inter-drone distance; ``inf`` if fewer than two positions."""
    best = float("inf")
    for i in range(len(positions)):
        for j in range(i + 1, len(positions)):
            dx = positions[i][0] - positions[j][0]
            dy = positions[i][1] - positions[j][1]
            dz = positions[i][2] - positions[j][2]
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            if dist < best:
                best = dist
    return best


class CbfVelocityFilter:
    """Reciprocal velocity projection using pairwise CBF constraints."""

    def __init__(self, d_safe=1.0, sensing_radius=4.0, gamma=1.5,
                 iterations=3, v_max=2.5):
        self.d_safe = float(d_safe)
        self.sensing_radius = float(sensing_radius)
        self.gamma = float(gamma)
        self.iterations = int(iterations)
        self.v_max = float(v_max)

    def filter(self, positions, velocities, nominal_velocities):
        """Return filtered velocity vectors.

        ``positions``, ``velocities`` and ``nominal_velocities`` are lists of
        [x, y, z] with the same length.  Grounded/non-flying drones can be
        included with zero nominal velocity so flying drones avoid them.
        """
        n = len(nominal_velocities)
        v = [[float(c) for c in vel] for vel in nominal_velocities]

        radius2 = self.sensing_radius * self.sensing_radius
        safe2 = self.d_safe * self.d_safe
        for _ in range(self.iterations):
            changed = False
            for i in range(n):
                for j in range(i + 1, n):
                    dx = positions[i][0] - positions[j][0]
                    dy = positions[i][1] - positions[j][1]
                    dz = positions[i][2] - positions[j][2]
                    dist2 = dx * dx + dy * dy + dz * dz
                    if dist2 > radius2 or dist2 < 1.0e-9:
                        continue

                    d = (dx, dy, dz)
                    rel = (
                        v[i][0] - v[j][0],
                        v[i][1] - v[j][1],
                        v[i][2] - v[j][2],
                    )
                    h = dist2 - safe2
                    rhs = -0.5 * self.gamma * h
                    rel_dot_d = _dot(d, rel)
                    if rel_dot_d >= rhs:
                        continue

                    lam = (rhs - rel_dot_d) / (2.0 * dist2)
                    v[i][0] += lam * dx
                    v[i][1] += lam * dy
                    v[i][2] += lam * dz
                    v[j][0] -= lam * dx
                    v[j][1] -= lam * dy
                    v[j][2] -= lam * dz
                    changed = True
            if not changed:
                break

        for i in range(n):
            speed = _norm(v[i])
            if speed > self.v_max:
                scale = self.v_max / speed
                v[i][0] *= scale
                v[i][1] *= scale
                v[i][2] *= scale

        return v
