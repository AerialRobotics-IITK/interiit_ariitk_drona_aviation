"""Smooth time-parametrised motion along planned paths. No ROS.

Every wave (drones moving together) shares one normalised time tau in [0, 1] and a minimum-jerk
profile s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5: position, velocity and acceleration are continuous,
and velocity and acceleration are zero at both ends. All drones of a wave start and finish together.

    peak speed   = 1.875 * L / T            -> T >= 1.875 L / v_max
    peak accel   = 5.7735 * L / T^2         -> T >= sqrt(5.7735 L / a_max)

Progress advances tau with a speed scale in [0, 1]: a freeze ramps the scale to 0 (the carrot
slows down instead of stopping dead) and back to 1 when the reason is gone.
"""
import math
from typing import Dict, Sequence, Tuple

XYZ = Tuple[float, float, float]
PEAK_SPEED = 1.875
PEAK_ACCEL = 10.0 / math.sqrt(3.0)


# ---- polylines -------------------------------------------------------------------------------
def path_length(path: Sequence[XYZ]) -> float:
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def point_at(path: Sequence[XYZ], s: float) -> XYZ:
    """Point at arc length s (clamped to the ends)."""
    if len(path) == 1 or s <= 0.0:
        return tuple(path[0])
    for a, b in zip(path, path[1:]):
        L = math.dist(a, b)
        if s <= L and L > 0.0:
            return tuple(a[k] + s / L * (b[k] - a[k]) for k in range(3))
        s -= L
    return tuple(path[-1])


def direction_at(path: Sequence[XYZ], s: float) -> XYZ:
    """Unit direction of the segment at arc length s (last non-empty segment past the end)."""
    last = (0.0, 0.0, 0.0)
    for a, b in zip(path, path[1:]):
        L = math.dist(a, b)
        if L <= 0.0:
            continue
        last = tuple((b[k] - a[k]) / L for k in range(3))
        if s <= L:
            return last
        s -= L
    return last


def dist_to_path(p: XYZ, path: Sequence[XYZ]) -> float:
    if len(path) == 1:
        return math.dist(p, path[0])
    best = math.inf
    for a, b in zip(path, path[1:]):
        ab = [b[k] - a[k] for k in range(3)]
        l2 = sum(v * v for v in ab)
        t = 0.0 if l2 == 0.0 else max(0.0, min(1.0, sum((p[k] - a[k]) * ab[k] for k in range(3)) / l2))
        best = min(best, math.dist(p, [a[k] + t * ab[k] for k in range(3)]))
    return best


# ---- profile ---------------------------------------------------------------------------------
def min_jerk(tau: float) -> Tuple[float, float, float]:
    """(s, ds/dtau, d2s/dtau2) of the minimum-jerk profile, tau clamped to [0, 1]."""
    t = min(max(tau, 0.0), 1.0)
    return (t ** 3 * (10 - 15 * t + 6 * t * t),
            30 * t * t * (1 - t) ** 2,
            60 * t * (1 - t) * (1 - 2 * t))


def duration(length: float, v_max: float, a_max: float, t_min: float = 1.0) -> float:
    """Shortest time for a min-jerk move of `length` within the speed and acceleration limits."""
    if length <= 0.0:
        return 0.0
    return max(PEAK_SPEED * length / v_max, math.sqrt(PEAK_ACCEL * length / a_max), t_min)


class WaveTrajectory:
    """Drones of one wave on their paths, synchronised on a common duration T."""

    def __init__(self, paths: Dict[int, Sequence[XYZ]], v_max: float, a_max: float):
        self.paths = {d: [tuple(q) for q in p] for d, p in paths.items()}
        self.length = {d: path_length(p) for d, p in self.paths.items()}
        self.T = max(duration(L, v_max, a_max) for L in self.length.values()) or 1e-3

    def sample(self, d: int, tau: float, rate: float = 1.0) -> Tuple[XYZ, XYZ]:
        """(position, velocity) of drone d at tau; rate = dtau/dt relative to 1/T (the speed scale)."""
        s, ds, _ = min_jerk(tau)
        L = self.length[d]
        pos = point_at(self.paths[d], s * L)
        speed = L * ds / self.T * rate
        return pos, tuple(speed * c for c in direction_at(self.paths[d], s * L))

    def end(self, d: int) -> XYZ:
        return self.paths[d][-1]


class Progress:
    """tau in [0, 1] advanced at scale/T per second; the scale ramps toward 1 (go) or 0 (hold)."""

    def __init__(self, T: float, ramp: float = 0.6):
        self.T, self.ramp = T, ramp
        self.tau, self.scale = 0.0, 1.0

    def step(self, dt: float, go: bool) -> None:
        target = 1.0 if go else 0.0
        delta = dt / self.ramp if self.ramp > 0.0 else 1.0
        self.scale += max(-delta, min(delta, target - self.scale))
        self.tau = min(1.0, self.tau + self.scale * dt / self.T)

    @property
    def finished(self) -> bool:
        return self.tau >= 1.0
