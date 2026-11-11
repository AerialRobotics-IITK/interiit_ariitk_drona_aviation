"""Run-time safety checks of formation_makin.md sections 13.2 / 13.3. No ROS.

Margins follow the planner: a pair is safe when it is farther than rh horizontally OR farther than
rv vertically (vertical cylinders).
"""
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Sequence, Tuple

from .trajectory import dist_to_path, path_length, point_at

XYZ = Tuple[float, float, float]


@dataclass
class SafetyParams:
    d_safe: float = 0.35       # mover vs standing drone (planner: D + min_gap)
    d_stop: float = 0.28       # live pair gap that freezes the carrot
    dz_layer: float = 0.90     # vertical separation that counts as "not at the same height"
    tol_path: float = 0.30     # mover farther than this from its path -> freeze
    max_lead: float = 0.40     # mover farther than this behind its carrot -> slow down / wait
    fence: Tuple[float, float, float, float] = (-3.0, 3.0, -3.0, 3.0)   # xmin, xmax, ymin, ymax
    z_min: float = 0.2
    z_max: float = 2.5


def margin(a: XYZ, b: XYZ, rh: float, rv: float) -> float:
    return max(math.hypot(a[0] - b[0], a[1] - b[1]) - rh, abs(a[2] - b[2]) - rv)


def path_point_margin(path: Sequence[XYZ], q: XYZ, rh: float, rv: float, ds: float = 0.05) -> float:
    L = path_length(path)
    n = max(1, int(math.ceil(L / ds)))
    return min(margin(point_at(path, L * k / n), q, rh, rv) for k in range(n + 1))


def in_fence(p: XYZ, s: SafetyParams) -> bool:
    return s.fence[0] <= p[0] <= s.fence[1] and s.fence[2] <= p[1] <= s.fence[3] and s.z_min <= p[2] <= s.z_max


def blocked(paths: Dict[str, Sequence[XYZ]], others: Dict[str, XYZ], s: SafetyParams) -> List[str]:
    """Section 13.2: movers' paths against the real positions of everyone else (empty = clear)."""
    out = []
    for d, path in paths.items():
        for o, q in others.items():
            m = path_point_margin(path, q, s.d_safe, s.dz_layer)
            if m < 0:
                out.append("%s path vs %s (%.2f m short)" % (d, o, -m))
    return out


def freeze_reason(positions: Dict[str, XYZ], movers: Iterable[str], paths: Dict[str, Sequence[XYZ]],
                  carrots: Dict[str, XYZ], s: SafetyParams) -> str:
    """Section 13.3, every tick: '' = keep moving, else why the carrot must stop.
    carrots=None skips the 'behind its carrot' check (velocity-setpoint mode has no carrot to catch up to)."""
    movers = set(movers)
    names = sorted(positions)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if a not in movers and b not in movers:
                continue
            pa, pb = positions[a], positions[b]
            hg = math.hypot(pa[0] - pb[0], pa[1] - pb[1])
            if hg < s.d_stop and abs(pa[2] - pb[2]) < s.dz_layer:
                return "%s and %s %.2f m apart (< d_stop %.2f)" % (a, b, hg, s.d_stop)
    for d in sorted(movers):
        if d not in positions:
            return "%s has no position" % d
        off = dist_to_path(positions[d], paths[d])
        if off > s.tol_path:
            return "%s %.2f m off its path (> tol_path %.2f)" % (d, off, s.tol_path)
        if carrots is None:
            continue
        lag = math.dist(positions[d], carrots[d])
        if lag > s.max_lead:
            return "%s %.2f m behind its carrot" % (d, lag)
    return ""
