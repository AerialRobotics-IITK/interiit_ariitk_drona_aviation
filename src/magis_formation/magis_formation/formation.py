"""Formation slots from (shape, number of drones). No ROS.

The distance between neighbouring drones in the finished formation is fixed: SPACING = 0.40 m.
  circle  N points evenly on a circle, neighbours SPACING apart: radius R = SPACING / (2 sin(pi / N))
  line    N points along x, SPACING apart
The formation is centred on `centre` (default (0, 0)), turned by `theta`, at height `h`.
"""
import math
from typing import Callable, Dict, List, Sequence, Tuple

XY = Tuple[float, float]
XYZ = Tuple[float, float, float]

SPACING = 0.40          # m between neighbouring drones in every formation

SHAPES: Dict[str, Callable[[int, float], List[XY]]] = {}


def shape(name: str):
    def register(fn):
        SHAPES[name] = fn
        return fn
    return register


def circle_radius(n: int, spacing: float = SPACING) -> float:
    """Radius of the circle on which n evenly spaced points are `spacing` apart (chord)."""
    return 0.0 if n < 2 else spacing / (2.0 * math.sin(math.pi / n))


@shape("circle")
def _circle(n: int, spacing: float) -> List[XY]:
    r = circle_radius(n, spacing)
    return [(r * math.cos(2 * math.pi * j / n), r * math.sin(2 * math.pi * j / n)) for j in range(n)]


@shape("line")
def _line(n: int, spacing: float) -> List[XY]:
    return [((j - (n - 1) / 2.0) * spacing, 0.0) for j in range(n)]


def place(offsets: Sequence[XY], centre: XY, theta: float, h: float) -> List[XYZ]:
    c, s = math.cos(theta), math.sin(theta)
    return [(centre[0] + c * x - s * y, centre[1] + s * x + c * y, h) for x, y in offsets]


def slots(kind: str, n: int, centre: XY = (0.0, 0.0), theta: float = 0.0, h: float = 1.0) -> List[XYZ]:
    """Slot positions in the arena frame, neighbours SPACING apart."""
    if kind not in SHAPES:
        raise ValueError("unknown formation '%s' (%s)" % (kind, ", ".join(sorted(SHAPES))))
    if n < 1:
        raise ValueError("need at least one drone")
    return place(SHAPES[kind](n, SPACING), centre, theta, h)
