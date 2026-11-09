"""Interface to the C++ formation planner (plan_cli, built from formation_making/). No ROS.

The planner works around the formation centre (its parking ring is centred on (0, 0)), so plan()
shifts starts and slots by -centre, runs plan_cli and shifts the returned paths back.
"""
import subprocess
from dataclasses import dataclass, field
from typing import Dict, List, Sequence, Tuple

XYZ = Tuple[float, float, float]

PARAMS = ("D", "e_loc", "e_track", "e_drift", "e_z", "tol_goal", "dz_safe", "h", "z_min", "z_max",
          "K_max", "alpha", "W_max", "ds", "park_spots", "park_radius", "min_gap")
LEVELS = {1: "L1 straight lines", 2: "L2 altitude layers", 3: "L3 parking", 4: "L4 refused"}


@dataclass
class Phase:
    name: str                                            # L1, park, climb, cross, settle
    tier: int
    clearance: float
    waves: List[List[int]] = field(default_factory=list)  # drones moving together, in order
    paths: List[List[XYZ]] = field(default_factory=list)  # per drone; one point = stays put


@dataclass
class Plan:
    ok: bool = False
    level: int = 4
    inner_level: int = 0
    tier: int = 0
    layers: int = 0
    parked: int = -1
    clearance: float = 0.0
    cost: float = 0.0
    candidates: int = 0
    reason: str = ""
    assign: List[int] = field(default_factory=list)       # drone -> slot
    phases: List[Phase] = field(default_factory=list)


def parse(text: str) -> Plan:
    pl, ph = Plan(), None
    for line in text.splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == "plan":
            pl.ok = f[1] == "1"
            pl.level, pl.inner_level, pl.tier, pl.layers, pl.parked = (int(v) for v in f[2:7])
            pl.clearance, pl.cost, pl.candidates = float(f[7]), float(f[8]), int(f[9])
        elif f[0] == "reason":
            pl.reason = "" if line.strip() == "reason -" else line[len("reason "):].strip()
        elif f[0] == "assign":
            pl.assign = [int(v) for v in f[1:]]
        elif f[0] == "phase":
            ph = Phase(f[1], int(f[2]), float(f[3]))
            pl.phases.append(ph)
        elif f[0] == "wave":
            ph.waves.append([int(v) for v in f[1:]])
        elif f[0] == "path":
            d, n = int(f[1]), int(f[2])
            vals = [float(v) for v in f[3:3 + 3 * n]]
            while len(ph.paths) <= d:
                ph.paths.append([])
            ph.paths[d] = [tuple(vals[3 * k:3 * k + 3]) for k in range(n)]
        elif f[0] == "end":
            break
    return pl


def plan(cli: str, params: Dict[str, float], starts: Sequence[XYZ], slots: Sequence[XYZ],
         centre=(0.0, 0.0), timeout: float = 10.0) -> Plan:
    """Run the planner. starts / slots / returned paths are in the arena frame."""
    cx, cy = centre
    lines = ["param %s %r" % (k, float(params[k])) for k in PARAMS if k in params]
    lines += ["start %r %r %r" % (x - cx, y - cy, z) for x, y, z in starts]
    lines += ["slot %r %r %r" % (x - cx, y - cy, z) for x, y, z in slots]
    out = subprocess.run([cli], input="\n".join(lines) + "\n", stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                         universal_newlines=True, timeout=timeout)
    if out.returncode != 0:
        raise RuntimeError("plan_cli failed (%d): %s" % (out.returncode, out.stderr.strip()))
    pl = parse(out.stdout)
    for ph in pl.phases:
        ph.paths = [[(x + cx, y + cy, z) for x, y, z in p] for p in ph.paths]
    return pl


def describe(pl: Plan, names: Sequence[str]) -> str:
    if not pl.ok:
        return "REFUSED (L4): " + (pl.reason or "no safe plan")
    detail = {1: ", tier %d" % pl.tier, 2: ", %d layers" % pl.layers,
              3: ", then " + LEVELS.get(pl.inner_level, "?")}.get(pl.level, "")
    lines = ["%s%s: clearance margin %.2f m, cost %.2f m^2, %d Murty candidate(s)" % (
        LEVELS.get(pl.level, "level %d" % pl.level), detail, pl.clearance, pl.cost, pl.candidates),
        "  assignment: " + ", ".join("%s->slot%d" % (names[i], s) for i, s in enumerate(pl.assign))]
    if pl.parked >= 0:
        lines.append("  %s parks first" % names[pl.parked])
    for ph in pl.phases:
        waves = " | ".join("+".join(names[d] for d in w) for w in ph.waves) or "(nobody moves)"
        lines.append("  phase %-6s tier %d, margin %.2f m, waves: %s" % (ph.name, ph.tier, ph.clearance, waves))
    return "\n".join(lines)
