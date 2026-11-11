"""Who may start moving now: per-drone, event-driven scheduling of one plan phase. No ROS.

Each drone of a phase is in one state:

    WAIT    at its start, not moving yet
    MOVE    flying its path (velocity setpoints along the min-jerk profile)
    SETTLE  profile finished; the controller holds the slot (cmd_pos) until the drone is inside
            tol_goal for t_settle
    DONE    arrived (or never had to move)

A WAIT drone may start as soon as, and only as long as:
  1. every drone it must follow is DONE (precedence, the planner's Tier 2 rules):
       its path passes the START of drone j  -> j must have left: wait until j is DONE
       its path passes the SLOT  of drone j  -> it must pass before j arrives: j waits for it
  2. its path is clear (>= d_pair) of the path of every drone in MOVE or SETTLE
     (two drones whose paths come close never fly at the same time, whatever the timing)
  3. its path is clear (>= d_safe) of every other drone that is standing at a planned point
     (WAIT drones at their start, DONE drones at their slot)
  4. fewer than w_max drones are in MOVE or SETTLE.
So a drone that clashes with another waits exactly until that one has arrived, and drones that do
not clash fly at the same time. The precedence graph is acyclic (the planner refuses otherwise), so
the phase always finishes.
"""
import math
from typing import List, Sequence, Tuple

from .safety import margin
from .trajectory import path_length, point_at

XYZ = Tuple[float, float, float]
WAIT, MOVE, SETTLE, DONE = "wait", "move", "settle", "done"


def sample(path: Sequence[XYZ], ds: float) -> List[XYZ]:
    L = path_length(path)
    n = max(1, int(math.ceil(L / ds)))
    return [point_at(path, L * k / n) for k in range(n + 1)]


def point_margin(samples: Sequence[XYZ], q: XYZ, rh: float, rv: float) -> float:
    return min(margin(p, q, rh, rv) for p in samples)


def path_margin(sa: Sequence[XYZ], sb: Sequence[XYZ], rh: float, rv: float) -> float:
    """Smallest margin between any point of path a and any point of path b (any timing)."""
    return min(margin(p, q, rh, rv) for p in sa for q in sb)


class PhaseScheduler:
    def __init__(self, paths: Sequence[Sequence[XYZ]], d_safe: float, d_pair: float, dz_layer: float,
                 ds: float = 0.05, w_max: int = 10, names: Sequence[str] = ()):
        self.names = list(names) or ["drone %d" % i for i in range(len(paths))]
        self.paths = [[tuple(q) for q in p] for p in paths]
        n = len(self.paths)
        self.w_max = max(1, int(w_max))
        self.length = [path_length(p) for p in self.paths]
        moving = [L > 1e-6 for L in self.length]
        S = [sample(p, ds) for p in self.paths]
        self.state = [WAIT if moving[i] else DONE for i in range(n)]

        # 1. precedence: after[k] = drones k must wait for (until DONE)
        self.after: List[set] = [set() for _ in range(n)]
        for k in range(n):
            if not moving[k]:
                continue
            for j in range(n):
                if j == k:
                    continue
                near_start = point_margin(S[k], self.paths[j][0], d_safe, dz_layer) < 0
                near_slot = point_margin(S[k], self.paths[j][-1], d_safe, dz_layer) < 0 if moving[j] else near_start
                if near_start and near_slot:
                    raise ValueError("drone %d's path is blocked by drone %d both before and after it moves" % (k, j))
                if near_start:
                    self.after[k].add(j)          # j leaves first, k follows when j has arrived
                if near_slot:
                    self.after[j].add(k)          # k passes first, j follows when k has arrived
        # 2. pairs that may not fly at the same time
        self.clash = [[False] * n for _ in range(n)]
        for a in range(n):
            for b in range(a + 1, n):
                if moving[a] and moving[b] and path_margin(S[a], S[b], d_pair, dz_layer) < 0:
                    self.clash[a][b] = self.clash[b][a] = True
        # 3. path vs standing points, per state of the other drone
        self.blocks_start = [[point_margin(S[k], self.paths[o][0], d_safe, dz_layer) < 0 if moving[k] and o != k
                              else False for o in range(n)] for k in range(n)]
        self.blocks_slot = [[point_margin(S[k], self.paths[o][-1], d_safe, dz_layer) < 0 if moving[k] and o != k
                             else False for o in range(n)] for k in range(n)]
        self._check_acyclic()

    def _check_acyclic(self):
        n = len(self.paths)
        seen, stack = [0] * n, set()

        def visit(v):
            if v in stack:
                raise ValueError("circular wait between drones (the planner should have refused)")
            if seen[v]:
                return
            stack.add(v)
            for w in self.after[v]:
                visit(w)
            stack.discard(v)
            seen[v] = 1
        for v in range(n):
            visit(v)

    # ---- queries ---------------------------------------------------------------------------------
    def why_not(self, k: int) -> str:
        """'' if drone k may start now, else the reason (for logs)."""
        if self.state[k] != WAIT:
            return "not waiting"
        busy = [o for o, s in enumerate(self.state) if s in (MOVE, SETTLE)]
        pending = sorted(j for j in self.after[k] if self.state[j] != DONE)
        if pending:
            return "waits for %s to arrive" % ", ".join(self.names[j] for j in pending)
        clash = [o for o in busy if self.clash[k][o]]
        if clash:
            return "path crosses the path of moving %s" % ", ".join(self.names[o] for o in clash)
        for o, s in enumerate(self.state):
            if o == k:
                continue
            if s == WAIT and self.blocks_start[k][o]:
                return "path passes standing %s" % self.names[o]
            if s == DONE and self.blocks_slot[k][o] and self.length[o] > 1e-6:
                return "path passes %s at its slot" % self.names[o]
        if len(busy) >= self.w_max:
            return "%d drones already moving (w_max)" % len(busy)
        return ""

    def ready(self) -> List[int]:
        """Drones that may start now, longest path first. Starting one changes what the others
        may do, so the caller starts them one by one (start() then ready() again)."""
        cand = [k for k, s in enumerate(self.state) if s == WAIT and not self.why_not(k)]
        return sorted(cand, key=lambda k: -self.length[k])

    def start(self, k: int):
        assert self.state[k] == WAIT, "drone %d is %s" % (k, self.state[k])
        self.state[k] = MOVE

    def profile_done(self, k: int):
        assert self.state[k] == MOVE
        self.state[k] = SETTLE

    def arrived(self, k: int):
        assert self.state[k] == SETTLE
        self.state[k] = DONE

    @property
    def finished(self) -> bool:
        return all(s == DONE for s in self.state)

    def summary(self, names: Sequence[str]) -> str:
        parts = []
        for k, deps in enumerate(self.after):
            if self.length[k] <= 1e-6:
                continue
            parts.append("%s after %s" % (names[k], "+".join(names[j] for j in sorted(deps))) if deps
                         else "%s free" % names[k])
        clashes = ["%s/%s" % (names[a], names[b]) for a in range(len(names)) for b in range(a + 1, len(names))
                   if self.clash[a][b]]
        return "; ".join(parts) + (" | never together: " + ", ".join(clashes) if clashes else "")
