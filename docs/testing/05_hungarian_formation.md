# 5. Hungarian test (formation transition)

**Purpose.** The swarm moves smoothly into the requested formation: the drones are assigned to slots at least cost (Hungarian +
Murty), the paths are collision-free, the move groups fly in a safe order, and everyone ends on its slot.

## Where the code is
`src/high_level_controller/formation_transition/planning.cpp`: `hungarian()`, Murty k-best (`murtyCandidates()`), ladder L1 straight,
L2 altitude layers, L3 parking, L4 refused; `planPhase()` builds the move groups (at most `W_max` movers). The mission stages are
`PLANNING -> PRECHECK -> FLY_MOVE_GROUP -> SETTLE -> HOLD`.

## Setup
Hover test passed, swarm in HOVER. Slot positions come from `formation.centre`, `spacing` (0.50 m), `theta`, `line_axis`.
The planner needs starts at least `drone_diameter + min_gap + ds` = 0.40 m apart (centre to centre).

## Cases
| Case | Command | Expect |
|---|---|---|
| Line from the spawn grid | `FORMATION 4 line` | plan level L1, groups fly in order, HOLD, HOVER |
| Circle from the spawn grid | `FORMATION 4 circle` | same |
| Line -> circle -> line | the two commands one after the other | each from the previous formation, each OK |
| More drones | `FORMATION n ...` with n up to the swarm size | planning time stays small (ms) |
| Starts too close | two drones less than 0.40 m apart, then `FORMATION` | `plan refused: two starts closer than d_safe (+ sampling buffer)`, back to HOVER |
| Unknown shape | `FORMATION 4 v` | refused: only circle and line |
| STOP during a move | `STOP` mid-flight | drones hold where they are, END block lists the stop, HOVER |
| Overlap on / off | `planner.overlap_enabled` true / false | with true, `[OVERLAP]` lines and a shorter total time; false: one group at a time |

## Record and analyse
* The plan line: level, number of phases and move groups, assignment cost, rank (0 = best), min clearance, planning time.
* **Is the assignment optimal?** Cost is the sum of squared 3-D distances start to slot. Check offline:
  ```python
  import numpy as np
  from scipy.optimize import linear_sum_assignment
  starts = np.array([...])   # x y z of each drone before the command
  n = len(starts); r = 0.5 / (2*np.sin(np.pi/n))                     # circle, spacing 0.5
  slots = np.array([[r*np.cos(2*np.pi*j/n), r*np.sin(2*np.pi*j/n), 1.0] for j in range(n)])   # + formation.centre
  c = ((starts[:,None,:]-slots[None,:,:])**2).sum(2)
  i, j = linear_sum_assignment(c); print(c[i, j].sum())             # compare with the logged assignment cost
  ```
  A rank above 0 is allowed when a better assignment has no safe path (the planner takes the next best that does).
* Minimum distance between any two drones during the move, from the flight logs (all `drone<K>.csv`, same `t`): `swarm_xy.png` shows the paths.
* End error to the slot at HOLD (`x_d - x` ...); duration of each stage (`[STAGE]` lines have the times); number of replans, freezes (`[SAFETY] move group frozen`).
* Smoothness: `vx, vy, vz` and `cmd_*` during the move; the min-jerk path starts and ends at rest.

## Pass criteria (proposed, adjust)
* every case ends in `FORMATION_MAKING_* -> HOVER (formation complete)` with every drone within `settle_tol` (0.10 m) of its slot;
* distance between any two drones stays above the planner clearance (0.35 m centre to centre), the filter / freeze never acts on planned motion;
* the logged assignment cost equals the offline optimum when rank is 0;
* refusals happen with the right text and the swarm stays in HOVER.
