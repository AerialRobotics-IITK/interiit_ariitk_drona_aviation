# How a formation plan is made and executed

This is what happens between typing `FORMATION 10 circle` and the swarm being back in `HOVER`, including how move groups overlap.
Code paths are relative to `src/magis_swarm_control/`. Every number named here is a key in `config/` (file in brackets).

## 1. The whole path in one picture

```
FORMATION n shape (typed)
   |  mission_decision.cpp  startFormation()           refuses unless HOVER, shape circle|line, n >= 2, n healthy hovering drones
   v
PLANNING   (worker thread, std::async)                planning.cpp  planFormation()
   |   slots -> Hungarian + Murty -> L1 / L2 / L3 / refuse -> phases -> move groups (+ release points)
   v
PRECHECK   next group's paths vs the REAL positions of everyone that does not move in it      separation_checker.cpp  precheck()
   |  clear: start the group      blocked for precheck_retry: replan
   v
FLY_MOVE_GROUP   one or more groups in the air, each with its own progress                    high_level_controller.cpp
   |   freeze (separation checker, collision filter)      the next group may start early (overlap)
   v
SETTLE     every mover of the groups that flew within settle_tol for hover_hold_time
   |  more groups? -> PRECHECK again          none left -> HOLD
   v
HOLD       all drones on their slots for command_hold  -> existing formation remembered -> HOVER
```
The state machine lives in `mission/mission_decision.cpp` (`updateFormation`). It decides *when*; the high-level controller
(`high_level_controller/high_level_controller.cpp`) turns the running groups into one position + velocity reference per drone,
every 50 Hz tick; the low level and the safety layers act on that reference (see section 7).

## 2. Planning (worker thread, never blocks the 50 Hz loop)

`planFormation()` in `high_level_controller/formation_transition/planning.cpp`:

1. **Slots.** `makeShape()`: circle (radius `spacing / (2 sin(pi/n))`) or line (along `formation.line_axis`), rotated by `formation.theta`,
   centred on `formation.centre` [high_level_controller.yaml]. Any other shape is refused.
2. **Validation.** Slots must be at least `drone_diameter + min_gap` apart; **two drones that start closer than that plus the sampling buffer
   `ds` are refused**: `two starts closer than d_safe (+ sampling buffer)` (0.45 m with the shipped values: min_gap 0.20 since
   2 Dec 2026). The separation guard's move apart (`separation_guard.separate.to_xy` 0.42 m) leaves two drones just above its 0.40 m brake line.
3. **Who goes where.** Cost of drone i to slot j is the squared distance. `hungarian()` gives the cheapest one-to-one assignment (O(n^3));
   Murty's algorithm lists the next cheapest ones (up to `planner.K_max`, none costing more than `1 + planner.alpha` times the best).
4. **Ladder of plans, first that works wins** (candidates tried in cost order):
   * **L1, straight**: every drone flies a straight line to its slot. Safe if no two paths can ever conflict (tier 1), or if an order exists in which they never do (tier 2).
   * **L2, layers**: drones whose paths cross get different heights (a conflict graph is coloured; the biggest colour class stays at formation height): climb, cross, settle to slot height (three phases with barriers).
   * **L3, parking**: one blocker flies first to a parking spot (`planner.park_spots`) in its own layer (`formation height + planner.park_layer_dz`), then L1/L2 for everyone.
   * **L4, refused**: `plan refused: ...`, the swarm returns to HOVER.
5. **Move groups** (`planPhase()`): from the paths it works out who must move before whom (a drone whose path passes another drone's start must wait for it to leave; one whose path passes another's slot must go before it), rejects blocked or circular orders, then cuts the order into groups of drones that can move **together**: ready drones, longest path first, each new member checked against the group (`pathPathMargin`) and against every standing drone (`pathPointMargin`), at most `planner.W_max` movers per group.
6. **Release points** (only if `planner.overlap_enabled`, section 4): for every later group h and every mover d of an earlier group g, `releaseArc()` computes how many metres of d's path d must have flown before the rest of its path is clear of every path of group h by `planner.release_margin` (5 cm beyond the planner clearance). Stored in `MoveGroup::releases` as `{group, drone, arc}`. `arc = infinity` means d's path *ends* in the conflict zone: group h must wait until g has settled.

The plan is printed when it is ready:
`plan: level L1_STRAIGHT, 1 phase(s), 5 move group(s), assignment cost 18.265 m^2 (rank 6), min clearance 0.10 m, planning 15 ms`,
then `move group 0.0: drone9, drone1, drone2` for each group as it is entered (phase.group).

## 3. Executing one move group

* `HighLevelController::startMoveGroup()` builds a `SynchronisedTransition`: **all movers of a group share one duration** (the longest path sets it from `transition.speed` 0.25 m/s and `transition.accel` 0.25 m/s^2) and a **minimum-jerk** profile, so they start and arrive together at rest. A path shorter than 1 µm is not a mover (it holds).
* Every tick, per group: `separation.freezeDecision()` looks at live distances (`freeze.too_close`: closer than `d_stop` 0.28 m horizontally and `dz_layer` 0.30 m vertically), the distance of each mover from its path (`freeze.off_path`, `tol_path` 0.30 m) and from its own reference (`freeze.lagging`, `max_lead` 0.40 m). The collision filter's `blocked` flag of a mover also freezes its group.
* **Frozen** = the group's progress slows to a stop over `transition.freeze_ramp` (0.6 s) and the drones hold; it resumes when the cause clears. After `freeze.t_freeze_max` (5 s) frozen, the groups are dropped and the swarm **replans** from the current positions (`mission.max_replans` times, then the formation is abandoned and the swarm returns to HOVER).
* When a group's progress reaches the end, each mover's hold point is set to the **end of its path** (a parking move ends at the park layer, not at the slot) and the group is removed.

## 4. Overlapping move groups (the part that changes the timing)

Without overlap each group is `PRECHECK -> FLY -> SETTLE` before the next one starts. With `planner.overlap_enabled: true`, while some group is flying the
mission (`tryOverlap()`) starts the **next group of the same phase** as soon as all of this is true:

1. the movers in the air plus the new group's movers are at most `planner.W_max`;
2. nothing is frozen;
3. for every release entry of the new group: the earlier mover has travelled at least `arc` metres of its path, **measured**, not planned: `min(reference arc, measured position projected on the path)`, because the drone lags its reference. A finished group counts as passed unless the arc is infinite;
4. the precheck of the new group against the real positions is clear.

Then `[OVERLAP] move group p.g: droneA, droneB starts while N earlier group(s) still fly (every conflict point is passed by 5 cm)` is logged and the group flies with its own progress. Several groups can be in the air; each has its own freeze and finished flag. When the last one has flown, one `SETTLE` covers the drones of all of them.

* Phases (L2: climb, cross, settle; L3: park first) are **barriers**: a group of the next phase never starts before the previous phase has settled.
* A later group never starts before the group before it has started (strict order).
* `planner.overlap_enabled: false` restores one group at a time; the planner then stores no release points at all.
* Safety is unchanged by the overlap: the planned release point guarantees the rest of the earlier path is clear of the later group's paths *at any timing*, and the live checks (freeze, collision filter, boundary limits) still run on every group.

## 5. After the last group

* **SETTLE**: the movers of every group that flew are within `settle_tol` (0.10 m) of the end of their paths for `hover_hold_time` (2 s). Then the next group is entered (PRECHECK) or, if none is left, every participant gets its slot as hold point.
* **HOLD**: all participants within `settle_tol` of their slots for `command_hold` (2.5 s). The formation (shape and drones) is remembered as the *existing formation*, `[FORMATION] existing formation: line with 10 drones (WAVE follows it)`, the drones go back to `HOVER` and so does the swarm. `WAVE` needs it.

## 6. What interrupts it

| Event | Result |
|---|---|
| `STOP` | all groups end, each mover holds where it is, formation cleared, `HOVER` (the END block lists the stop) |
| Another command during the formation | queued, runs after `HOVER` (`LAND`, `FORMATION`, `WAVE`) |
| Precheck blocked for `precheck_retry` (2 s) | replan |
| Freeze longer than `t_freeze_max` | groups dropped, replan |
| More than `max_replans` replans | formation abandoned, `HOVER` |
| A drone faults (F1) or is killed | it leaves the formation; its group is not waited for |
| Plan refused | warning with the reason, `HOVER` |

## 7. What acts on the reference on its way to the motors

Per tick, in `ros/swarm_control_node.cpp`: references of all drones (`high_level_controller.step`) -> the **nominal velocity** each drone's low level wants
(a drone the guard has stopped coasts: only its speed toward the neighbour is left, for the brake to take off) -> **collision filter** (OFF since 3 Dec 2026) ->
**separation guard** (`safety/separation_guard.cpp`: every same-layer pair (heights within 0.10 m) closing in faster than 0.06 m/s has its closing speed
braked to 0, starting at `min_xy` 0.40 m XY or earlier for fast drones so the stop ends by 0.28 m; the braked drone's task ends there; at `pause_xy` 0.35 m
or closer a formation pauses (`GUARD_PAUSE`, at rest -> re-plan) and a wave holds (`GUARD_HOLD` at the base height -> the circle formation made again, then the wave)) ->
**boundary limits** (camera view, ceiling) -> velocity loop, attitude, thrust -> `/droneK/rpty`.
Two drones at rest inside `min_xy` for `separate.after` (0.5 s) fly apart to `separate.to_xy` (0.42 m), each at its own reference height.

## 8. What you see in the log

```
[FSM] HOVER -> FORMATION_MAKING_LINEAR (FORMATION command)
[STATE] >>> FORMATION_MAKING_LINEAR STARTED ...
[STAGE] FORMATION_MAKING_LINEAR: PLANNING (10 drones, shape line)
plan: level L1_STRAIGHT, 1 phase(s), 5 move group(s), assignment cost 18.265 m^2 (rank 6), min clearance 0.10 m, planning 15 ms
move group 0.0: drone9, drone1, drone2
[STAGE] ... PLANNING -> PRECHECK (next move group)
[STAGE] ... PRECHECK -> FLY_MOVE_GROUP (precheck clear)
[OVERLAP] move group 0.1: drone10, drone3 starts while 1 earlier group(s) still fly (every conflict point is passed by 5 cm)
[STAGE] ... FLY_MOVE_GROUP -> SETTLE (move group finished)
[STAGE] ... SETTLE -> HOLD (all move groups done)
[FORMATION] existing formation: line with 10 drones (WAVE follows it)
[STATE] <<< FORMATION_MAKING_LINEAR ENDED ... result : OK
```
Problems show as `WARN plan refused: ...`, `precheck blocked (...)`, `[SAFETY] move group frozen: ...`, `replan k/N: ...`.

## 9. Keys that shape the execution

| Key | File | Effect |
|---|---|---|
| `formation.centre`, `spacing`, `theta`, `line_axis`, `yaw` | high_level_controller.yaml | where the slots are |
| `planner.drone_diameter`, `min_gap`, `dz_safe`, `e_z`, `ds` | same | clearances the planner keeps (0.35 m horizontal) |
| `planner.K_max`, `alpha` | same | how many assignments, how much worse than the best are tried |
| `planner.W_max` | same | movers per group, and in the air at once |
| `planner.overlap_enabled`, `release_margin` | same | overlap on/off, how far past a conflict point (5 cm) |
| `planner.park_spots`, `park_layer_dz`, `z_min`, `z_max` | same | L3 parking and the layer limits |
| `transition.speed`, `accel`, `freeze_ramp` | same | how fast groups move, how fast a frozen group stops |
| `freeze.t_freeze_max`, `too_close`, `off_path`, `lagging` | safety.yaml | when a group is frozen, when it is dropped |
| `separation_guard.*` | safety.yaml | the 0.40 m XY brake, the push apart, pause / restart, the 0.25 m emergency landing |
| `collision_filter.*` | safety.yaml | the last-line stop at 8 cm surface gap (retreat off) |
| `mission.settle_tol`, `hover_hold_time`, `command_hold`, `precheck_retry`, `max_replans` | mission.yaml | settling, holding, retrying |

## 10. Where to read the code

`mission/mission_decision.cpp`: `startFormation`, `updateFormation` (stages), `tryOverlap`, `enterNextGroup`, `replan`, `endFormation`, `stopCommand`.
`high_level_controller/formation_transition/planning.cpp`: `hungarian`, Murty, `tryL1`/`tryL2`, `planLadder`, `planPhase`, `releaseArc`, `planFormation`.
`high_level_controller/formation_transition/trajectory.cpp`: `SynchronisedTransition`, minimum jerk. `high_level_controller/high_level_controller.cpp`: groups, freeze, `step`.
`safety/separation_checker.cpp`: precheck and freeze. `high_level_controller/formation_transition/formation_check.cpp`: settle tolerance.
