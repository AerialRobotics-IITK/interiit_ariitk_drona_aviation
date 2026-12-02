# 6. Wave

**Purpose.** Measure how much the drones drift (position error) during the wave, and that they return to their start points.

## What the wave is
`WAVE` follows the existing formation (it needs one: refused with "no existing formation" otherwise).
* line formation -> **linear wave**: vertical sine travelling along the line, `amplitude` 0.15 m, `period` 4 s, `phase_step` 0.785 rad, `cycles` 3, ramps of `ramp_time` 2 s.
* circle formation -> **circular wave**: the ring turns `laps` (1) while the drones bob. Lap time = wave time = `2 * ramp_time + cycles * period`.
* Both refuse to start above `wave.max_speed` (0.40 m/s); for the ring the rotation speed and the vertical speed are combined.
  The refusal text gives the numbers. More drones means a bigger ring and a slower wave is needed (raise `cycles`).

## Setup
Formation test passed. Wave parameters in `config/wave_parameters.yaml` (change through a profile for a test).

## Steps
1. `FORMATION n line`, wait for HOVER, `WAVE`; after it `WAVE` ends in HOVER at the start heights.
2. `FORMATION n circle`, wait for HOVER, `WAVE`.
3. `STOP` in the middle of each wave: the amplitude ramps down; the circular one finishes its lap without reversing.
4. `WAVE` with no existing formation (`no existing formation`), and after the formation was broken (a drone left HOVER): refused, swarm stays in HOVER. The wave type is never chosen by hand: it follows the formation.
5. Different `amplitude`, `period`, `cycles` (stay inside `max_speed`).

## Record and analyse
Rows with `swarm_state == WAVE`:
* **Drift:** horizontal error `sqrt((x_d-x)^2 + (y_d-y)^2)` RMS and max per drone. For the linear wave the xy reference is fixed, so any xy motion is drift.
* **Vertical tracking:** `z_d - z` RMS and max, amplitude actually reached against 0.15 m, phase lag.
* **Ring (circular):** radius of each drone from the ring centre against the fitted radius (`[WAVE] ... radius R m` line); angular spacing between neighbours.
* **End error:** position at the end against the start point (the drones hold their start points at the end of the wave).
* Minimum distance between neighbours during the wave (from the logs): must stay above the clearance.
* Plots: `drone<K>_error.png`, `swarm_xy.png`.

## Pass criteria (proposed, adjust)
* wave starts and ends in HOVER, `STOP` behaves as described;
* xy drift RMS and max within the team's numbers (record the first runs; `line_tol` and `circle_tol` are 0.10 m for the formation check);
* every drone back at its start point within `settle_tol` (0.10 m);
* no freeze, no `[SAFETY]` fault; boundary limits do not cut the wave (at the line ends near the cone surface they can: see the `boundary limit` lines).
