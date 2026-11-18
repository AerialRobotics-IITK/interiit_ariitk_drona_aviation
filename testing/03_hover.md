# 3. Hover

**Purpose.** The drone hovers stably at one position for a reasonable time.

## Setup
Take-off test passed. Swarm in HOVER at `takeoff_height` (1.0 m). No other command is typed during the test.

## Steps
1. `ARM`, `TAKEOFF`, wait for HOVER.
2. Hover for **5 minutes** (longer for a battery check: 10 min). Do not touch the keyboard.
3. Watch the `[TRACK] droneK pos err rms ... max ...` lines (every 5 s): they should stay flat.
4. `LAND`.
5. Repeat with all drones together, then with the drones at different heights if the room allows.

## Record and analyse
Use only the rows with `swarm_state == HOVER`:
* RMS and maximum of `x_d - x`, `y_d - y`, `z_d - z` per drone;
* drift: slope of `x`, `y`, `z` against `t` (a straight line fit); a non-zero slope means a bias, not noise;
* speed noise: RMS of `vx`, `vy`, `vz`;
* attitude: range of `roll`, `pitch`, and of `cmd_roll_deg`, `cmd_pitch_deg` (a hover that needs a steady tilt means a trim problem);
* battery: `low_battery` in `/droneK/magisros/state` at the end;
* in the sim the z hover wobble is 6 to 15 cm; compare with it.
* Plots: `drone<K>_error.png`, `drone<K>_odometry.png`, `swarm_xy.png`.

## Pass criteria (proposed, adjust)
* no fault, no `[SAFETY]` line, drone stays in HOVER for the whole time;
* position error RMS and max below the team's numbers (record the first runs, then set them; `settle_tol` is 0.10 m);
* no drift trend; no growing oscillation.
