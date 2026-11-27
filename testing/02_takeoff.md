# 2. Take-off

**Purpose.** Check the take-off is smooth, how far each drone drifts sideways until the controller takes over, and how big the
error is between the commanded height and the height it reaches.

## How take-off works (what you are measuring)
`TAKEOFF [h]` calls `take_off` on each drone. magisros lifts the drone in firmware `ALTHOLD` by `liftoff_height`
(`src/magisros/magisros/magisros/node.py`, now 0.10 m; the height climbed is read from the mocap / EKF z of `/droneK/odom`, `liftoff_source: odom`, not from the firmware barometer) and publishes one hand-off message. From the hand-off this node holds
`(x0, y0, h)` with its own controller. The firmware has no horizontal hold, so the drone can drift sideways during the lift-off.
`h` is `takeoff_height` (1.0 m in `mission.yaml`) or the number typed after `TAKEOFF`.

## Setup
Network test passed, drones `READY_DISARMED`, clear floor, drones on the spawn grid inside the arena.
Real: props on, safety net up, hand on `KILL`.

## Steps
1. `ARM` -> `PREFLIGHT -> ARMING -> ARMED`.
2. `TAKEOFF` (also try `TAKEOFF 0.8` and `TAKEOFF 1.5`).
3. Watch: `ARMED -> TAKING_OFF`, then per drone `take-off hand-off received, controller ACTIVE, hold point (x0, y0, h); during the firmware lift-off it drifted N cm`,
   then `TAKING_OFF -> HOVER (every drone steady at h)`.
4. Wait 10 s in HOVER, then `LAND`.
5. Repeat at least 5 times per drone (more drones at once as well).

## Record and analyse
* **Drift during the lift-off:** the hand-off line (per drone, per run). It is the only place the firmware phase is recorded: the
  flight log starts when the controller becomes ACTIVE. For a full trace of the lift-off, run
  `ros2 topic echo /droneK/odom > odom_droneK.txt` during the test.
* **Smoothness:** the flight log from the hand-off to HOVER: `z`, `vz`, `roll`, `pitch`, `cmd_roll_deg`, `cmd_pitch_deg`.
  Look for overshoot in `z` above `h`, oscillation, and `vz` spikes.
* **Height error:** `z` (mean of the last 2 s before the HOVER line) minus `h`; also the peak overshoot `max(z) - h`.
* **Time:** `[STATE] <<< TAKING_OFF ENDED ... (N s)`.
* **Xy error at HOVER:** `x - x_d`, `y - y_d` at the end.
* Plots: made by themselves when the controller stops (`plot_flights.py`, see root README); by hand: `make run CMD="python3 plot_flights.py"`. `drone<K>_error.png` shows the settling, `drone<K>_overview.png` every column.

## Pass criteria (proposed, adjust)
* every run reaches HOVER before `takeoff_timeout` (30 s);
* lift-off drift small and without a trend (record the numbers first, then fix a limit; `initial_settle_drift_tol` is 0.10 m);
* height error at HOVER within `initial_settle_pos_tol` (0.05 m), overshoot recorded;
* no `[SAFETY]` warning or fault during the take-off.
