# Test plan for the swarm controller (`magis_swarm_control`)


Seven tests, in the order they should be flown. Each test has its own README with: purpose, setup, steps, what to record, how to
analyse it, and the pass criteria. Do a test only after the one before it passed.

| # | Test | File | Needs flying |
|---|---|---|---|
| 1 | Network connectivity | [01_network_connectivity.md](01_network_connectivity.md) | no (props off) |
| 2 | Take-off | [02_takeoff.md](02_takeoff.md) | yes |
| 3 | Hover | [03_hover.md](03_hover.md) | yes |
| 4 | Tracking | [04_tracking.md](04_tracking.md) | yes |
| 5 | Hungarian / formation transition | [05_hungarian_formation.md](05_hungarian_formation.md) | yes |
| 6 | Wave | [06_wave.md](06_wave.md) | yes |
| 7 | Safety protocols | [07_safety_protocols.md](07_safety_protocols.md) | yes (and some props off) |

## Common setup

* Simulation: `make use gazebo-camera`, then `make camera`, `make aruco`, `make drones COUNT=N`, `make ekf_fusion COUNT=N` (one terminal each,
  `ROS_DOMAIN_ID=37` if the domain is shared), then `make controller COUNT=N` (use_sim_time true).
* Real drones: `make use real-camera` (or `real-mocap`), the steps of that profile, then `make controller` (use_sim_time false).
* Commands are typed into the launch terminal, or published: `ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'ARM'}"`
  (keep the single quotes inside the braces).
* Commands: `ARM`, `TAKEOFF [h]`, `FORMATION <n> circle|line`, `WAVE`, `STOP`, `LAND`, `KILL [id]`, `STATUS`.
  Wait for the `[STATE] >>> HOVER STARTED` line before each new command.
* Room: 3 x 3 x 3 m, origin at the floor centre, geofence arena x and y +-1.3 m, z 0.3 to 2.5 m (`config/mission.yaml`).

## Where the data is

| What | Where |
|---|---|
| Terminal log | the launch terminal. Save it: `... 2>&1 | tee test_<name>.log` |
| Flight log | `flight_logs/<run time>/drone<K>.csv`, one row per 50 Hz tick while the drone is controlled. Columns: `t, drone_id, swarm_state, drone_state, x, y, z, vx, vy, vz, roll, pitch, yaw, x_d, y_d, z_d, vx_d, vy_d, vz_d, yaw_d, cmd_roll_deg, cmd_pitch_deg, cmd_yaw_deg, cmd_yaw_rate_deg_s` |
| Plots | made by themselves when the controller stops. By hand: `make run CMD="python3 plot_flights.py"` (every run without figures), `... plot_flights.py flight_logs/<run>`, `--force` to redo. Writes `drone<K>_overview.png` (every column), `_position`, `_velocity`, `_attitude`, `_commands`, `_error`, `_xy` and, for several drones, `swarm_xy.png`, `swarm_z.png` into the run folder |
| Tracking summary | `[TRACK] droneK pos err rms ... max ...` lines every `tracking_log_period` (5 s) |
| Tracking topic | `/droneK/controller/tracking` |

Error is always desired minus actual (`x_d - x` and so on). Cut the CSV by `swarm_state` or `drone_state` to analyse one phase.

## Quick analysis snippet (any test)

```python
import pandas as pd, numpy as np
d = pd.read_csv("flight_logs/<run>/drone1.csv")
ph = d[d.swarm_state == "HOVER"]                      # pick the phase
e = ph[["x_d","y_d","z_d"]].values - ph[["x","y","z"]].values
print("rms xyz [m]:", np.sqrt((e**2).mean(0)), " max |e|:", np.abs(e).max(0))
```

## Record sheet (copy per test run)

```
date / time:            operator:
drones (n, ids):        sim or real:          commit / branch:
config changes (yaml):
result: PASS / FAIL     run folder:           notes:
```
