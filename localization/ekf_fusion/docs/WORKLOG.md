# ekf_fusion development log

> **Later change (read this first):** this log is the history. Since then the simulator's ground truth was removed from the estimation chain: no `gazebo` filter mode, no `tof_sim_node` (the Gazebo drone has a ray-sensor ToF instead), no `config/estimation.yaml`, no `make sim` / `make sim_aruco`. The simulation is now the profile `make use gazebo-camera` (`make camera`, `aruco`, `drones`, `ekf_fusion`, `controller`) and flies on the camera chain only. Names below (`estimation.yaml`, `tof_sim`, `ekf2_gazebo`, `sim_aruco`) describe what was true when each step was done.


> Note: the `cascade` mode (the aruco_detection EKF fed into this filter) was removed from the code; the results below that mention it are the record of the comparison.

What was looked at, built, tuned and tested for the state-estimation task, in order. Newest work at the bottom of
each section; the final numbers are in RESULTS.md, the design in DESIGN.md.

## 0. The task (22 Nov 2026)

1. (camera pipeline) one ceiling camera in Gazebo with realistic error, from mocap-vs-camera data.
2. (camera pipeline) compare the Gazebo camera error with the real one.
3. (this package) a PX4-ekf2-style EKF with IMU + camera ("GPS") + ToF giving position and filtered roll / pitch / yaw (and
   rates). Test in simulation which is better: (a) cascade = the aruco_detection EKF -> ekf2, (b) ekf2 alone (PX4-only).
   Tune it, analyse the errors of x, y, z, velocities, roll, pitch, yaw. Everything switchable from param files
   (what the drones fly on: Gazebo odometry vs the vision pipeline; which EKF mode runs), professional style.

## 1. What was looked at first (inputs, sensors, what the team already has)

| Looked at | Finding | Consequence |
|---|---|---|
| PX4 `ekf2` source (ekf2.zip: `EKF/ekf.cpp`, `covariance.cpp`, `output_predictor.cpp`, `python/ekf_derivation/derivation.py`, `ev_pos_control.cpp`, `range_height_control.cpp`) | error-state EKF with a GLOBAL attitude error, delayed fusion horizon (`imu_delayed`), output predictor at "now", per-axis innovation gates `innov^2/(gate^2 S)`, Joseph form, state inhibition, bias limits | copied this structure 1:1 (ENU/FLU instead of NED/FRD) |
| ICM-20948 datasheet + MagisV2 driver (`accgyro_icm20948.cpp`, `sitl_sensors.cpp`) | gyro runs at +-2000 dps = 16.4 LSB/(deg/s); accel `acc_1G` 4096, MSP sends `accSmooth/8` = 512 LSB/g; `accSmooth` is an EMA (factor 8) of the raw accel; `gyroADC` is RAW | **bug in magisros**: gyro was divided by 131 (8x too small) -> fixed in `magisros/plugins/imu.py` |
| `magisros/plugins/imu.py`, `fcu.py` | MSP_RAW_IMU and MSP_ATTITUDE polled at 25 Hz over TCP/Wi-Fi, stamped on ARRIVAL | added `imu_rate` / `attitude_rate` parameters and a `~/attitude` topic (FC roll/pitch/yaw with its own stamp) |
| VL53L1X datasheet + firmware (`ranging_vl53l1x.cpp`, `target.h`) | ToF driver exists but `LASER_TOF_L1x` is compiled out, no MSP message carries the range | simulated ToF from Gazebo truth (`tof_sim_node`) until the firmware sends it |
| MoM (InterIIT-2) | +-10 cm accuracy, 3x3 m arena, ONE overhead camera, "never continue autonomous flight without reliable position feedback" | the filter goes SILENT when it has no camera for `coast_time` -> the controller's odometry timeout lands the drone |
| `aruco_detection` on `professional_repo` | the EKF was rewritten: tightly coupled on the corner pixels, constant ACCELERATION, publishes `/droneK/odom_in` at 100 Hz stamped "now" with velocity; there is NO raw per-frame topic anymore (`odom_filtered` is gone) | "cascade" = its `odom_in` -> ekf2; "PX4-only" = ekf2 does the per-frame PnP itself from `/camK/markers` (same geometry code as his) |
| `magis_swarm_control` (team C++ style) | one core library without ROS (CMake checks it), `ros/` layer, all headers in `include/`, every parameter struct in one header with NO defaults + `validate()`, strict loader that refuses to start, launch merges `config/*.yaml` into one dict | the package follows exactly this style (section 3) |
| `magisros/drone_odom_publisher.py` on this branch | `source: odom` reads `/{name}/odom_in` | the drones flew on the aruco_detection raw output with zero velocity in the old A/B runs |

## 2. First version (Python) and what the first simulations showed

Built the filter first in Python to iterate fast (17-state error-state EKF, delayed horizon, output predictor, camera
PnP + yaw + FC attitude + ToF + baro, strict YAML, recorder, analysis, unit tests on synthetic flights). The first
Gazebo runs (4 drones, circle + circular wave + line + linear wave) found, in order:

1. **the aruco_detection EKF loses drones in the line formation / linear wave** (drone 3: 472 mm error peak, drop-outs). The
   cascade inherits it; the PX4-only filter (raw detections) did not lose any drone.
2. **The Python recorder fell 0.5-0.8 s behind** (one process, ~3000 msg/s): latencies looked huge. -> one process per
   drone, later a C++ recorder.
3. **The replay mistimed the IMU** (used the recorder's arrival instead of magisros' stamp) -> fixed; then a second
   replay artefact: recorder hiccups looked like camera stalls -> the recorder's own lag is measured on the IMU stream
   (whose stamp IS its arrival) and removed.
4. **The delayed EKF state was excellent (1.5/1.5/2.7 mm std) but the output at "now" added 4.5/4.3/9.7 mm.** Two
   causes: the first output predictor applied its correction on every `update()` call with gains sized for one per IMU
   period (fixed: scaled by the horizon time advanced), and PX4's output predictor itself (a complementary filter)
   adds tracking error. **Re-integrating the buffered IMU from the horizon state on every output halved the error**
   (PX4 cannot afford that on a flight controller; a PC can). -> `filter.output_mode: reintegrate` (default).
5. **Everything after the fusion horizon is IMU dead reckoning**, so the horizon should be as short as the camera
   latency allows: 3D RMSE 4.7 mm at 0.04 s vs 7.1 mm at 0.15 s. The camera latency differs between sim (~25 ms) and
   the real C920 (~120 ms) and has rare stalls (0.3-0.6 s in sim). -> **adaptive horizon**: the 95th percentile of the
   measured camera delays + 5 ms, clamped between the telemetry delays and 0.25 s (PX4 uses a fixed EKF2_DELAY).
6. Sim sensor errors measured against truth: gyro 0.011 rad/s, accel 0.07 (x, y) / 0.27 (z) m/s^2, FC attitude
   0.15 deg RMS, raw PnP 1.3 / 1.3 / 6.5 mm, IMU stamps quantised by the 5 ms sim clock (8 % share a stamp -> 1 ms
   re-stamping instead of dropping).

## 3. The C++ rewrite (team style)

The package was rewritten in C++ in the `professional_repo` style (as `magis_swarm_control`). `localization/ekf_fusion` is now an `ament_cmake` package:

```
ekf_fusion/
  CMakeLists.txt             core library (no ROS, checked by CMake) + ROS library + 3 nodes + replay + gtest
  config/                    EVERY number, nothing in the code:
    ekf2.yaml                  the filter (all modes)          modes.yaml    per-mode differences (px4 / cascade / gazebo)
    node.yaml                  topics, rates, PnP camera        faults.yaml   fault injection (off by default)
    tof_sim.yaml               simulated VL53L1X                recorder.yaml CSV recorder
    fault_scenarios.yaml       the offline fault campaign
  include/ekf_fusion/      ALL headers
    utils/types.hpp            every data type and parameter struct (no defaults), validate()
    utils/param_reader.hpp     strict loading: missing / unknown / wrong type -> one error listing all, refuse to start
    utils/rotation.hpp         quaternion / Euler / Exp / Log in the ekf2 global-error convention
    estimator/ekf2.hpp         the filter (ekf2.cpp, ekf2_updates.cpp, ekf2_output.cpp)
    camera/pnp_camera.hpp      per-frame PnP (OpenCV IPPE_SQUARE, same geometry as aruco_detection)
    faults/fault_injector.hpp  sensor faults: off, dropouts, noise, outliers, bias steps, delays, yaw flips, slow IMU
    io/recording.hpp           CSV recordings          io/yaml_params.hpp   YAML -> parameters without ROS
    replay/replay.hpp          offline replay through the SAME FaultInjector -> Ekf2 path as the node
    ros/                       params, ekf2_node, tof_sim_node, recorder_node (the only files that include ROS)
  src/                       one .cpp per header, main.cpp (3 nodes), replay_main.cpp (ekf2_replay)
  launch/ekf2.launch.py      merges config/*.yaml into one dict per node (Foxy wildcard bug), one process per drone+mode
  scripts/                   ekf2_sim_experiment.sh, ekf2_analyse.py, ekf2_tune.py, ekf2_fault_campaign.py
  test/                      gtest: 35 tests (maths, parameters, accuracy, robustness, faults, PnP) in ~1.5 s
  docs/                      WORKLOG.md (this), DESIGN.md, RESULTS.md
```

Bugs found while porting: an OpenCV 4.2 quirk (`solvePnPGeneric` needs a typed reprojection-error output: aruco_detection
works around the same), a gtest name clash, and a dangling reference in the parameter reader that crashed two nodes
(caught in the first sim run: the reader now owns a copy).

Switches (all in YAML, enable / disable in the param files):

| What | Where |
|---|---|
| what the drones fly on: `gazebo` / `aruco`  / `ekf2_px4` / `ekf2_cascade` / `ekf2_gazebo` | `magis_bringup/config/estimation.yaml: odom_source` (or `make sim_aruco 4 ODOM=ekf2_px4`) |
| which filters run (in shadow or flying) | `estimation.yaml: ekf2_modes` (or `EKF2=px4,cascade`) |
| PX4-only vs cascade details | `ekf_fusion/config/modes.yaml` |
| every sensor on / off (FC attitude, ToF, baro, gravity, camera yaw, velocity) | `ekf_fusion/config/ekf2.yaml` (`enabled` / `use_*`) |
| IMU rate, simulated ToF, recording | `estimation.yaml: imu_rate, tof_sim, record` |
| fault injection | `ekf_fusion/config/faults.yaml` or `estimation.yaml: faults` |

## 4. Experiments with the C++ filter

All experiments: Gazebo, 4 drones, the competition pattern flown by magis_swarm_control (ARM, TAKEOFF 1 m, FORMATION
4 circle, circular WAVE, FORMATION 4 line, linear WAVE, LAND; ~2 min), ceiling camera + aruco_detection + both ekf2
filters + C++ recorder, graded against Gazebo truth by `ekf2_analyse.py`. Data: one recording folder per run (`record:` in estimation.yaml).

| Run | Drones fly on | IMU | Faults | Purpose |
|---|---|---|---|---|
| E1 | Gazebo truth | 100 Hz | – | open-loop accuracy of every estimator; tuning data |
| E2 | Gazebo truth | 25 Hz | – | IMU-rate sensitivity (today's magisros rate) |
| E3 | ekf2_px4 | 100 Hz | – | closed loop on the PX4-only filter |
| E4 | ekf2_cascade | 100 Hz | – | closed loop on the cascade |
| E5 | aruco (the aruco_detection EKF) | 100 Hz | – | closed-loop baseline (the old "run A") |
| E6 | ekf2_px4 | 100 Hz | worse camera (noise, outliers, +80 ms, yaw flips) + ToF seeing other drones | online robustness |
| E7 | ekf2_px4 | 100 Hz | camera blind 0.3 s, then 2 s | online safety: coasting, then LOST -> landing |

### 4.1 Replay = node
Replaying E1 offline (`ekf2_replay`, same FaultInjector -> Ekf2 path) gives 4.26 mm (px4) and 5.90 mm (cascade) 3D RMSE;
the online filters gave 4.3 and 5.9 mm. So offline tuning and the fault campaign speak for the real node.

### 4.2 Structural choices (replay grid on E1, 3D position RMSE, mean of 4 drones)

| | PX4 output predictor | re-integration |
|---|---|---|
| fixed horizon 0.25 s (PX4 style) | px4 19.9 / cascade 17.0 mm | 8.8 / 9.5 mm |
| adaptive horizon (p95 of camera delay) | 9.7 / 9.4 mm | **4.3 / 5.9 mm** |

### 4.3 Noise tuning (coordinate descent, x0.5 / x2 then x0.7 / x1.4, score = pos + 0.1 vel + 0.01 tilt)
- px4: 4.26 -> 3.65 mm (gyro_noise 0.015 -> 0.042, accel_noise 0.35 -> 0.7, accel_bias_noise 0.003 -> 0.006,
  camera floor 5 -> 1.75 mm, FC attitude 0.02 -> 0.056 rad, ToF 0.01 -> 0.007 m).
- cascade: 5.90 -> 5.19 mm (its own values in modes.yaml: camera z sigma 56 mm = trust the ToF for height, velocity
  0.3 m/s).
- NOT adopted: horizon_quantile 0.665 (scored slightly better only because the sim latency is very regular; on the real
  camera it would drop a third of the frames). Kept 0.95.
- Reading: the tuner raised the IMU noises (snapshots of a 1 kHz signal over Wi-Fi are worse than PX4's integrated
  delta-angles) and lowered the camera floor (the PnP is better than assumed): the filter should lean on the camera.

### 4.4 Offline fault campaign (24 scenarios x 2 modes x 4 drones on E1) and the fixes it forced
`config/fault_scenarios.yaml` lists the scenarios: camera off / short and long blackouts / noise x2 and x5 / outliers /
180 deg yaw flips / 2 cm calibration offset / +100 and +200 ms latency; IMU at 25 Hz / 3x noise / gyro and accel bias
steps / unmodelled 20 ms delay / 0.3 s dropouts; ToF off / drone underneath / 5 cm bias / 2 cm noise; FC attitude off
/ 2 deg bias; and a "real world mix" of all of them at once. First run (before the fixes):

| Problem found | Cause | Fix |
|---|---|---|
| px4 DIVERGED with 5 % camera outliers of 0.3 m (10 m RMSE), and with 5x camera noise (0.8 m max) | after an xy outlier slipped in, every good frame failed the xy gate; the z of the same frames was still accepted and that kept the track "alive", so xy drifted on the IMU forever | (1) only an accepted HORIZONTAL position keeps the track alive; (2) PX4's "position fusion timeout": camera xy rejected continuously for `lifecycle.reject_timeout` (0.3 s) while frames keep arriving -> reset the position to the camera. Regression test `CameraJumpIsFollowedAfterTheRejectTimeout`. |
| 0.3 s IMU dropouts: 97 mm error peaks | the last IMU sample was held and integrated across the gap; the horizon stopped at the last IMU sample (camera frames waited) and the output froze | across a real gap (> imu.max_gap) predict with constant velocity, let the horizon advance (the camera keeps being fused) and extrapolate the output with constant velocity. Synthetic test: 15 cm -> 4.7 cm (the physical limit 1/2 a T^2). |
| ToF 5 cm bias -> 47 mm z error | the ToF is the height reference: its bias is not observable | documented; calibrate the ToF mount on the ground (known height) before take-off |
| camera 2 cm calibration offset -> 19 mm | not observable from the IMU (correct behaviour) | documented; calibration (the ChArUco procedure in localization/calibration/) |
| FC attitude 2 deg trim -> 1.5 deg roll/pitch error | the FC attitude is trusted for the tilt | documented; FC accelerometer trim calibration, or `fc_attitude.enabled: false` (the IMU + camera alone give 0.18 deg) |

### 4.5 Second and third rounds of fault fixes (debugged with temporary prints of every update that moved the velocity by > 0.2 m/s)
1. **Reset to a single frame** could land on an outlier -> reset only to the MEDIAN of >= 5 rejected frames whose
   INNOVATIONS (frame - prediction; a moving drone does not spread them, raw positions would) agree within 5 cm.
2. **Wide covariance after a reset** let the next outlier in (velocity jumped 1 m/s) -> after a reset the position
   variance comes from the camera (4x its covariance), not init_pos_sigma; a rejection-timeout reset keeps the IMU
   velocity and its covariance (PX4 resetHorizontalPositionTo does not touch the velocity).
3. **Per-axis gating** (ekf2 style) passed a (-6, +7) cm outlier: each axis 4.5 sigma < 5, jointly d^2 = 46 > 25 ->
   Mahalanobis gate for vector measurements.
4. **The PnP z covariance is wide** (up to 5 cm for one frame), so a separate 1-D z gate passed a 27 cm z outlier
   (ratio 0.85) which corrupted vertical velocity and attitude -> camera position gated JOINTLY in 3-D first, then
   fused as xy and z.
5. **Re-acquisition after LOST** now also waits for 3 consistent frames instead of trusting the first one.
Result (final campaign): IMU dropouts back to baseline (3.7 mm), outliers 10.5 m -> 14 mm (3 of 4 drones at baseline,
one landing transient left: open point), real-world mix 20.7 -> 17.7 mm.

### 4.6 Closed loop
- E3 (fly on ekf2_px4): the flown odometry had 3.3 mm 3D RMSE (the aruco_detection EKF in the same run: 9.1 mm).
- E4 (fly on the cascade): 7.6 mm (ekf2_px4 in shadow in the same run: 3.3 mm).
- Both runs aborted in the LINE formation, for the same reason as the aruco_detection EKF lost drones in the Python-era runs:
  the outer drones (y = +-0.75 m at 1 m height) are at the edge of the roof camera's view (+-0.8 m there); the
  detector loses them for 1-10 s even when flying on truth (E1). The filter did what the MoM requires: COASTING ->
  LOST after 0.5 s -> silent -> magis_swarm_control ODOM_LOST -> that drone lands. Camera geometry / line layout is a
  team decision (turn the line along x where the camera sees +-1.4 m, shorten it, or fly higher).

## 5. Other things done on the way

- magisros `imu.py`: gyro scale 131 -> 16.4 LSB/(deg/s) (was 8x too small), `imu_rate` / `attitude_rate` parameters,
  `~/attitude` topic.
- magis_bringup: `config/estimation.yaml` (every estimation switch in one file, strict like the nodes), sim.launch.py
  reads it, Makefile `ODOM= EKF2= IMU_RATE= RECORD=`; `make test` runs the gtest binary.
- `scripts/ekf2_sim_experiment.sh`: one command per experiment (sim + camera + filters + recorder + swarm mission +
  grading); re-sends lost `ros2 topic pub --once` commands, waits for every drone READY_DISARMED before ARM, runs each
  experiment in a fresh container (leftover SITL / Gazebo processes broke a run when several shared one).
- Measured on the way: the gyro has no measurable delay vs truth in SITL; MSP stamps are quantised by the 5 ms sim
  clock; the C++ recorder keeps up (camera latency 14 ms median at the recorder instead of the Python 0.5 s).

## 6. Where everything is

| What | Where |
|---|---|
| Package | `localization/ekf_fusion` (code, config, launch, scripts, tests, docs) |
| Bringup integration | `swarm/magis_bringup/{config/estimation.yaml, launch/sim.launch.py, Makefile}` |
| Results / design / this log | `localization/ekf_fusion/docs/{RESULTS, DESIGN, WORKLOG}.md`, figures in `docs/results/` |
| Recordings, reports, plots | the `record:` folder of each run (`report.md`, `metrics.json`, `errors_drone*.png`); fault campaign: `ekf2_fault_campaign.py --out` |

## 7. Final state (23 Nov 2026)
- 37 / 37 gtests pass; `make test` also runs aruco_detection's pytest (2 failures there that predate this work: `adaptive_q`).
