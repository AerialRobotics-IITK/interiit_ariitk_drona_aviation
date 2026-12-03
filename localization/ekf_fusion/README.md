# ekf_fusion: PX4-ekf2-style state estimation for the Pluto swarm

One error-state EKF per drone, in C++17, built the way PX4's `ekf2` is built. Each filter outputs position, velocity,
roll / pitch / yaw and body rates at 100 Hz (`nav_msgs/Odometry`). It fuses:
- the flight controller's **IMU** telemetry;
- the overhead **camera** (ArUco markers);
- a downward **ToF**;
- optionally, the FC's own **attitude** and its **barometer**.

**In simulation:**
- **3.6 mm** 3D position error with the camera alone at 7.5 mm, and **2.8 mm** in height with the camera at 7.2 mm;
- **0.16 / 0.20°** roll / pitch and **0.05°** yaw;
- **0 ms output latency**.

Section 5 has every number.

More detail:
- [docs/DESIGN.md](docs/DESIGN.md): the maths, the PX4 mapping and the sensor numbers;
- [docs/RESULTS.md](docs/RESULTS.md): every experiment, the tuning and the fault campaign;
- [docs/WORKLOG.md](docs/WORKLOG.md): what was looked at, built, tuned and tested, in order.

## 1. What the filter does, in one paragraph

**Prediction.** The IMU (gyro and accelerometer, sent over Wi-Fi as snapshots at 25–100 Hz) predicts how the drone
moves.

**Correction.** The camera corrects position and yaw; a 5 cm marker seen from 2 m gives about 30 fps, 1–7 mm
noise, 15–120 ms late. The ToF corrects height, and the flight controller's attitude corrects roll and pitch.

**Timing.** The filter runs slightly in the past, by about the camera latency. Every measurement is therefore fused
at the time it was *measured*. The stored IMU samples then carry the result forward to "now".

**Safety.** Measurements that do not fit are rejected as outliers. Biases are learned. If the camera is lost for
0.5 s, the filter **stops publishing**, so the controller's odometry timeout lands the drone. This is the competition
rule "never fly without reliable position feedback".

The camera mode (the former `cascade` mode, which fed the aruco_detection EKF output into this filter, was removed):

| Mode | Camera input | Output topic |
|---|---|---|
| `px4` (**PX4-only**, recommended) | per-frame PnP of the raw marker corners (`/camC/markers`), solved in this node | `/ekf2/droneK/odom` |

## 2. Inputs and outputs (per drone K)

### Inputs

| Input | Topic | Rate | Content | Time used by the filter |
|---|---|---|---|---|
| IMU | `/droneK/magisros/imu/data` (`sensor_msgs/Imu`) | 25–100 Hz | gyro [rad/s], accel [m/s²], body FLU | arrival − `imu.delay` |
| Camera (px4 mode) | `/camC/markers` (`MarkerDetections`) | ~30 fps | 4 undistorted corner pixels per marker → PnP → marker centre + yaw + covariance | exposure time |
| FC attitude | `/droneK/magisros/attitude` (`Vector3Stamped`) | 25 Hz | the FC's own roll and pitch | arrival − `fc_attitude.delay` |
| ToF | `/droneK/magisros/tof` (`sensor_msgs/Range`) | 30 Hz | distance to the floor (simulation: a Gazebo ray sensor on the drone; real drone: a ToF publisher of `magisros` does not exist yet) | arrival − `tof.delay` |
| Baro (off) | `/droneK/magisros/altitude` | 20 Hz | baro altitude | arrival − `baro.delay` |
| Fault start | `/ekf2/fault_start` (`std_msgs/Empty`) | – | starts the faults of `faults.yaml` (tests only) | – |

### Outputs

| Topic | Content |
|---|---|
| `/ekf2/droneK/odom` | 100 Hz, **only while tracking**. Pose (ENU) with roll / pitch / yaw and covariance; `twist.linear` = velocity in the **world** frame (like aruco_detection, as `magis_swarm_control` expects); `twist.angular` = body rates (gyro − estimated bias). |
| `/ekf2/droneK/diag` | 1 Hz `DiagnosticArray`: status, biases, fusion horizon, camera age, fused / rejected / late counts per sensor, fault counts |
| `/ekf2/droneK/camera_pnp` | px4 mode: the raw per-frame camera solution (marker centre, stamp = exposure), for analysis |

## 3. Data pipeline

```
 magisros (IMU, FC attitude, baro, ToF)             aruco_detection detector (/real|gazebo/camera/markers)
            │ stamp = arrival                 │                       │  px4: PnP per frame (camera/pnp_camera)
            ▼                                 ▼                       ▼
   measurement time = arrival − configured delay              measurement time = exposure stamp
            └───────────────────────────┬────────────────────────────┘
                                         ▼
               FaultInjector (pass-through unless faults.yaml enables it)
                                         ▼
               queue, sorted by MEASUREMENT time
                                         ▼
   ┌──────── DELAYED HORIZON  t_h = now − horizon  (horizon adapts to the camera latency, ~35 ms sim, ~120 ms real) ────┐
   │  1. PREDICT with the IMU up to each measurement time (midpoint integration, biases removed, P grows)          │
   │  2. UPDATE with that measurement: gate (outlier test) → Kalman gain → Joseph covariance update → correct state │
   │  3. LIFECYCLE: TRACKING / COASTING / LOST, state inhibition, resets                                            │
   └───────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                                         ▼
   OUTPUT at "now": the horizon state re-integrated over the buffered IMU samples (zero latency)
                                         ▼
   /ekf2/droneK/odom (100 Hz)  → drone_odom_publisher → /droneK/odom → magis_swarm_control
```

**Step by step:**

1. **Time-stamping.** magisros stamps telemetry on arrival, so the filter subtracts the configured delay. Camera
   frames keep their exposure stamp.
2. **Delayed horizon** (PX4 `imu_delayed`). The filter runs `horizon` seconds behind "now", so every measurement for
   that moment has arrived. Each one is fused in time order at its exact time: the prediction is split there.
   Anything older than the horizon when it arrives is dropped and counted as *late*.
   - The horizon **adapts**: the 95th percentile of the measured camera delays + 5 ms, between the telemetry delays
     and 0.25 s.
   - A frame later than the current horizon raises it at once.
3. **Prediction.**
   ```
   ω = gyro − bg
   f = accel − ba
   a = R(q) f + g
   p += v dt + ½ a dt²
   v += a dt
   q ← q ⊗ Exp(ω dt)
   ```
   The covariance grows with `P = F P Fᵀ + Q`. During a real IMU gap (> 0.1 s) it predicts with constant velocity.
4. **Updates.** Each one compares the measurement z with what the state predicts, h(x):

   | Measurement | h(x) | Gate |
   |---|---|---|
   | Camera position | `p + R(q)·(0,0,0.032) + (0,0,bzc)`: the camera sees the marker centre, 32 mm above `base_link` | joint 3-D 5σ test, then fused as xy and z |
   | Camera yaw | `yaw(q)` | 3σ (rejects the 180° ArUco flips) |
   | Camera velocity (gazebo input only) | `v` | 5σ |
   | FC roll / pitch | `roll(q)`, `pitch(q)` | 5σ |
   | ToF | `(p_z + (R·mount)_z − floor) / cos(tilt)` | 3σ (rejects a drone flying underneath) |
   | Baro (off) | `p_z + bbaro` | 5σ |

   Each update follows the same steps:
   - **gate:** the normalised innovation must pass, or the sample is rejected;
   - **Kalman gain:** `K = P Hᵀ S⁻¹`;
   - **Joseph covariance update;**
   - **state correction.** Unobservable states are *inhibited*: the camera z bias is only learned while the ToF
     works.
5. **Output at "now".** The horizon state is re-integrated over the buffered IMU samples to the present (zero
   latency). PX4's output predictor is available as `filter.output_mode: predictor`.
6. **Lifecycle:**
   - `INIT` → `TRACKING`: on the first camera frame plus 10 IMU samples (tilt from gravity, yaw from the camera).
   - `COASTING`: no camera for 0.2 s (still published).
   - `LOST`: no camera for 0.5 s; **the output stops**.
   - Re-acquired: on 3 consistent frames.
   - Camera rejected for 0.3 s while frames keep coming: the position is reset to the median of the consistent
     frames (PX4's "fusion timeout → reset").

## 4. State and parameters

**Nominal state.**

| Symbol | Meaning |
|---|---|
| `q` | attitude, body FLU → world ENU |
| `v` | velocity [m/s], world frame |
| `p` | position of `base_link` [m], world frame |
| `bg` | gyro bias [rad/s] |
| `ba` | accelerometer bias [m/s²] |
| `bzc` | camera height bias [m] |
| `bbaro` | baro offset [m] |

**Error state (17).** `[δθ(3), δv(3), δp(3), δbg(3), δba(3), δbzc, δbbaro]`, with the global attitude error of PX4,
`q_true = Exp(δθ) ⊗ q`. The covariance `P` is 17 × 17.

**Configuration.** Every number lives in `config/` and the code has **no defaults**. A missing, unknown or wrongly
typed key stops the node with one message listing them all.

| File | Contents |
|---|---|
| `ekf2.yaml` | the filter |
| `modes.yaml` | per-mode differences |
| `node.yaml` | topics, rates, PnP camera |
| `faults.yaml` | fault injection (off) |
| `recorder.yaml`, `fault_scenarios.yaml` | tools |

### `ekf2.yaml` (px4 mode values; tuned values marked ★)

| Parameter | Value | Meaning (PX4 equivalent) |
|---|---|---|
| `imu.delay` | 0.005 s | telemetry delay subtracted from the arrival stamp |
| `imu.gyro_noise` ★ | 0.042 rad/s | gyro noise per sample (EKF2_GYR_NOISE, PX4 default 0.015) |
| `imu.accel_noise` ★ | 0.7 m/s² | accel noise per sample (EKF2_ACC_NOISE, 0.35) |
| `imu.gyro_bias_noise` | 0.001 rad/s² | gyro bias random walk (EKF2_GYR_B_NOISE) |
| `imu.accel_bias_noise` ★ | 0.006 m/s³ | accel bias random walk (EKF2_ACC_B_NOISE, 0.003) |
| `imu.gyro_bias_limit` / `accel_bias_limit` | 0.15 rad/s / 0.4 m/s² | bias clamps (EKF2_GYR_B_LIM / EKF2_ABL_LIM) |
| `imu.nominal_rate` | 100 Hz | = magisros `imu_rate` (set by the launch file) |
| `imu.timeout` / `max_gap` | 0.5 s / 0.1 s | no IMU → LOST / longer gaps are bridged with constant velocity |
| `camera.pos_noise_xy` ★ / `pos_noise_z` | 1.75 mm / 15 mm | minimum camera σ (the PnP covariance is used when larger) |
| `camera.pos_gate` | 5 σ | camera position gate (EKF2_EV_POS_GATE) |
| `camera.use_yaw` / `yaw_noise` / `yaw_gate` | true / 0.02 rad / 3 σ | camera yaw, the only absolute yaw |
| `camera.marker_dz` | 0.032 m | marker centre above `base_link` |
| `camera.use_z_bias` / `z_bias_noise` / `z_bias_init` | true / 0.002 m/s / 0.05 m | camera height bias (learned against the ToF) |
| `camera.use_velocity` / `vel_noise` / `vel_gate` | false / 0.1 m/s / 5 σ | camera velocity (gazebo input only) |
| `camera_velocity.enabled` | true | velocity from two consecutive camera positions that both passed the position gate (since 2 Dec 2026); `false` gives the filter as before. In a replay of a real flight against the mocap it did not change the velocity accuracy |
| `camera_velocity.min_dt` / `max_dt` | 0.02 s / 0.2 s | a pair of frames closer or further apart than this is skipped |
| `camera_velocity.noise` / `noise_scale` | 0.30 m/s / 8 | smallest measurement σ, and a factor on the σ from the two positions (the positions are already fused, so the velocity is weak on purpose) |
| `camera_velocity.gate_probability` / `gate_z_separately` / `max_residual` | 0.99 / true / 1.0 m/s | chi-square gate on the residual against the predicted velocity (covariance of the filter plus the measurement σ; xy and z checked on their own), and a hard cap on the residual |
| `camera_velocity.warn_reject_rate` | 0.3 | `ekf2_node` warns when more than this share of the updates is rejected over 5 s; the counters `cam_vel_diff` and `test_ratio_vel` are in `/ekf2/droneK/diag` |
| `camera.rate_limit` / `cov_scale` | 0 (all) / 1.0 | |
| `fc_attitude.enabled` / `noise` ★ / `gate` | true / 0.056 rad / 5 σ | FC roll and pitch |
| `tof.enabled` / `noise` ★ / `noise_scale` / `gate` | true / 7 mm / 1 % of range / 3 σ | ToF (EKF2_RNG_NOISE, EKF2_RNG_SFE) |
| `tof.delay` / `min_range` / `max_range` / `max_tilt` | 0.03 s / 0.04 m / 3 m / 0.35 rad | |
| `tof.mount` / `z_floor` / `valid_timeout` | (0, 0, 0) m / 0 m / 0.5 s | |
| `baro.enabled` / `noise` / `bias_noise` | false / 0.15 m / 0.01 m/s | baro (off: it drifts) |
| `gravity.enabled` | false | accelerometer as gravity direction (EKF2_IMU_CTRL bit 2); the FC attitude does it better |
| `filter.horizon_adaptive` / `horizon_quantile` / `horizon_margin` | true / 0.95 / 5 ms | adaptive fusion horizon (not in PX4) |
| `filter.horizon_delay` / `horizon_min` | 0.25 s / 0.02 s | horizon limits (EKF2_DELAY) |
| `filter.output_mode` | reintegrate | or `predictor` (PX4's output predictor, `output_tau_vel` / `output_tau_pos` 0.25 s) |
| `filter.init_*_sigma` | att 0.1 rad, vel 0.5 m/s, pos 0.1 m, gyro bias 0.05, accel bias 0.2 | initial uncertainty |
| `filter.init_samples` / `vel_limit` / `var_min` | 10 / 5 m/s / 1e-12 | |
| `lifecycle.coast_warn` / `coast_time` | 0.2 s / 0.5 s | COASTING / LOST (output stops) |
| `lifecycle.reject_timeout` / `reacquire_reset` | 0.3 s / true | reset after continuous rejections / on re-acquisition |

## 5. Results (Gazebo, 4 drones, competition pattern; mean over drones against Gazebo truth)

> These numbers are a record of earlier runs, when the simulation still offered Gazebo ground truth (the drones then flew on it with every estimator in shadow, and the estimators were graded against it). That ground-truth input, the `gazebo` filter mode, the `cascade` rows' mode and `tof_sim_node` are removed: the simulation now flies on the camera chain only (`make use gazebo-camera`). The truth is still available for grading with `truth:=true` (the recorder's `truth` stream).

### Accuracy of every estimator (drones flying on truth, every estimator in shadow)

| Estimator | 3D position | moving | x / y / z [mm] | velocity x / y / z [cm/s] | roll / pitch [°] | yaw [°] | rates p / q / r [°/s] |
|---|---|---|---|---|---|---|---|
| raw camera (per-frame PnP) | 7.5 mm | 8.1 mm | 1.3 / 1.7 / 7.2 | – | – | 0.14 | – |
| aruco_detection EKF | 8.5 mm | 9.4 mm | 2.1 / 3.3 / 7.5 | 0.7 / 1.2 / 7.1 | 0.70 / 0.56 | 0.12 | – |
| **ekf2 cascade** | 5.2 mm | 5.8 mm | 2.4 / 3.6 / 2.8 | 0.9 / 0.9 / 1.7 | 0.16 / 0.20 | 0.06 | 0.69 / 0.70 / 0.60 |
| **ekf2 PX4-only** | **3.6 mm** | **4.4 mm** | 1.5 / 1.8 / 2.8 | 0.7 / 0.9 / 1.8 | **0.16 / 0.20** | **0.05** | 0.69 / 0.70 / 0.60 |
| FC attitude | – | – | – | – | 0.17 / 0.21 | (magnetic) | – |
| raw gyro | – | – | – | – | – | – | 0.63 / 0.63 / 0.58 |

Latency of the output: ekf2 0 ms (it predicts to "now"); the raw camera frames arrive 14–30 ms late. Including that
latency, the 3D error is 3.6 mm (ekf2 PX4-only) vs 8.8 mm (raw camera).

![estimator comparison](docs/results/e1_estimator_comparison.png)

### Closed loop: the drones fly on each estimator

| Drones fly on | Flown odometry 3D RMSE | Moving | ekf2 PX4-only in the same flight |
|---|---|---|---|
| **ekf2 PX4-only** | **3.3 mm** | 4.6 mm | 3.3 mm |
| ekf2 cascade | 7.6 mm | 6.8 mm | 3.3 mm |
| aruco_detection EKF | 10.0 mm | 10.1 mm | 3.4 mm |

### PX4-only vs cascade

**PX4-only is more accurate in every axis** (3.6 vs 5.2 mm). A per-frame camera measurement is independent and
carries its true exposure time, which is what an EKF assumes. The cascade feeds in data that is already filtered,
time-correlated and stamped "now", so the same information is counted twice. The cascade tolerates camera outliers
better, because the first filter absorbs them.

### What makes the difference (offline replay, 3D RMSE PX4-only / cascade)

| | PX4 output predictor | re-integration (default) |
|---|---|---|
| fixed horizon 0.25 s (PX4 style) | 19.9 / 17.0 mm | 8.8 / 9.5 mm |
| adaptive horizon (default) | 9.7 / 9.4 mm | **4.3 / 5.9 mm** (3.6 / 5.2 after noise tuning) |

### Sensor faults (offline campaign, 24 scenarios; PX4-only 3D RMSE, baseline 3.7 mm)

| Fault | Result |
|---|---|
| camera blind 0.3 s / 1 s | 3.7 / 3.8 mm (bridged; LOST and re-acquired after 1 s) |
| camera dies | output stops 0.5 s later (safety) |
| camera noise ×2 / ×5 | 7.0 / 18.1 mm |
| 5 % camera outliers of 0.3 m | 14.3 mm (cascade 5.3 mm) |
| 180° yaw flips 5 % | 3.7 mm (all rejected) |
| camera +100 / +200 ms latency | 5.2 / 7.2 mm |
| IMU at 25 Hz / 3× noise / 20 ms unmodelled delay / 0.3 s dropouts | 4.0 / 4.8 / 3.9 / 3.7 mm |
| gyro bias step 2 °/s | 4.3 mm, roll / pitch 0.47 / 0.50° |
| no ToF / ToF seeing a drone underneath | 6.4 / 3.8 mm |
| no FC attitude | 3.7 mm (roll / pitch 0.18 / 0.21°) |
| everything at once (realistic mix) | 17.7 mm |
| not observable (calibrate instead): ToF bias 5 cm, camera offset 2 cm, FC trim 2° | 47 mm / 19 mm / 1.5° tilt |

Online fault flights:
- **Degraded camera + ToF:** the circle and the circular wave were flown on the faulty filter.
- **2 s camera blackout:** LOST → silent → the controller's ODOM_LOST → recovered when the camera returned.

**Finding:** `FORMATION 4 line` puts the outer drones at the edge of the roof camera's view. Their markers are lost
for 1–10 s, for every estimator. Details in [docs/RESULTS.md](docs/RESULTS.md).

## 6. How to run

### On the real drones: `make ekf_fusion TOF=true|false`

Phase 4 of the camera test (after `make camera`, `make aruco` and `make drones`). It starts the filter in mode px4 for every
drone of `make drones` and `drone_odom_publisher`, so `/droneK/odom` exists for the controller:

```bash
make ekf_fusion TOF=false      # camera + IMU + FC attitude
make ekf_fusion TOF=true       # also the ToF range /droneK/magisros/tof
```

Settings: `config/real.yaml` (the default for `tof`, the calibrated camera pose file, the odometry input topic); the IMU rate is the
`camera.imu_rate` of `config/real.yaml`, the same value `make drones` gives to magisros (real-camera profile); the real topic names are
`config/profile_real.yaml`. Decide TOF after `make drones`: `ros2 topic list | grep tof` (magisros has no ToF publisher yet).
Without `config/localization/calibration/cameras_calibrated.yaml` the nominal camera pose is used and the launch warns that the odometry is
not in the room frame.

**In simulation** the same filter runs with `env:=gazebo` (profile `gazebo-camera`): `make use gazebo-camera`, then
`make camera`, `make aruco`, `make drones`, `make ekf_fusion`, `make controller`. It reads `/gazebo/camera/markers` (`config/profile_gazebo.yaml`),
the camera pose of `aruco_detection/config/cameras_sim.yaml`, runs on simulation time, and takes its IMU, attitude and ToF
from the simulated drone (`/droneK/magisros/...`). `tof` defaults to false there too; `make ekf_fusion TOF=true` uses the
simulated ToF (a downward ray sensor on the Gazebo drone). No Gazebo ground truth goes in.

Settings of `ekf2.launch.py` (the arguments the make steps pass): `drones`, `modes` (only `px4`), `use_sim_time`, `imu_rate`, `tof`,
`cameras_file`, `profile` (an extra YAML on top of `config/*.yaml`: `profile_real.yaml` or `profile_gazebo.yaml`), `faults` (a fault-injection
YAML), `record` (a CSV recording folder).

```bash
make build && make test                          # build; aruco_detection pytest + 37 ekf_fusion gtests
make ekf_fusion                                  # the profile's chain (real or gazebo)
make drones ARGS="truth:=true"                   # (gazebo) also publish the Gazebo truth /droneK/gz/odom, for the recorder's grading
```

Offline tools (no ROS needed):

```bash
ekf2_analyse.py <recording dir>                                    # grade every estimator: report.md, metrics.json, plots
ekf2_replay --recording DIR --drone 1 --mode px4 --config config/localization/ekf_fusion --out out.csv [--set key=value ...]
ekf2_tune.py <recording dir> --mode px4 --descent imu.accel_noise camera.pos_noise_xy ...
ekf2_fault_campaign.py <recording dir> --modes px4         # config/fault_scenarios.yaml
```

## 7. Code layout (the magis_swarm_control style)

| Path | Contents |
|---|---|
| `include/ekf_fusion/` | **all headers** |
| `utils/types.hpp` | every type and parameter struct (no defaults) |
| `utils/param_reader` | strict loading |
| `utils/rotation` | rotations |
| `estimator/ekf2` | the filter: `ekf2.cpp` prediction / lifecycle, `ekf2_updates.cpp` measurements, `ekf2_output.cpp` output at now |
| `camera/pnp_camera` | per-frame PnP (OpenCV IPPE_SQUARE, aruco_detection geometry) |
| `faults/fault_injector` | sensor faults (online and offline) |
| `io/` | CSV recordings, YAML without ROS |
| `replay/` | the offline replay, identical to the node |
| `ros/` | the **only** code that includes ROS: parameter bridge, `ekf2_node`, `recorder_node` |

- `src/` mirrors `include/`.
- `CMakeLists.txt` stops the build if a core file includes ROS.
- `launch/ekf2.launch.py` merges `config/*.yaml` into one parameter dict per node (the Foxy wildcard issue), one
  process per drone and mode.
- `test/` holds 37 gtests on synthetic flights: maths, parameters, accuracy, every fault type, PnP.

## 8. Open points

- PX4-only with camera outliers: one landing transient (1 drone of 4) remains.
- A sudden jump in camera latency paused the output for ~0.3 s online. Fixed in code (the "fast attack" horizon) but
  not yet verified in flight.
- Real drone:
  - ToF in the firmware (driver compiled out, no MSP message);
  - measured Wi-Fi delays in an `ekf2_profile`;
  - tuning on a recorded real flight.
