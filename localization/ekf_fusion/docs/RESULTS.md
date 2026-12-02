# ekf_fusion results (Gazebo, 23 Nov 2026)

> Note: the `cascade` mode (the aruco_detection EKF fed into this filter) was removed from the code; the results below that mention it are the record of the comparison.

**Setup.**
- Gazebo with 4 Pluto SITL drones, one C920 camera on the roof centre, `aruco_detection` (detector and the aruco_detection EKF),
  and both ekf2 filters.
- `magis_swarm_control` flies the competition pattern: take-off to 1 m, circle formation, circular wave, line
  formation, linear wave, land.
- Every estimator is graded against Gazebo truth while airborne by `scripts/ekf2_analyse.py`. Numbers are the
  **mean over the 4 drones**; "max" is the largest over all drones.
- Each run's raw data (CSV), report and plots are in its recording folder (`record:` argument of `ekf2.launch.py`; `estimation.yaml` existed when these runs were made and is removed).

Sources compared:

| Name | What it is |
|---|---|
| `pnp` | raw camera: per-frame PnP of the marker centre |
| `aruco_ekf` | the aruco_detection EKF (`/droneK/odom_in`) |
| `ekf2_px4` | this filter, PX4-only |
| `ekf2_cascade` | this filter on top of the aruco_detection EKF |
| `fc_att` | the flight controller's own attitude |
| `imu_gyro` | the raw gyro |

## 1. Answer to the task: PX4-only or cascade?

**PX4-only is better on every axis except one,** and it is more robust:

| E1 (flying on truth), final config | 3D position RMSE | while moving | z RMSE | vel RMSE x/y/z | roll / pitch | yaw | body rates p/q/r |
|---|---|---|---|---|---|---|---|
| raw camera (`pnp`) | 7.5 mm | 8.1 mm | 7.2 mm | – | – | 0.14° | – |
| the aruco_detection EKF (`aruco_ekf`) | 8.5 mm | 9.4 mm | 7.5 mm | 0.7 / 1.2 / 7.1 cm/s | 0.70 / 0.56° | 0.12° | – |
| **ekf2 cascade** | 5.2 mm | 5.8 mm | 2.8 mm | 0.9 / 0.9 / 1.7 cm/s | 0.16 / 0.20° | 0.06° | 0.69 / 0.70 / 0.60 °/s |
| **ekf2 PX4-only** | **3.6 mm** | **4.4 mm** | **2.8 mm** | 0.7 / 0.9 / 1.8 cm/s | **0.16 / 0.20°** | **0.05°** | 0.69 / 0.70 / 0.60 °/s |
| FC attitude (`fc_att`) | – | – | – | – | 0.17 / 0.21° | (magnetic) | – |
| raw gyro | – | – | – | – | – | – | 0.63 / 0.63 / 0.58 °/s |

Why PX4-only wins:
- The cascade's input is already filtered: its samples are time-correlated and over-confident, and stamped "now"
  with a latency compensation the second filter cannot see. Fusing it again counts the same information twice.
- The raw per-frame PnP is independent, frame by frame, with its true exposure time and covariance, which is exactly
  what an EKF assumes.

What the cascade does better:
- vertical velocity, marginally (1.7 vs 1.8 cm/s);
- it is not affected by camera outliers, because the aruco_detection filter absorbs them first (fault campaign, section 4).

What it does worse:
- it inherits the aruco_detection track losses (E1 availability 0.91 for the aruco_detection EKF vs 0.92 for PX4-only);
- it is 1.4× less accurate.

![estimator comparison](results/e1_estimator_comparison.png)

Honest reading: in x and y the simulated camera is very clean, and the raw per-frame PnP (1.3 / 1.7 mm) is as good as
the filtered estimate (1.5 / 1.8 mm). The filter's value is everything else:
- z: 2.8 vs 7.2 mm;
- velocity, roll / pitch / yaw and body rates, which the camera does not give;
- an output at 100 Hz and at "now", against 30 fps arriving 14–30 ms late. Including that latency, the 3D error is
  3.6 vs 8.8 mm, and 4.4 vs 11.2 mm while moving;
- bridging dropouts and rejecting outliers (section 4).

The real C920 is noisier (1.5 / 2.5 / 17 mm at rest) and later (~120 ms), which is where the fusion pays most.

Both ekf2 modes estimate roll and pitch about 4× better than the aruco_detection EKF, which derives them from its acceleration
state. Their vertical error is 2.7× smaller than the camera's, thanks to the ToF and the IMU.

The latency in the "incl. latency" column (graded against truth at the ARRIVAL time) is 0 for both ekf2 outputs:
they predict to "now". The raw camera arrives 14–30 ms late.

## 2. Closed loop: the drones fly on each estimator

| Run | Drones fly on | Flown estimate: 3D RMSE (all / moving) | Max | ekf2_px4 in the same run | Mission |
|---|---|---|---|---|---|
| E3 | ekf2_px4 | **3.3 / 4.6 mm** | 36 mm | 3.3 mm | circle + circular wave OK; line: see below |
| E4 | ekf2_cascade | 7.6 / 6.8 mm | 40 mm | 3.3 mm | circle + circular wave OK; line: see below |
| E5 | aruco  | 10.0 / 10.1 mm | 60 mm | 3.4 mm | circle + circular wave OK; line: see below (same abort) |

Closed loop changes nothing for the comparison: the PX4-only filter stays at 3.3–3.4 mm in all three runs, whatever the
drones fly on. Flying on it gives the controller odometry 3× more accurate than flying on the aruco_detection EKF (3.3 vs 10.0 mm),
with 4× better vertical velocity (1.9 vs 6.7 cm/s). All three closed-loop runs aborted at the same step (line
formation), whichever estimator was flown on, because of camera coverage.

![closed loop](results/closed_loop_comparison.png)

**Line formation and camera coverage (an important finding for the team).**
- `FORMATION 4 line` puts the outer drones at y = ±0.75 m, at 1 m height. That is the edge of what the roof camera
  sees at that distance (y ±0.4·h = ±0.8 m).
- The detector loses them for 1–10 s, even when flying on truth (E1, drones 1 and 4).
- No estimator can track a marker the camera does not see. The filter does what the MoM requires:
  COASTING (IMU bridge) → LOST after 0.5 s → silent → `magis_swarm_control` ODOM_LOST → the drone lands.
- **Fix (team decision):** turn the line along x (the camera sees ±1.4 m there), shorten it (spacing ≤ 0.35 m), or
  fly higher.

## 3. Tuning (offline replay, `scripts/ekf2_tune.py`)

The offline replay reproduces the online node exactly (E1: 4.26 / 5.90 mm replayed vs 4.3 / 5.9 mm online), so every
number below speaks for the real node.

**Structure** (3D RMSE, px4 / cascade):

| | PX4 output predictor | re-integration (default) |
|---|---|---|
| fixed horizon 0.25 s (PX4 style) | 19.9 / 17.0 mm | 8.8 / 9.5 mm |
| adaptive horizon (default) | 9.7 / 9.4 mm | **4.3 / 5.9 mm** |

Both deviations from PX4 halve the error.

**Noise parameters** (coordinate descent, x0.5 / x2 then x0.7 / x1.4; the score weighs 1 cm = 10 cm/s = 1° of tilt):

| | px4 | cascade |
|---|---|---|
| 3D RMSE before → after | 4.26 → 3.65 mm | 5.90 → 5.19 mm |
| gyro_noise (PX4 0.015) | 0.042 | 0.042 |
| accel_noise (PX4 0.35) | 0.7 | 0.49 |
| accel_bias_noise (0.003) | 0.006 | 0.0042 |
| camera xy floor | 1.75 mm | 4 mm |
| camera z floor | 15 mm | 56 mm (lean on the ToF) |
| FC attitude σ | 0.056 rad | 0.04 rad |
| ToF σ | 7 mm | 3.5 mm |

Not adopted: `horizon_quantile` 0.665. It scored marginally better only because the sim camera latency is very
regular; on the real camera it would drop a third of the frames. Kept at 0.95.

## 4. Fault campaign (offline, `config/fault_scenarios.yaml`, `scripts/ekf2_fault_campaign.py`)

- 24 scenarios × 2 modes × 4 drones on E1.
- The faults start 5 s after take-off; everything after that is graded (formations, waves, landing).
- Full table: `fault_campaign_E1_final.md`.

| scenario | what | PX4-only 3D / moving / max [mm] | PX4-only roll/pitch [deg] | cascade 3D / moving / max [mm] | avail. |
|---|---|---|---|---|---|
| baseline | no fault | 3.7 / 4.4 / 48 | 0.16 / 0.20 | 5.3 / 5.8 / 54 | 0.911 |
| cam_drop_0.3s | camera blind 0.3 s, 5 times (motion blur, occlusion) | 3.7 / 4.4 / 48 | 0.16 / 0.20 | 5.3 / 5.8 / 54 | 0.911 |
| cam_drop_1s | camera blind 1 s, 3 times (longer than coast_time = LOST, then re-acquired) | 3.8 / 4.6 / 48 | 0.16 / 0.20 | 5.4 / 5.8 / 54 | 0.891 |
| cam_off | camera dies for good at 10 s | 3.9 / 7.5 / 23 | 0.13 / 0.17 | 4.8 / 6.2 / 14 | 0.123 |
| cam_noise_x2 | extra camera noise 3/3/10 mm, yaw 1 deg (doubles the sim PnP noise; like the real C920) | 7.0 / 7.4 / 69 | 0.18 / 0.22 | 5.9 / 6.3 / 52 | 0.911 |
| cam_noise_x5 | extra camera noise 6/6/30 mm, yaw 3 deg | 18.1 / 17.6 / 225 | 0.21 / 0.26 | 7.4 / 7.6 / 69 | 0.908 |
| cam_outliers | 5 % of camera frames 0.3 m off (wrong marker / bad corners) | 14.3 / 22.6 / 538 | 0.16 / 0.20 | 5.3 / 5.8 / 54 | 0.910 |
| cam_yaw_flips | 5 % of camera yaws turned by 180 deg (ArUco ambiguity) | 3.7 / 4.4 / 48 | 0.16 / 0.20 | 5.3 / 5.8 / 54 | 0.911 |
| cam_bias_2cm | camera x offset of 2 cm from 10 s on (calibration error) | 19.0 / 20.2 / 51 | 0.16 / 0.20 | 18.9 / 20.1 / 57 | 0.911 |
| cam_delay_+100ms | camera 100 ms later (real C920 latency is ~120 ms, sim ~25 ms) | 5.2 / 6.1 / 73 | 0.16 / 0.20 | 6.3 / 6.9 / 78 | 0.907 |
| cam_delay_+200ms | camera 200 ms later | 7.2 / 8.3 / 116 | 0.17 / 0.20 | 7.9 / 8.7 / 108 | 0.905 |
| imu_25hz | IMU link 4x slower (100 -> 25 Hz) | 4.0 / 4.7 / 53 | 0.19 / 0.22 | 5.5 / 5.9 / 59 | 0.911 |
| imu_noise_x3 | extra IMU noise 0.03 rad/s, 0.3 m/s^2 (motor vibration) | 4.8 / 5.2 / 48 | 0.23 / 0.26 | 6.4 / 6.5 / 54 | 0.911 |
| imu_gyro_bias_step | gyro bias step of 2 deg/s on every axis at 10 s | 4.3 / 4.7 / 48 | 0.47 / 0.50 | 5.9 / 6.0 / 54 | 0.911 |
| imu_accel_bias_step | accelerometer bias step of 0.2 m/s^2 (x, y) at 10 s | 3.9 / 4.7 / 48 | 0.36 / 0.31 | 5.5 / 6.1 / 54 | 0.911 |
| imu_delay_+20ms | IMU 20 ms older than the filter assumes (unmodelled Wi-Fi delay) | 3.9 / 4.5 / 48 | 0.16 / 0.20 | 5.5 / 5.9 / 54 | 0.911 |
| imu_drop_0.3s | IMU silent 0.3 s, 3 times (Wi-Fi hiccup) | 3.7 / 4.5 / 48 | 0.17 / 0.22 | 5.3 / 5.7 / 54 | 0.911 |
| tof_off | no ToF at all (as on the real drone today) | 6.4 / 8.2 / 78 | 0.16 / 0.20 | 9.7 / 11.0 / 69 | 0.911 |
| tof_underneath | 10 % of ToF readings 0.5 m short (another drone underneath) | 3.8 / 4.7 / 63 | 0.16 / 0.20 | 5.4 / 5.9 / 54 | 0.911 |
| tof_bias_5cm | ToF reads 5 cm long from 10 s on (mounting / floor) | 46.6 / 49.8 / 87 | 0.16 / 0.20 | 46.8 / 49.9 / 76 | 0.911 |
| tof_noise_2cm | extra ToF noise 2 cm | 9.0 / 9.7 / 58 | 0.16 / 0.20 | 10.1 / 10.4 / 55 | 0.911 |
| fc_att_off | no FC attitude telemetry | 3.7 / 4.4 / 48 | 0.18 / 0.22 | 5.3 / 5.7 / 54 | 0.911 |
| fc_att_bias_2deg | FC roll / pitch 2 deg off from 10 s on (accelerometer trim) | 4.0 / 4.7 / 48 | 1.54 / 1.50 | 6.1 / 6.3 / 54 | 0.911 |
| real_world_mix | camera noise x2 + 100 ms more delay + 2 % outliers + yaw flips, IMU at 25 Hz with vibration, no ToF | 17.7 / 19.3 / 106 | 0.35 / 0.38 | 16.6 / 17.5 / 140 | 0.908 |

**What the campaign forced to fix** (before → after, PX4-only):

| Problem | Before | Fix | After |
|---|---|---|---|
| 5 % camera outliers of 0.3 m | diverged: 10.5 m RMSE | joint 3-D Mahalanobis gate; only accepted xy keeps the track alive; PX4-style reset on rejection timeout to the median of 5+ consistent innovations, keeping the IMU velocity; tight covariance after a reset | 14.3 mm (4.4 mm on 3 of 4 drones; one landing transient of 0.5 m remains, see open points) |
| 0.3 s IMU dropouts | 97 mm max | constant-velocity prediction across real IMU gaps; the horizon and the output keep going | 3.7 mm, 48 mm max (= no fault) |
| 5× camera noise | 40 mm, 810 mm max | same gate / reset changes | 18 mm, 225 mm max (the configured noise is 5× too small: configure it) |

**Limits (not fixable inside the filter, documented):**

| Fault | Effect | What to do |
|---|---|---|
| ToF bias 5 cm | ~47 mm z error | the ToF is the height reference: calibrate its mount on the ground |
| camera calibration offset 2 cm | 19 mm | unobservable: calibrate the camera (the ChArUco procedure in localization/calibration/) |
| FC attitude trim 2° | 1.5° tilt error | calibrate the FC accelerometer, or set `fc_attitude.enabled: false` (0.18° without it) |
| camera noise 5× above the configured noise | rejections pile up | configure the measured noise (`camera.pos_noise_*`) |

## 5. Online fault demonstrations (closed loop on ekf2_px4)

| Run | Faults (started 3 s after take-off) | Result |
|---|---|---|
| E6 | camera noise 4 / 4 / 15 mm, 3 % outliers of 0.3 m, +80 ms latency, 3 % yaw flips, 10 % ToF readings 0.5 m short | flew circle + circular wave on the faulty filter; ekf2_px4 12.9 mm (21.5 moving, 179 max), ekf2_cascade 8.6 mm, the camera pipeline 9.2 mm. When the faults started, the sudden +80 ms latency made frames late until the adaptive horizon caught up (10 frames): the output paused just over the controller's 0.3 s ODOM_LOST limit, then all drones recovered and continued. |
| E7 | camera blind 0.3 s at 10 s, then 2 s at 25 s | 0.3 s: COASTING, the IMU bridges, the output keeps flowing. 2 s: after 0.5 s every filter goes LOST and silent -> magis_swarm_control ODOM_LOST on all 4 drones -> controller released (firmware holds level + altitude) -> the camera returns, the filters re-acquire, the fault clears inside the 2 s fault_persist_time -> drones back to HOVER. The controller then forgot the circle (a faulted drone leaves the formation), WAVE was refused, the script landed all drones safely. The flown odometry (ekf2_px4) over the whole run: 3.1 mm 3D RMSE, 19 mm max. |

## 6. IMU rate (E2: flying on truth, IMU polled at 25 Hz instead of 100)

The E2 run (IMU polled at 25 Hz) failed for infrastructure reasons: the drones' readiness checks timed out in the
simulation, before take-off. The offline decimation below answers the question instead.

In the offline replay of E1, decimating the IMU to 25 Hz costs only 0.3 mm (fault campaign, `imu_25hz`). The filter
works with today's magisros default rate.

## 7. Sensor errors measured in the simulation (against Gazebo truth)

| Sensor | Error |
|---|---|
| gyro (raw `gyroADC`, 100 Hz snapshots) | 0.63 °/s = 0.011 rad/s per sample; no measurable delay |
| accelerometer (`accSmooth`) | 0.07 m/s² x, y; 0.27 m/s² z |
| FC attitude (`MSP_ATTITUDE`) | 0.17 / 0.21° roll / pitch |
| raw camera PnP (marker centre) | 1.3 / 1.7 / 7.2 mm; yaw 0.14°; latency 14 ms median, 30 ms p99, rare 0.3–0.6 s stalls |
| IMU stamps | quantised by the 5 ms sim clock: 4–8 % share a stamp (re-stamped 1 ms apart, not dropped) |

## 8. Open points

0. **Online, a sudden jump of the camera latency** (E6: +80 ms at once) pauses the output for ~0.3 s while the
   adaptive horizon re-learns it (it recomputes every 10 frames). Next step: when a frame arrives late, raise the
   horizon at once and let it relax slowly (fast attack / slow decay).

1. **PX4-only with camera outliers during the landing descent.** One drone of four still had a 0.5 m transient for
   ~0.9 s while descending (fault campaign `cam_outliers`). The other three drones and every flight phase above
   0.5 m are at baseline accuracy. The cascade does not have it, because the aruco_detection filter absorbs the outliers. Next
   step: an innovation-based adaptive camera noise (inflate R while the normalised innovations are too large) and a
   chi-square test on the reset frames.
2. Real drone:
   - real ToF (firmware);
   - measured Wi-Fi delays in a profile YAML;
   - a recorded real flight for tuning against the mocap-vs-camera data (task points 1–2).
3. Line formation vs camera coverage (section 2): a team decision.
