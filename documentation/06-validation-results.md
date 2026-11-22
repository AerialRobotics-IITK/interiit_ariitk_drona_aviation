# 6. Validation results

Full tables: `evaluations/realism/REPORT.md`, `sim_vs_real.md`, `real_reference.json`.

## Simulated vs real

| quantity | real | simulated |
|---|---|---|
| corner jitter at rest | 0.22 px | 0.22 px |
| edge rise 10-90 % | 2.4 px | 2.5 px |
| detected edge loss at rest | 0.43 px | 0.39-0.43 px |
| P(detected) at blur 1-1.5 / 1.5-2.5 / 2.5-4 px | 0.85 / 0.40 / 0.08 | 0.96 / 0.29 / 0.00 |
| EKF 3D median | 30 mm (held out), 47 mm (calibration session); hand-moved marker | hover 26, slow 29, fast 68 mm; flying drone |

Same size and same direction of change under the same EKF edits, but not the same experiment (hand-moved marker seen from the side vs a drone seen from above). Simulated detection falls off slightly faster at high blur.

## Closed loop, 4 drones

| target | result | availability | position RMSE |
|---|---|---|---|
| `sim_aruco_check` | PASS | 100 % | 12.8 / 13.4 / 15.1 mm |
| `sim_aruco_real_check` | PASS | 100 % | 49.8 / 47.0 / 43.8 mm (hover 26-29) |
| `sim_aruco_real_check CAM_PROFILE=real_uncalibrated` | FAIL | 100 % | ~91 mm |
| `sim_aruco_real_check`, default 1 m/s controller | FAIL | ~11 % | overshoot, marker lost, odom lost |

## Formations

| run | formation RMS | camera odom RMS | min 3D sep | result |
|---|---|---|---|---|
| ideal, 4 drones | 2.0-2.6 cm | 0.6-1.0 cm | 0.30 m | PASS |
| real, 4 drones | 3.0-4.2 cm | 2.7-3.9 cm | 0.30-0.33 m | PASS |
| real, uncalibrated lens | 8.4-9.2 cm | 8.2-8.4 cm | 0.26 m | FAIL (whole formation 8.4 cm off) |
| real, 6 drones, timeouts relaxed | 3.7-4.4 cm | 3.6-4.5 cm | 0.15 m | formation PASS, drone 1 odometry limit FAIL |

Reliability, real picture, 4 drones, default timeouts: **3 of 6 passed**; failures were an EKF excursion, a drone lost from the first hold, and two drones off slot in the circles. The ideal camera passed every time. The machine (load 19-22 on 12 cores, detections at 10-15 per simulated second instead of ~24) is the likely cause, not proven. Run on a quiet machine or relax the timeouts.

## What the formation checks found

1. A drone above another hides its marker. Fixed by the slot planner (min separation 0.13 -> 0.30 m).
2. Altitude layers up to 1.4 m put outer slots at the picture edge (pixel column 1910 of 1920).
3. Seven or more drones are limited by the marker dictionary: ids 7-10 have pairs at Hamming distance 2.
4. Six drones overload the simulation (gaps up to 0.83 s), tripping both 0.3 s watchdogs; `cam_timeout:=0.8`, `odom_timeout:=0.8` fix it.

## Limits of the evidence

No real flight or lab calibration was done. Lens, timing and blur come from two short mocap sessions (4.5 min, 50 s) and roof recordings without ground truth. Not covered: more than 6 drones, shapes changing while moving, wind beyond the drift model.
