# 6. Validation results

Full report with plots and data: [`evaluations/sim_runs_2026-11-22/REPORT.md`](../evaluations/sim_runs_2026-11-22/REPORT.md). Everything below is the ideal simulated camera, 4 drones, Gazebo truth vs detected (`odom_in`) vs EKF (`odom_filtered`).

## Closed loop, all runs

| run | camera file | verdict | detected RMSE | EKF RMSE (hover / moving) | EKF p95 |
|---|---|---|---|---|---|
| `sim_aruco_check` | default calibrated camera | PASS | 6.5 mm | 15.7 (7.2 / 18.8) mm | 31.6 mm |
| `sim_aruco_formation_check` | default | PASS | 5.8 mm | 12.0 (6.8 / 15.4) mm | 24.8 mm |
| `sim_aruco_check CAMERAS_FILE=cameras_calibrated.yaml` | ChArUco calibration | PASS | 5.7 mm | 14.5 (7.1 / 17.8) mm | 28.4 mm |
| `sim_aruco_formation_check CAMERAS_FILE=cameras_calibrated.yaml` | ChArUco calibration | PASS | 5.8 mm | 12.8 (6.3 / 16.6) mm | 24.5 mm |
| `sim_aruco_check CAMERAS_FILE=cameras_mocap.yaml` | mocap calibration (side camera) | FAIL: no estimate, no take-off | | | |

Limits of the check: position RMSE <= 60 mm, yaw RMSE <= 5 deg, availability >= 50 %. All drones of all flown runs pass; yaw RMSE 0.35 deg (detected), 0.55 deg (EKF); availability 100 %.

## Detected vs EKF

- Detected (raw PnP): ~6 mm, 16-20 Hz, gaps up to 0.37 s.
- EKF: ~95 Hz without gaps, 6-7 mm at hover, 15-19 mm while moving (the output is predicted to "now").
- z is the weakest axis (single overhead camera).

## Formations

| run | formation RMS | shape error | camera odom (EKF) RMS | min 3D sep | result |
|---|---|---|---|---|---|
| default camera | 2.1-2.5 cm | 0.7-1.0 cm | 0.8-1.0 cm | 0.32 m | PASS |
| ChArUco file | 2.1-2.6 cm | 0.6-1.0 cm | 0.7-0.9 cm | 0.31 m | PASS |

## What the formation checks found (earlier work, still valid)

1. A drone above another hides its marker. Fixed by the slot planner (min separation 0.13 -> 0.30 m).
2. Altitude layers up to 1.4 m put outer slots at the picture edge (pixel column 1910 of 1920).
3. Seven or more drones are limited by the marker dictionary: ids 7-10 have pairs at Hamming distance 2.
4. Six drones overload the simulation (gaps up to 0.83 s), tripping both 0.3 s watchdogs; `cam_timeout:=0.8`, `odom_timeout:=0.8` fix it.

## Limits of the evidence

Simulation only, ideal camera: Gazebo and the EKF share the camera file, so a wrong real calibration cannot show here (use `make mocap_compare` on the real camera). No real flight was done. Not covered: more than 6 drones, shapes changing while moving, wind beyond the drift model.
