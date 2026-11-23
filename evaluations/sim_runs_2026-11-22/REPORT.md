# Simulation report, 2026-11-22: Gazebo vs detected vs EKF

One ideal simulated camera (Gazebo's picture), 4 drones, 5 cm 3x3 markers, 1920x1080, flight at ~1 m. Gazebo renders the lens and pose of a camera file and the detector / EKF are given the same file (exact intrinsics and extrinsics). The realistic-camera simulation (blur, noise, latency, dropped frames) was removed before these runs.

Three signals per drone are compared:

| signal | topic | meaning |
|---|---|---|
| **Gazebo** | `/droneK/gz/odom` | ground truth, 100 Hz |
| **detected** | `/droneK/odom_in` | raw per-frame PnP pose of the marker, before the EKF, at the image stamp |
| **EKF** | `/droneK/odom_filtered` | filtered, predicted to "now", ~95 Hz, what the controller flies on |

Errors are taken against Gazebo interpolated at each sample's stamp, only while the drone is in flight (truth z > 0.1 m).

## 1. What was run

| run | command | camera file | verdict |
|---|---|---|---|
| `default_waypoints` | `make sim_aruco_check 4` | `config/cameras_sim_calibrated.yaml` (fitted lens fx 1415.7, calibrated roof pose) | **PASS** |
| `default_formation` | `make sim_aruco_formation_check 4` | same | **PASS** |
| `charuco_waypoints` | `make sim_aruco_check 4 CAMERAS_FILE=calibration/output/cameras_calibrated.yaml` | ChArUco calibration (fx 1360, z 2.935 m) | **PASS** |
| `charuco_formation` | `make sim_aruco_formation_check 4 CAMERAS_FILE=...cameras_calibrated.yaml` | same | **PASS** |
| `mocap_waypoints` | `make sim_aruco_check 4 CAMERAS_FILE=calibration/output/cameras_mocap.yaml` | mocap calibration (camera at (-2.20, -2.90, 1.59) m, looking horizontally) | **FAIL**: no take-off (see 4) |

All runs: `RECORD=` on, so every run has a `data/<run>.npz` with the three signals; `data/<run>.summary.txt` is the evaluator's own report and `data/<run>.cameras.yaml` is the camera file Gazebo and the EKF used. Console output: `logs/`.

## 2. Results (mean over the 4 drones, in flight)

| run | detected rate | detected RMSE (hover / moving) | detected p95 | EKF RMSE (hover / moving) | EKF p95 | EKF worst | yaw RMSE det / EKF |
|---|---|---|---|---|---|---|---|
| default_waypoints | 18.7 Hz | 6.5 (6.4 / 6.6) mm | 12.9 mm | 15.7 (7.2 / 18.8) mm | 31.6 mm | 151 mm | 0.35 / 0.57 deg |
| default_formation | 16.6 Hz | 5.8 (5.3 / 6.3) mm | 11.2 mm | 12.0 (6.8 / 15.4) mm | 24.8 mm | 107 mm | 0.35 / 0.52 deg |
| charuco_waypoints | 20.3 Hz | 5.7 (5.4 / 5.9) mm | 11.3 mm | 14.5 (7.1 / 17.8) mm | 28.4 mm | 142 mm | 0.34 / 0.56 deg |
| charuco_formation | 16.5 Hz | 5.8 (5.4 / 6.2) mm | 11.4 mm | 12.8 (6.3 / 16.6) mm | 24.5 mm | 170 mm | 0.34 / 0.55 deg |

- Every drone of every flown run passes the check limits (position RMSE <= 60 mm, yaw <= 5 deg, availability >= 50 %): EKF RMSE 8-20 mm, 100 % of time covered.
- The EKF's z bias is -0.8 to -1.3 mm, x / y bias under 0.5 mm.
- Formation checks: shape error 6-11 mm, formation RMS 21-26 mm, minimum 3D separation 0.31-0.32 m (limit 0.12 m).
- Per-drone numbers: `stats.csv` (and `stats.json`); the evaluator's own numbers (EKF RMSE 8-20 mm) agree with ours.

### How to read detected vs EKF

- **Detected** is the most accurate position (about 6 mm, p95 11-13 mm) at the instant of the image, but it arrives only at **16-20 Hz** (the Gazebo camera runs below its 30 fps on this machine) and has gaps up to 0.23-0.37 s.
- **EKF** gives a continuous **~95 Hz** estimate with velocity and no gaps (largest gap 0.05-0.07 s). At hover it is as good as the detections (6-7 mm). While the drone moves the error grows to 15-19 mm because the EKF output is **predicted to "now"** and the extrapolation is imperfect when the drone accelerates; the detections are compared at their own image time and carry no such prediction.
- Both follow Gazebo closely in x, y, z and yaw (`plots/*_xyz.png`); the EKF error spikes of 60-170 mm last a frame or two and coincide with fast direction changes of the waypoint flight (`plots/*_error.png`).
- The largest errors are in z (EKF z RMSE 8-19 mm vs x / y 2-6 mm): depth from a single overhead camera is the weakest axis.

## 3. The ChArUco calibration file works as a simulation camera

`cameras_calibrated.yaml` (nominal lens fx 1360, pose z 2.935 m) gives the same accuracy as the default camera (EKF RMSE 14.5 vs 15.7 mm in the waypoint flight, 12.8 vs 12.0 mm in the formation). This is expected: the simulated camera is ideal and Gazebo and the EKF use the same file, so the simulation checks the pipeline with whatever calibration you load, but it cannot tell how wrong a real calibration is. A real calibration error shows up only on the real camera (bias against the mocap truth: `make mocap_compare`).

## 4. The mocap calibration file loads but is not usable as a flying camera

`cameras_mocap.yaml` is the camera pose in the **lab mocap frame** (1.59 m high at a corner, looking almost horizontally). Gazebo does render a camera there (`data/mocap_waypoints.cameras.yaml`), but from that pose the markers on top of the drones are seen nearly edge-on: the EKF never got an estimate (`no estimate yet`), `/droneK/odom` stayed empty and the flight check stopped after 90 s without take-off. This is a property of the pose, not of the loader. Use the mocap file to compare the camera against the mocap plate in the lab (`make mocap_extrinsics`, `make mocap_compare`); for a sim flight use the roof camera files.

## 5. Problems found while preparing the runs

1. **`CAMERAS_FILE=` was ignored by the `*_check` targets** (the Makefile passed `cameras_file` only to `sim_aruco`). Found because the first ChArUco / mocap runs wrote the default camera into `cameras_sim.yaml`. Fixed in `src/magis_bringup/Makefile`; the runs in this folder were made after the fix and each `data/*.cameras.yaml` shows the file that was really used.
2. One run of `charuco_waypoints` failed before the fix because drone 3 never connected to the flight controller (infrastructure flake of the SITL start-up); it was run again.
3. The earlier realistic-camera formation check failed twice in a row (a drone lost at the picture edge, then an RMSE of 72.9 mm); that simulation method no longer exists, so these runs cannot show whether the problem would have returned.

## 6. Files

| file | content |
|---|---|
| `data/<run>.npz` | `gz_K`, `det_K`, `ekf_K`: rows (t, x, y, z, yaw) per drone |
| `data/<run>.summary.txt`, `.cameras.yaml` | evaluator report; the camera file used |
| `stats.csv`, `stats.json` | per run, drone, signal: count, rate, coverage, max gap, hover / moving RMSE, RMSE, p50, p95, max, per-axis RMSE, bias, yaw RMSE |
| `plots/<run>_xyz.png` | x, y, z over time: Gazebo vs detected vs EKF, per drone |
| `plots/<run>_error.png` | 3D and yaw error over time: detected vs EKF |
| `plots/<run>_xy_cdf.png` | XY trajectories and the error CDF |
| `plots/summary.png` | RMSE, p95 and yaw RMSE per run |
| `analyze.py` | `python3 analyze.py` rebuilds stats and plots from `data/` |
| `logs/` | console output of every run |

Re-run one: `make sim_aruco_check 4 RECORD=$PWD/evaluations/sim_runs_2026-11-22/data/<name>.npz [CAMERAS_FILE=...]`, then `python3 analyze.py`.
