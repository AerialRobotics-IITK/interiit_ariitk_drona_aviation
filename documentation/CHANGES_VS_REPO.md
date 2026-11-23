# Everything added or changed compared to the repository

Branch `feature/realistic-camera-sim`, written 2026-11-22. "The repository" = upstream `main` as pushed. Nothing below is pushed.

Two commits are local on the branch, and the rest is uncommitted in the working tree:

| state | what |
|---|---|
| commit `77bc9e8` | mocap ground-truth tools, EKF `estimate_tilt`, marker axes on the debug image |
| commit `88d131f` | EKF robustness: camera watchdog, `fy`, output covariance, clock jumps, `set_origin` guard |
| uncommitted | everything in sections 2-6 below (realistic camera simulation, EKF accuracy work, formation checks, docs) |

Task that drove the work: the simulation took its odometry from an ideal camera. Make it behave like the real ceiling camera (using the existing recordings), check that simulated and real errors are close, and fix the EKF on the way. There was no lab access, so everything was fitted on recordings that already existed.

## 1. Headline

| | before | now |
|---|---|---|
| simulation methods | one: Gazebo's ideal pinhole, nominal lens fx 1360.9, roof camera at (0,0,3) | one: `sim_aruco`, ideal picture, lens + pose from a camera file (default: the calibrated camera; or a ChArUco / mocap calibration) |
| lens in the simulation | nominal, 4 % too short | fitted on mocap recordings: fx 1415.7, principal point (966.6, 509.9); held-out reprojection 2.2 -> 1.0 px |
| camera pose | (0,0,3.0), 0.5 deg tilt | calibrated roof pose of the real room (z 3.05, 6 deg off vertical) |
| EKF on the real session (held out, mocap) | 3D median 38.4 mm, p95 192, tracked 92.6 % | 30.4 mm, p95 132, tracked 95.3 %, depth bias +23 -> +0.7 mm |
| EKF in the simulated real camera, fast motion | 168 mm, velocity error 0.20 m/s | 68 mm, 0.08 m/s |
| formation flights | none | `*_formation_check` targets (line -> circle -> rotated circle -> line) |

## 2. EKF (`src/magis_aruco/magis_aruco/ekf_core.py`, `ekf_node.py`)

Committed (`88d131f`):
1. **Frozen odometry fixed.** The filter clock only advanced with detections, so when the camera stopped, the last pose was re-published at 100 Hz forever and the controller's odometry timeout never fired. New `camera_timeout_s` (0.3 s) watchdog.
2. `fy` was ignored (a non-square `camera_info` gave 10.6 px error for fy +5 %). Now used.
3. Output covariance grows with the extrapolation horizon (9 -> 300 mm over 0.3 s).
4. Header stamp is the predicted time, not "now".
5. A stamp > 1 s behind the filter (sim reset, camera restart) resets the filter instead of dropping frames forever.
6. `set_origin` refuses while the drone moves.
7. Test: `test_robustness.py`.

Uncommitted:
8. **Blur correction** (`blur_edge_gain`, `blur_edge_onset`, `blur_exposure_s`): corners are grown by the edge loss the marker's image speed is expected to cause (1.5 px per px of blur beyond 0.2 px, measured on the real camera). Default 1.5 in real mode, 0 in plain sim.
9. **Level prior** (`tilt_prior_deg` 8, `tilt_prior_rest_deg` 2, `tilt_tau` 1 s): roll/pitch revert to level (Ornstein-Uhlenbeck) instead of free random walks, which a 25-35 px marker cannot pin down. Default 8 in real mode, 0 (free) in plain sim and for hand-held plates.
10. **Re-init guard** (`reinit_jump_m` 0.4, `reinit_jump_window` 3 s, `reinit_jump_confirm` 30): a re-initialisation from one detection is refused if it is farther from the last good estimate than the drone could have flown, unless 30 consecutive attempts agree. Neutral on available data; its benefit is not demonstrated.
11. Test: `test_blur_tilt.py`.

## 3. Camera simulation: ideal camera from a calibration file

The realistic-camera simulation (degrade node, `camera_error_c920.yaml`, `aruco_room_real.world`, `sim_aruco_real*`, `CAM_PROFILE`) was removed. What is left is one ideal camera:

| file | role |
|---|---|
| `src/magis_aruco/config/cameras_sim_calibrated.yaml` | default sim camera: fitted lens (fx 1415.72) + calibrated roof pose; replace with a ChArUco (`cameras_calibrated.yaml`) or mocap (`cameras_mocap.yaml`) calibration via `CAMERAS_FILE=` |
| `src/magis_gazebo/models/c920_camera/model.sdf.xacro` | new args `lens`, `fx`, `cx`, `cy`, `noise`, `topic`: Gazebo renders the lens of the camera file |
| `src/magis_bringup/launch/sim.launch.py` | `cameras_file` gives intrinsics + pose to Gazebo AND to the detector / EKF (`cameras_sim.yaml`); new arg `cam_timeout` |
| `src/magis_bringup/Makefile` | `sim_aruco`, `sim_aruco_check`, `sim_aruco_formation_check` (all pass `CAMERAS_FILE` to the launch), `RECORD=`, `SPAWN` default changed `0,0` -> `-0.08,0.23` |
| `src/magis_aruco/launch/aruco_detect.launch.py` | new args `tilt_prior_deg`, `blur_edge_gain`, `camera_timeout_s`, `compressed`, `use_camera_info`, `info_shift_px`, `readout_s` |

## 4. Analysis tools (`ekf_analysis/`)

| tool | does |
|---|---|
| `record_run.py` | records Gazebo truth, detections (`odom_in`) and EKF (`odom_filtered`) of a run (`RECORD=file.npz` on the checks) |

Results: `evaluations/sim_runs_2026-11-22/` (`REPORT.md`, `analyze.py`, data, plots).

Documentation added: `documentation/09-ros-architecture.md` (nodes, topics, services, what runs when, simulation and real).

## 5. Checks, controller usage and small fixes

- `src/magis_aruco/magis_aruco/formation_check.py` (executable `aruco_formation_check`): headless formation flight with an occlusion-aware slot planner (tries every drone-to-slot assignment, simulates the straight paths, keeps the largest horizontal clearance). Test: `test_formation_plan.py`.
- `flight_check.py`: new `center_x` / `center_y` parameters; pattern is centred on what the tilted camera sees; the helper builds the EKF config as the real run does.
- `aruco_sim_check.sh`: `CONTROL_ARGS`, `PATTERN=formation`, centre passing; prints the whole evaluation summary (`tail -n 20` hid the first drones of a swarm); marker dictionary is now passed.
- `camera_node.py`, `detector_node.py`: `Image.data` assigned as `array.array('B')` (120 ms -> 1 ms per frame in Foxy's rclpy).
- `aruco_cameras.launch.py`: real-camera `latency_s` default 0.100 -> 0.040 (the camera stamps are 60 ms early).
- `src/magis_mocap_udp/magis_mocap_udp/compare.py`: lab analysis configuration.

## 6. Existing docs edited in place (kept, not replaced)

`CLAUDE.md`, `README.md`, `ekf_analysis/README.md`, `evaluations/README.md`, `src/magis_aruco/README.md`, `src/magis_aruco/docs/EKF.md` each gained a short section on the two simulation methods / the new EKF options. The `documentation/` folder is additional and replaces none of them.

## 7. Untracked files that are not part of this work

Left alone on purpose: `lab_check_report.txt`, `ros1_udp_sender.py`, `ros2_udp_receiver.py`, `rishabh_ros1_udp_sender.py`, `rishabh_inter_iit.launch` (lab mocap-over-UDP helpers in the repo root).

## 8. Tests

38 tests in `magis_aruco` and 7 in `magis_mocap_udp` passed when last run (run `pytest` directly, not `make test`). The closed-loop `make` targets were exercised in Docker on a 12-core machine at load 11-22, simulation at 0.4-0.9 real time.
