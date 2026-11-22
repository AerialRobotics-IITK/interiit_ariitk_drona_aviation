# 8. Reference

## Make targets (camera related)

| target | does |
|---|---|
| `sim_aruco [N]` | Gazebo with roof camera, ideal picture; `CAMERAS_FILE=` = your calibration (ChArUco or mocap) |
| `sim_aruco_check [N]` | headless waypoint flight, PASS/FAIL against Gazebo truth (`RECORD=file.npz` records Gazebo / detected / EKF) |
| `sim_aruco_formation_check [N]` | headless formation flight |
| `aruco`, `aruco_calib`, `aruco_plot`, `aruco_zero`, `aruco_selftest`, `aruco_eval`, `aruco_extrinsics` | real camera pipeline and calibration |
| `mocap`, `mocap_record`, `mocap_extrinsics`, `mocap_compare` | lab mocap ground truth and accuracy |
| `build`, `stop`, `help`, `run CMD=...` | housekeeping |

Defaults introduced: `SPAWN ?= -0.08,0.23`.

## Files added

```
src/magis_aruco/config/cameras_sim_calibrated.yaml
src/magis_aruco/magis_aruco/formation_check.py
src/magis_aruco/test/{test_blur_tilt,test_formation_plan,test_robustness}.py
ekf_analysis/record_run.py
evaluations/sim_runs_2026-11-22/
documentation/
```

Console scripts added in `setup.py`: `aruco_formation_check`.

## Files modified

`ekf_core.py`, `ekf_node.py`, `detector_node.py`, `camera_node.py`, `flight_check.py`, `geometry.py` (earlier commit), `aruco_detect.launch.py`, `aruco_cameras.launch.py`, `sim.launch.py`, `c920_camera/model.sdf.xacro`, `aruco_sim_check.sh`, `Makefile`, `magis_mocap_udp/compare.py`, and the docs listed in [CHANGES_VS_REPO.md](CHANGES_VS_REPO.md).

## Limits and constants worth remembering

| item | value |
|---|---|
| flight height | ~1.0 m (`takeoff_z`), `drone_spacing` 0.4, `lateral_scale` 0.65, `z_scale` 0.5 |
| marker | 5 cm, 3x3 dict, ids 1-6 Hamming >= 3, ids 7-10 include distance 2 |
| closed-loop limit | 60 mm position RMSE |
| camera / controller watchdogs | 0.3 s each (`cam_timeout`, `odom_timeout`) |

## Gotchas

- Foxy `rclpy`: assigning `bytes` to `Image.data` costs ~120 ms per 1080p frame; assign an `array.array('B')`. Raw 2 MB frames are dropped by the UDP transport: publish JPEG.
- Tests: `make test` runs the `magis_control` and `magis_aruco` suites in the container (59 tests); on the host use `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest` and expect failures that need the ROS message packages.
- Don't commit `build/ install/ log/`. Stop `magis-*` containers after a scenario.
- Do not read the simulated `camera_info` from Gazebo for the rendered lens; use the camera file.
