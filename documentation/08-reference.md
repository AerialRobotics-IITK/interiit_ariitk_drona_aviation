# 8. Reference

## Make targets (camera related)

| target | does |
|---|---|
| `sim_aruco [N]` | Gazebo with roof camera, ideal picture (`CAM_PROFILE=ideal`) |
| `sim_aruco_real [N]` | real-camera picture (`CAM_PROFILE=real_calibrated`) |
| `sim_aruco_check [N]`, `sim_aruco_real_check [N]` | headless waypoint flight, PASS/FAIL against Gazebo truth |
| `sim_aruco_formation_check [N]`, `sim_aruco_real_formation_check [N]` | headless formation flight |
| `aruco`, `aruco_calib`, `aruco_plot`, `aruco_zero`, `aruco_selftest`, `aruco_eval`, `aruco_extrinsics` | real camera pipeline and calibration |
| `mocap`, `mocap_record`, `mocap_extrinsics`, `mocap_compare` | lab mocap ground truth and accuracy |
| `build`, `stop`, `help`, `run CMD=...` | housekeeping |

Defaults introduced: `CAM_PROFILE ?= real_calibrated` (forced to `ideal` for the non-`real` targets), `SPAWN ?= -0.08,0.23`, `CONTROL_ARGS` slow for real profiles, `ARUCO_WORLD` follows the profile.

## Files added

```
src/magis_aruco/config/camera_error_c920.yaml
src/magis_aruco/magis_aruco/{camera_realism,camera_degrade_node,formation_check}.py
src/magis_aruco/test/{test_blur_tilt,test_formation_plan,test_robustness}.py
src/magis_gazebo/worlds/aruco_room_real.world
ekf_analysis/{fit_camera_model,calibrate_realism,record_sim,analyze_sim_run}.py
evaluations/realism/{REPORT.md,sim_vs_real.md,lens_fit.json,calibration.json,real_reference.json}
documentation/
```

Console scripts added in `setup.py`: `aruco_camera_degrade_node`, `aruco_formation_check`.

## Files modified

`ekf_core.py`, `ekf_node.py`, `detector_node.py`, `camera_node.py`, `flight_check.py`, `geometry.py` (earlier commit), `aruco_detect.launch.py`, `aruco_cameras.launch.py`, `sim.launch.py`, `c920_camera/model.sdf.xacro`, `aruco_sim_check.sh`, `Makefile`, `magis_mocap_udp/compare.py`, and the docs listed in [CHANGES_VS_REPO.md](CHANGES_VS_REPO.md).

## Limits and constants worth remembering

| item | value |
|---|---|
| flight height | ~1.0 m (`takeoff_z`), `drone_spacing` 0.4, `lateral_scale` 0.65, `z_scale` 0.5 |
| marker | 5 cm, 3x3 dict, ids 1-6 Hamming >= 3, ids 7-10 include distance 2 |
| closed-loop limit | 60 mm position RMSE |
| real-camera speed | <= 0.25-0.3 m/s (`max_vel_xy:=0.25 max_accel_xy:=0.6`) |
| camera / controller watchdogs | 0.3 s each (`cam_timeout`, `odom_timeout`) |

## Gotchas

- Foxy `rclpy`: assigning `bytes` to `Image.data` costs ~120 ms per 1080p frame; assign an `array.array('B')`. Raw 2 MB frames are dropped by the UDP transport: publish JPEG.
- The CLI tests: run `pytest` directly; `make test` is not the right entry point.
- Don't commit `build/ install/ log/`. Stop `magis-*` containers after a scenario.
- Do not read the simulated `camera_info` from Gazebo for the rendered lens; use the degrade node's or the file.
