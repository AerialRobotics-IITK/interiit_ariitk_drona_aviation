# 4. Camera model: intrinsics and extrinsics

The simulated camera is a Gazebo C920x (1920x1080, pinhole, no distortion) described by a camera file: per camera `intrinsics` (fx fy cx cy width height) and `position` + `R_wc` (extrinsics, ENU world). Gazebo renders exactly that camera and the detector / EKF are given the same file (see `03-simulation.md`).

## Where the numbers come from

| source | file | tools |
|---|---|---|
| default (calibrated room camera) | `src/magis_aruco/config/cameras_sim_calibrated.yaml` | lens fitted on the mocap recordings: fx 1415.72, cx 966.61, cy 509.88; roof pose of the ChArUco calibration, scaled by 1415.72/1360 because it was computed with the nominal lens (z 3.055 m, 6 deg off vertical) |
| ChArUco / chessboard | `calibration/output/cameras_calibrated.yaml` | `make aruco_calib` (intrinsics), `calibration/calibrate_environment.py`, `locate_roof_camera.py` (pose in ENU) |
| mocap | `calibration/output/cameras_mocap.yaml` | `make mocap_record`, `make mocap_extrinsics` (camera pose in the mocap frame), `make mocap_compare` (accuracy) |

Use one of the last two with `make sim_aruco CAMERAS_FILE=<file>`. Both methods are kept; see `calibration/SETUP.md` and `src/magis_mocap_udp/README.md`.

## Conventions

- Pixel centre = integer (OpenCV). Gazebo's SDF `<lens>` intrinsics use OpenCV + 0.5, which `sim.launch.py` applies.
- Gazebo renders a pinhole picture, so distortion is written as zero into the run's copy of the file.
- The camera looks 6 deg off vertical in the calibrated pose; exactly vertical is a Gazebo roll/pitch/yaw gimbal lock.
