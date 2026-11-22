# 3. Simulation: one ideal camera, your calibration

`make sim_aruco` uses ONE ideal camera: Gazebo renders the lens (intrinsics) and pose (extrinsics) of a camera file, passes its sharp picture to the detector, and the detector / EKF are told the same file. There is no blur, noise or latency model.

## Camera file (intrinsics + extrinsics)

| `CAMERAS_FILE=` | comes from |
|---|---|
| (default) `magis_aruco/config/cameras_sim_calibrated.yaml` | fitted C920x lens (fx 1415.72, cx 966.61, cy 509.88) and the calibrated roof pose of the real room |
| `calibration/output/cameras_calibrated.yaml` | ChArUco: `make aruco_calib` (chessboard intrinsics) + `calibration/calibrate_environment.py` / `locate_roof_camera.py` (pose in ENU) |
| `calibration/output/cameras_mocap.yaml` | mocap: `make mocap_extrinsics` (camera pose in the mocap frame) |

Both calibration outputs hold, per camera, `position`, `R_wc` and `intrinsics` (fx fy cx cy width height); that is all the sim needs. The mocap file is in the mocap frame, so the drones' world must match it. Gazebo renders a pinhole image, so the distortion is set to zero in the run's copy.

`sim.launch.py` writes the resolved file to `~/.magis/sitl/cameras_sim.yaml`; Gazebo's rendering and the detector / EKF both use it. Gazebo's own `camera_info` has the wrong principal point for a rendered lens, so it is not used.

## Options

Make variables: `N`, `MARKER_CM`, `MARKER_DICT`, `ODOM=aruco|gazebo`, `GUI=false`, `SPAWN=x,y`, `CAMERAS_FILE=`, `CAM_FPS`, `CONTROL_ARGS`, `ARGS`, `RECORD=file.npz` (checks only: record Gazebo / detections / EKF, `ekf_analysis/record_run.py`).

Launch arguments of `sim.launch.py` (pass through `ARGS=`):

| argument | meaning |
|---|---|
| `cameras_file` | camera file with intrinsics + pose (see above) |
| `cam_timeout` | EKF camera watchdog [s] (default 0.3) |
| `aruco_eval` | compare `odom_in` with Gazebo truth (default true) |
| `corner_grow_px`, `r_px_x`, `inject_sigma_px`, `corner_bias` | detector / EKF noise knobs (sim defaults when blank) |

## Spawn and pattern centre

The calibrated roof camera looks 6 deg off vertical and its principal point is 30 px high, so `SPAWN` defaults to `-0.08,0.23` (the middle of its view at 1 m); the check's pattern is centred there (`center_x`, `center_y`). Safe flight area roughly x in [-1.4, 1.2], y in [-0.4, 1.0].

## Formation checks

Take-off to one altitude layer per drone, then line (x) -> circle -> circle rotated 45 deg -> line (y) -> line (x); each shape held 9 s. Pass limits: formation RMS 12 cm, shape error 10 cm, camera-odometry RMS 8 cm, minimum 3D separation 12 cm. The planner picks the drone-to-slot assignment with the largest horizontal clearance, because a drone above another hides its marker from the roof camera.
