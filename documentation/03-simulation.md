# 3. Simulation: two methods, one calibrated camera

Both methods render the **calibrated** camera (fitted lens, calibrated roof pose). They differ in what happens after Gazebo renders the picture.

| | `make sim_aruco` (`CAM_PROFILE=ideal`) | `make sim_aruco_real` (`real_calibrated`) | `real_uncalibrated` |
|---|---|---|---|
| picture to the detector | Gazebo's sharp, noise-free image | through the degrade node: blur, softness, noise, JPEG, 6 % dropped frames, 40 ms latency | same |
| what detector/EKF are told | the exact lens and pose | a calibration's lens (fx 1412.2) and pose (small injected error) | the nominal lens (fx 1360.9) and the calibration output's nominal-lens pose |
| detector / EKF config | sim defaults | real-mode: adaptive Q, tilt states + 8 deg level prior, blur correction, corner jitter, `r_px_x` 1.5 | same |
| world | `aruco_room` | `aruco_room_real` | same |
| controller speed | defaults | 0.25 m/s, 0.6 m/s^2 | same |
| purpose | regression, controller work | how the real system will behave | cost of skipping lens calibration |

## Truth vs belief

`sim.launch.py` writes two camera files into the run directory:
- `cameras_truth.yaml`: what Gazebo renders;
- `cameras_sim.yaml`: what the detector and EKF are told.

In the ideal method they are identical. The degrade node uses the ground truth for one thing only: the image velocity of each marker, to blur it correctly. Gazebo's own `camera_info` has the wrong principal point for a rendered lens, so it is not used; the degrade node (or the file) supplies K.

## Options

Make variables: `N`, `MARKER_CM`, `MARKER_DICT`, `ODOM=aruco|gazebo`, `GUI=false`, `SPAWN=x,y`, `CAMERAS_FILE=` (overrides the roof pose only), `CAM_PROFILE`, `CAM_FPS`, `CONTROL_ARGS`, `ARGS`.

Launch arguments of `sim.launch.py` (pass through `ARGS=`):

| argument | meaning |
|---|---|
| `cam_profile` | `ideal`, `real_calibrated`, `real_uncalibrated` |
| `cam_timeout` | EKF camera watchdog [s] (default 0.3) |
| `cam_latency_s`, `cam_drop` | override latency / frame-drop probability of the real profiles |
| `ekf_adaptive_q`, `ekf_tilt`, `ekf_tilt_prior`, `ekf_blur_gain` | override the real-mode EKF settings (defaults true, true, 8 deg, 1.5) |
| `aruco_eval` | compare `odom_in` with Gazebo truth (default true) |
| `corner_grow_px`, `r_px_x`, `inject_sigma_px`, `corner_bias` | detector / EKF noise knobs (profile values when blank) |

## Spawn and pattern centre

The calibrated roof camera looks 6 deg off vertical and its principal point is 30 px high, so `SPAWN` defaults to `-0.08,0.23` (the middle of its view at 1 m); the check's pattern is centred there (`center_x`, `center_y`). Safe flight area roughly x in [-1.4, 1.2], y in [-0.4, 1.0].

## Formation checks

Take-off to one altitude layer per drone, then line (x) -> circle -> circle rotated 45 deg -> line (y) -> line (x); each shape held 9 s (14 s with the slow real-camera controller). Pass limits: formation RMS 12 cm, shape error 10 cm, camera-odometry RMS 8 cm, minimum 3D separation 12 cm. The planner picks the drone-to-slot assignment with the largest horizontal clearance, because a drone above another hides its marker from the roof camera.
