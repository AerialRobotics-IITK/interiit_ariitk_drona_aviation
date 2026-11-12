# magis_aruco: drone odometry from ONE camera

One camera (a Gazebo camera in simulation, an external Logitech C920 on the real room), laid flat on the roof centre of the 3 x 3 x 3 m room and
looking straight down, sees an ArUco marker (custom 3x3 dictionary, 40-60 mm) on top of each Pluto. From the marker the package produces two odometry streams:
a **raw** per-frame pose and an **EKF-filtered** pose. `magis_mocap source:=odom` turns the filtered one into the `/droneK/odom` that
`magis_control` and everything else already use. Nothing downstream changes.

Results and graphs: [`evaluations/`](../../evaluations/README.md); this page is how to run it.

## Contents

1. [Overview and topics](#1-overview-and-topics)
2. [Commands](#2-commands)
3. [Simulation with cameras](#3-simulation-with-cameras)
4. [Real drones](#4-real-drones)
5. [Camera set-up (once)](#5-camera-set-up-once)
6. [Recording data (rosbag)](#6-recording-data-rosbag)
7. [Nodes](#7-nodes)
8. [How the EKF works (theory)](#8-how-the-ekf-works-theory)
9. [How to tune it](#9-how-to-tune-it)
10. [Noise: what it is and what was done](#10-noise-what-it-is-and-what-was-done)
11. [Things to know](#11-things-to-know)

## 1. Overview and topics

```
 camera_node (real)  ──► /camK/image_raw/compressed ─┐
 Gazebo camera (sim) ──► /camK/image_raw ────────────┴─► detector_node ─► /camK/markers ─► ekf_node ─┬─► /droneK/odom_in        (RAW)
                                                                                                     └─► /droneK/odom_filtered  (EKF)
 /droneK/odom ◄── magis_mocap (source odom) ◄─────────────────────────────────────────────────────────────┘
                                                      eval_node (sim) compares odom_filtered with /droneK/gz/odom
```

| Topic | Type | What |
|---|---|---|
| `/droneK/odom_in` | `nav_msgs/Odometry` | **Raw**: single-frame PnP pose of the marker (x, y, z, yaw), no filtering, no gating, one message per detection (stamped at the exposure), with the PnP covariance. Noisy, no velocity |
| `/droneK/odom_filtered` | `nav_msgs/Odometry` | **Filtered**: EKF output, with velocity, gated (published only while tracking) and predicted forward to "now", 100 Hz |
| `/droneK/odom` | `nav_msgs/Odometry` | what the controllers use: `odom_filtered` re-framed by `magis_mocap` (plus `/droneK/pose`, TF) |
| `/camK/markers` | `MarkerDetections` | detected corner pixels (input of the EKF) |
| `/droneK/aruco_ekf/diag` | `DiagnosticArray` | tracking, updates, rejected, NIS, ... |
| `/droneK/gz/odom` (sim) | `nav_msgs/Odometry` | Gazebo ground truth |

Both odometry streams are in the same ENU world frame, so they compare directly (`ros2 topic echo /drone1/odom_in` next to `/drone1/odom_filtered`).
The EKF is tightly coupled (it uses the corner pixels, not the raw pose), see [section 8](#8-how-the-ekf-works-theory).

## 2. Commands

| What | Command |
|---|---|
| Simulation, **no cameras** (as always) | `make sim 4` |
| Simulation **with cameras**, drones fly on the camera odometry | `make sim_aruco 2` |
| Same, the drones fly on Gazebo truth and the cameras only run in shadow | `make sim_aruco 2 ODOM=gazebo` |
| Scripted headless check against Gazebo, prints PASS / FAIL | `make sim_aruco_check 2` |
| Real software path without any hardware (fake cameras), PASS / FAIL | `make aruco_selftest` |
| Real drones, **starts the camera** (if `CAM1` exists) | `make real FCU=tcp://192.168.1.101:23` |
| Real camera, **ArUco detection + EKF** (starts the camera too) | `make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40` |
| **Live plot** of `/droneK/odom_filtered` (map, x y z yaw, jitter in mm) | `make aruco_plot` (`DRONES=1,2`), or `make aruco ... PLOT=true` |
| Lens (checkerboard) | `make aruco_calib CAM1=/dev/video0` |
| Room height + camera pose (A1 ChArUco board on the floor) | `python3 -I calibration/locate_roof_camera.py` ([`calibration/SETUP.md`](../../calibration/SETUP.md)) |
| Camera pose refined from floor reference markers (optional) | `make aruco_extrinsics REFS=refs.yaml` |
| Unit tests | `make test` |
| Record a rosbag (raw + filtered odometry, markers, images) | `make run CMD="ros2 bag record ..."`, see [section 6](#6-recording-data-rosbag) |

Variables: `MARKER_CM` (5), `MARKER_MM` (per-drone sizes, `make aruco`), `MARKER_DICT` (`3x3`), `CAM_FPS` (30), `ODOM` (aruco | gazebo),
`SPAWN` (`0,0`, centre of the take-off grid), `CAM1` (`/dev/cam1`; the device of the one camera), `CAM_W` / `CAM_H` (1920 x 1080), `CAMERA` (`make aruco`:
start the camera node, default true), `CAMERAS` (`make real`: `auto` | `true` | `false`), `MOCAP_SOURCE`, `GUI=false`.

## 3. Simulation with cameras

### `make sim_aruco N`

Starts everything of `make sim` plus, in the 3 x 3 x 3 m `aruco_room` world (origin = centre of the
floor, x east along the long image side, y north, z up; no walls, the yellow floor outline is a visual-only boundary: keep the drones inside):

* **one** `c920_camera` model, 1920 x 1080 @ 30 Hz, 70.4° HFOV, **laid flat on the roof at (0, 0, 3) m looking straight down** (0.5° tilt: exactly
  vertical is a Gazebo rpy gimbal lock), long image axis along x. The simulated camera uses the **real camera file** [`config/cameras_real.yaml`](config/cameras_real.yaml) (pose; lens = its nominal block), or another file with
  `make sim_aruco CAMERAS_FILE=calibration/output/cameras_calibrated.yaml` (its calibrated pose is flown in Gazebo too);
* a marker plate (id = drone number) on top of every drone;
* one `aruco_detector_node`, one `aruco_ekf_node`, and `aruco_eval_node`.

With `ODOM=aruco` (default) `/droneK/odom` comes from the camera, so `take_off`, `cmd_pos` and
`magis_control` fly on camera odometry exactly as they will on the real drones. The camera sees x ±0.70 h and y ±0.40 h at a height h below it,
so **fly at about 1 m and stay within the footprint**. At 1080p a 5 cm marker is ~22 px on the floor start (3 m). (At 720p it is only ~15 px and needs `MARKER_CM=6`.)

**How you see that it works.** `aruco_eval_node` prints every 10 s, and a summary when you stop
with Ctrl-C:

```
drone1: 6143 estimates in flight, availability 99 %, position RMSE 21.2 mm (x 6.1 y 6.8 z 19.1), p95 41.2 mm, ...
   on the ground: tracked 100 %, RMSE 10.7 mm, bias (0.2, 2.7, 6.8)
   hovering: tracked 98 %, RMSE 14.1 mm, bias (-2.1, 5.9, -7.4)
   moving: tracked 100 %, RMSE 35.9 mm, bias (-1.3, 4.4, -8.7)
```

The estimates are split by what the drone does (Gazebo speed): **on the ground** (stationary at take-off),
**hovering** (< 5 cm/s) and **moving** (> 15 cm/s). At the end it also writes a graph per drone
(`~/.magis/aruco_eval/droneK_<time>.png`): positions, 3-D error, yaw error and speed over time, the three
phases shaded, and red where there was no estimate.

It interpolates Gazebo's ground-truth pose (`/droneK/gz/odom`) at the time stamp of each estimate
(`/droneK/odom_filtered`). Only samples above 0.3 m count. The CSV and a plot are written to
`~/.magis/aruco_eval/`. Check it live too: `ros2 topic echo /drone1/odom_filtered` next to
`/drone1/gz/odom`, `rqt_image_view` on `/cam1/debug/compressed` (detections drawn), diagnostics on
`/drone1/aruco_ekf/diag`.

### `make sim_aruco_check [N]`: the automatic version

Headless. Starts the simulation, the controllers and the evaluation, flies the N drones through arm,
take-off, nine waypoints in the room and landing, then prints the comparison and `PASS` / `FAIL`
(exit code 0 / 1). Limits (parameters of `aruco_eval_node`): position RMSE ≤ 60 mm, yaw RMSE ≤ 5°,
availability ≥ 50 %, at least 200 estimates. It needs a display for Gazebo's camera rendering, like
`make sim`. Takes about 1.5 minutes.

Results of this check (one roof camera, `ODOM=aruco`, 4 drones, against Gazebo's pose): a 1080p camera with 5 cm markers: ~10 mm, 0.15° yaw; for reference 720p with 6 cm markers: 100 % tracked,
11-22 mm (drone 4 is never detected with 5 cm markers at 720p). More in
[`evaluations/`](../../evaluations/README.md).

## 4. Real drones

### `make real` and `make aruco`

```bash
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 CAMERAS=false   # terminal 1: the drones (camera started by make aruco)
make aruco 2 CAM1=/dev/video0 MARKER_MM=60,50                      # terminal 2: camera + detection + EKF for drones 1..2
# drone K <-> marker id K with its own printed size [mm]; CAMERA=false if `make real` already runs the camera node:
make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40
```

* **`make real` can start the camera.** With `CAMERAS=auto` (default) it passes `CAM1` into the container and starts one `aruco_camera_node`
  when the device exists (`CAMERAS=false` to leave it out, `CAMERAS=true` to insist). Only one process can own the camera: either `make real` or
  `make aruco` starts it (`CAMERA=false`). When the camera runs, the drones' `/droneK/odom` is read from `/droneK/odom_filtered`; with a mocap system
  also attached use `MOCAP_SOURCE=pose`.
* **`make aruco N` uses the room calibration**: if `calibration/output/cameras_calibrated.yaml` exists it is the cameras file (position = roof height,
  full rotation, intrinsics) and its `corner_grow_px` is used; the first line printed names the file (`CAMERAS_FILE=` overrides). `MARKER_MM=60,50,40` sets one
  printed size per drone (EKF parameter `marker_sizes`, launch arg `marker_sizes:=0.06,0.05,0.04`); `MARKER_DICT=3x3` (default) selects the custom 3x3 dictionary. It also starts
  the camera node on `CAM1` (1920x1080, `CAM_W`/`CAM_H`) unless `CAMERA=false`.
* **`make aruco N` runs the detection**: the detector (`/cam1/markers`) and the EKF
  (raw `/droneK/odom_in`, filtered `/droneK/odom_filtered`), drones 1..N. Marker id *K* is `droneK`.
* **Watch it live: `make aruco_plot`** (plots the filtered odometry) (second terminal, same `ROS_DOMAIN_ID`; `DRONES=1,2,3`; `make aruco ... PLOT=true` opens it too). The window shows a top-down map of the
  3 x 3 m room with the camera's footprint and the last 10 s of each drone, x / y / z / yaw over the last 30 s, and a text panel: TRACKING / NOT TRACKING, position, speed, the EKF's 1-sigma
  and the **JITTER**: the noise of x, y, z (mm) and yaw (deg) over the last 2 s *after removing the real motion* (a marker lying still should read a few mm in x, y and
  roughly 2-4 times that in z). That number is what to compare when you change something (lighting, marker, parameters). Keys: SPACE pause, `c` clear.
  Parameters: `ARGS`-style `PLOT_ARGS="-p window_s:=60.0 -p csv:=/home/magis/.magis/aruco_eval/odom.csv"` (`csv` writes every sample, `png` saves the figure).
* Nothing is published on `odom_filtered` while a drone is not tracked; `magis_control`'s `odom_timeout`
  then takes over, as designed.

## 5. Camera set-up (once)

The full step-by-step with the boards: [`calibration/SETUP.md`](../../calibration/SETUP.md). Summary:

1. *Mount and name.* Laid flat on the roof centre, lens down, long image side along x. Find the device with `python3 -I calibration/check_cameras.py`
   (an external Logitech; never the laptop webcam) and pass `CAM1=/dev/video0`, or install [`udev/99-c920.rules`](udev/99-c920.rules) for `/dev/cam1`.
   `sudo apt install v4l-utils` (focus / exposure control).
2. *Lens*, focus locked at 0, 1920 x 1080: `make aruco_calib CAM1=/dev/video0` (checkerboard 10 x 7 squares, 25 mm, `calibration/boards/`). The result goes to
   `~/.magis/cameras/cam1_c920.yaml` (reprojection error <= 0.5 px). Without it the nominal C920x (fx = 1360 px) is used.
3. *Room height and pose*: `python3 -I calibration/locate_roof_camera.py --square-mm <measured>` with the **A1 ChArUco board** flat on the floor at the room centre
   (a second placement on a table tightens tilt). It reports the roof height and writes `calibration/output/cameras_calibrated.yaml`, which `make aruco` uses
   automatically (else the nominal [`config/cameras_real.yaml`](config/cameras_real.yaml): (0, 0, 3.0)).
4. *Markers*: custom 3x3 dictionary, drone K = id K, 40-60 mm; **measure the black border with calipers** and pass the sizes per drone
   `MARKER_MM=60,50,40` (or `MARKER_CM=5` for all). A 1 % size error is a 1 % height error. A 40 mm marker is ~18 px on the floor at 1080p: the detector needs >= ~16 px.
5. *Refine the pose (optional)*: four 15 cm reference markers (ids 40..43) flat on the floor at surveyed points, a copy of
   [`config/references_example.yaml`](config/references_example.yaml), `make aruco ARGS="roi_tracking:=false"`, then `make aruco_extrinsics REFS=your.yaml`
   (writes `~/.magis/cameras/cameras_refined.yaml`; use it with `CAMERAS_FILE=...`).
6. *Camera controls* (focus, manual exposure 5 ms, gain, 50 Hz power line, ...) are applied and read back
   by `aruco_camera_node` at start-up. If the driver does not accept one it refuses to start; tune the
   values with the launch arguments `exposure`, `gain`, `focus` (`ARGS="exposure:=30"`) or run with
   `strict:=false`. Use flicker-free lighting (500+ lux) and a matte marker.

Run `make aruco_selftest` first on a new machine: it checks the whole real code path (JPEG decode,
detection, EKF, odom) with rendered frames and needs no hardware.

## 6. Recording data (rosbag)

Everything runs in Docker, so record inside a container with `make run`. Bags go to `~/.magis/aruco_eval/bags/` on the host (that folder is mounted into the container
as `/home/magis/.magis/aruco_eval`). Use the same `ROS_DOMAIN_ID` as the run you want to record. Stop a recording with Ctrl-C. (ROS 2 Foxy: `ros2 bag record -o <name>` writes a folder with
a `.db3` file and `metadata.yaml`.)

```bash
B=/home/magis/.magis/aruco_eval/bags        # inside the container

# 1) raw vs filtered odometry (+ detections, diagnostics): small, enough to compare and to re-tune the EKF offline
make run CMD="mkdir -p $B && ros2 bag record -o $B/odom_run1 \
  /drone1/odom_in /drone1/odom_filtered /drone1/odom /cam1/markers /cam1/camera_info /drone1/aruco_ekf/diag"

# 2) simulation: add Gazebo ground truth for an error analysis
make run CMD="ros2 bag record -o $B/sim_run1 \
  /drone1/odom_in /drone1/odom_filtered /drone1/gz/odom /cam1/markers /cam1/camera_info /drone1/aruco_ekf/diag /clock"

# 3) several drones: a regex instead of a topic list
make run CMD="ros2 bag record -o $B/all_run1 -e '/drone[0-9]+/(odom_in|odom_filtered|odom|aruco_ekf/diag)' /cam1/markers /cam1/camera_info"

# 4) real camera: also the compressed images (large: ~ 1 to 3 MB/s at 1080p MJPEG), to re-run the detector too
make run CMD="ros2 bag record -o $B/real_run1 \
  /cam1/image_raw/compressed /cam1/camera_info /cam1/markers /drone1/odom_in /drone1/odom_filtered"

# 5) everything (-a records all topics: large, includes Gazebo)
make run CMD="ros2 bag record -a -o $B/everything_run1"
```

Inspect and replay:

```bash
make run CMD="ros2 bag info $B/odom_run1"
make run CMD="ros2 bag play $B/odom_run1"                 # republish the recording
make run CMD="ros2 bag play $B/odom_run1 --clock"        # also publish /clock (needed when recorded in sim; run consumers with use_sim_time:=true)
make run CMD="ros2 bag play $B/real_run1 --topics /cam1/image_raw/compressed /cam1/camera_info"   # feed the detector + EKF again (stop the live camera first)
```

Notes:
* Record `/cam1/markers` (corner pixels) with the odometry: with it the EKF can be re-run offline with other `EkfConfig` values ([section 9](#9-how-to-tune-it)); raw `odom_in` alone cannot.
* To compare raw and filtered on a **still marker**, record 30 s and compare the standard deviation of x, y, z of the two topics; on a **moving** one compare the lag.
* In the sim, `odom_in` and `odom_filtered` are stamped with simulation time: record `/clock` as well and play with `--clock`.
* Do not leave bags in the repo (`~/.magis/aruco_eval/bags/` is outside it).

## 7. Nodes

| Node | Does |
|---|---|
| `aruco_camera_node` (real) | V4L2 capture, MJPEG 1080p30, UVC controls; publishes `/camK/image_raw/compressed` (the camera's own JPEG), `/camK/camera_info`, stamps each frame at its estimated mid-exposure (`latency_s`, default 0.1). `publish_raw:=true` also publishes `/camK/image_raw` (calibration) |
| `aruco_detector_node` | image → `/camK/markers` (`MarkerDetections`): sub-pixel corners, undistorted with the calibration, stamped at the marker's rolling-shutter row. Reads Gazebo's raw image (sim) or the compressed one (real). ROI tracking (full frame every 10th). `/camK/debug/compressed` shows the detections. Sim options: `inject_latency_s`, `inject_sigma_px` |
| `aruco_ekf_node` | the TIGHT+X EKF of the report, one per drone: corner pixels of the camera, online camera rotation correction, tilt from acceleration. Output gated (publishes only while tracking) and predicted forward to "now". raw `/droneK/odom_in`, filtered `/droneK/odom_filtered`, `/droneK/aruco_ekf/diag`, static TF `world → camK_optical` |
| `aruco_eval_node` (sim) | compares `/droneK/odom_filtered` with `/droneK/gz/odom` |
| `aruco_flight_check` (sim) | arm, take off, waypoints, land, for `make sim_aruco_check` |
| `aruco_fake_cameras` | renders a marker through the camera models and publishes JPEG frames + truth (`make aruco_selftest`) |
| `aruco_extrinsics` | camera poses from the floor reference markers |

Launch files: `aruco_detect.launch.py` (detectors + EKF, `mode:=sim|real`), `aruco_cameras.launch.py`
(the real camera). Parameters: `config/ekf.yaml`, `config/detector.yaml`, `config/cameras_*.yaml`.

Python modules without ROS (`detection.py`, `ekf_core.py`, `geometry.py`, `synthetic.py`) are tested on
their own (`make test`).

## 8. How the EKF works (theory)

One `Ekf` object per drone (`ekf_core.py`, no ROS; `ekf_node.py` only wires topics to it). Marker id K feeds filter K.

### 1. The measurement: eight corner pixels
The detector gives the 4 marker corners as (u, v) on the undistorted pinhole image (`K` from `camera_info`), so one frame is an 8-vector `z`. The filter is
**tightly coupled**: it does not run PnP per frame and filter the result, it predicts the 8 pixels from the state and corrects the state with the pixel error
(innovation `y = z - h(x)`). Reasons: the pixel noise is simple (about the same on every corner), a half-hidden or blurred marker still contributes, and the
covariance of the pose comes out right by construction instead of being guessed after PnP. PnP (`pnp_world`, IPPE_SQUARE, the solution whose marker normal is closest to world-up)
is used only to *initialise* the state.

`h(x)`: the marker corners in the body frame (`marker_corners_body`: a square of side `marker_size`, `marker_dz` above `base_link`) are rotated by the drone attitude
`R_wb`, moved to the drone position `p`, transformed into the camera frame with the camera pose `(R_wc, c)` and projected, `u = fx * Xc / Zc + cx`. The Jacobian `H` is
taken numerically (`numerical_jac`, central differences), so changing the model never needs hand-derived derivatives.

### 2. The state (11 numbers per drone)
`x = [p (3), v (3), a (3), yaw, yaw_rate]` in the world (ENU) frame, plus one 3-vector of camera-rotation correction per camera (frozen with one camera, see below).
* **Roll / pitch are not states.** A quadrotor is differentially flat: the body z axis points along `a + g`, so `R_wb = attitude_from_acc(a, yaw)`. The acceleration state therefore
  gives the tilt for free, which matters because the marker sits `marker_dz` = 32 mm above the body origin (a 10 deg tilt moves the marker 5 mm sideways).
* **Yaw** is the rotation of the marker about z, which a camera looking straight down sees directly (0.15 deg in simulation).
* Heights come from the **apparent size** of the marker; x and y from where it is. This is the root of the noise structure: lateral position is read from pixel *position*
  (1 px is about 2 mm at 1 m), depth from pixel *size* (a 0.5 px size error on a 26 px marker is about 2 % of the range, tens of mm). Expect z to be 5 to 10 times noisier than x, y.

### 3. Prediction: a constant-jerk model
`p' = p + v dt + a dt^2/2`, `v' = v + a dt`, `a' = a` (acceleration is a random walk driven by white **jerk** of strength `sigma_jerk`, [m/s^3]); yaw likewise with
`sigma_angacc` [rad/s^2]. `Q` is the exact discretisation of that continuous noise (the `qj` matrix in `predict`). The covariance is propagated `P' = F P F^T + Q`.
`sigma_jerk` is **the** tuning knob of the filter: it says how fast the drone may change its acceleration, i.e. how much the filter trusts "the next frame is where the model says"
versus "the next frame is where the pixels say".
* **Coasting.** If no update was accepted for `coast_time` (0.3 s), `v`, `a` and yaw rate decay with `coast_tau` (0.7 s) instead of extrapolating out of the room, and after `coast_time`
  the filter stops being `tracking()` (no `odom_filtered`; the consumer's odom timeout fires, by design).

### 4. Update, gating, recovery
Standard Kalman update in Joseph form with `R = r_px_x^2 * I (8x8)`. Before applying it the normalised innovation squared `y^T S^-1 y` is compared with the chi-square
99.9 % value for 8 degrees of freedom (26.1): a frame that does not fit (a mis-detection, a flipped IPPE ambiguity, an occlusion) is **rejected**, not averaged in.
After `reinit_after` (15) rejected frames in a row the state is re-initialised from PnP (the covariance of that PnP, inflated 4x, is the new prior); after `reacquire_after` (1 s) without any
accepted frame the next detection also re-initialises. The filter is `tracking()` (published) when it has a recent accepted update, at least `min_updates_to_track` (3) since (re)init, and a position
sigma below `max_track_sigma` (0.10 m).

### 5. Latency compensation and output
Detections carry the exposure time stamp; they are held `reorder_s` (20 ms) and fused in stamp order (later ones are dropped and counted). `odom_filtered` is published at `output_rate` (100 Hz)
by predicting the *copy* of the state forward from the last update to "now" (`latency_compensation`, at most `max_prediction_s`): the state itself is never touched by the output.

### 6. Extra states and why they are what they are
* **Camera-rotation correction** (`dtheta_cam`, 3 per camera, prior `calib_rot_deg`): lets the filter fix a slightly wrong camera orientation. It is **observable only with two or more
  cameras**. With one camera a camera rotation and a marker translation produce the same pixels (0.1 deg at 3 m is 5 mm), so the states drift with the position estimate (measured: 0.4 deg in 20 s,
  y creeping 1 mm/s while the raw corners were still). With one camera they are therefore frozen (`Ekf.est_ext`); camera pose accuracy must come from `locate_roof_camera.py`.
* **Corner bias** (`estimate_corner_bias`, off): the shared amount `g` [px] by which the detector's corners sit inside the true marker. Needs two cameras to separate from depth; leave it off.
  The static counterpart is `corner_grow_px` (the detector pushes every corner out by that much; sim 0.25, real from the calibration).
* **Adaptive process noise** (`adaptive_q`): a motion level `m` in [0, 1] built from (a) the smoothed innovation of the marker *centre* (`move_px_rest` 0.35 px to `move_px_move` 1.2 px) and (b) the
  filter's own `|v_xy|` (`move_speed_rest` 0.03 to `move_speed_move` 0.15 m/s). It rises immediately and decays by 3 % per update. The process noise used is
  `sigma_rest + (sigma - sigma_rest) * m` for jerk and angular acceleration. The centre is used, not the depth, because depth is almost invisible in pixels, so it cannot tell "moving" from "noisy".
* **Rest damping** (`rest_damp_tau`): when `m` is low, `v` and `a` decay with that time constant, scaled by `(1 - m)`. Without it a velocity fitted to the first noisy frames of a still marker is kept for seconds
  by the small `Q`, and the position drifts along it.
* **z scaling** (`z_q_scale`): the jerk noise on the z axis is multiplied by it (0.1). Since z measurements are much noisier, z should lean much more on the model.

## 9. How to tune it

Order matters: fix the *inputs* first (geometry, marker, lens), then the filter. No filter setting fixes a biased input.

| Symptom | Cause | Do |
|---|---|---|
| z different at different places for the same real height; z constantly off | **bias**, not noise: wrong `corner_grow_px`, marker size, roof height or lens | measure the printed marker (`MARKER_MM`), `make aruco_calib`, `locate_roof_camera.py` with several board positions; the filter cannot fix this |
| everything jitters, even when still (std of a few mm xy, tens of mm z) | pixel noise, small marker | bigger marker (60 mm halves the depth noise of 40 mm), 1080p, light, `r_px_x` up (1.5 to 2.0), `sigma_jerk_rest` down (0.3 to 0.1) |
| still marker drifts slowly, then settles | slow state (velocity / camera correction) | one camera: states frozen (nothing to do); lower `rest_damp_tau` (1.0 to 0.5) for faster settling |
| output lags or overshoots while the drone moves | too little process noise when moving | `sigma_jerk` up (4 to 8), `move_px_move` down, check `latency_compensation` is on |
| output wobbles during gentle flight | too much process noise when moving | `sigma_jerk` down (4 to 1 to 2), `adaptive_q` on |
| z still noisier than you can live with | depth is size-only | `z_q_scale` down (0.1 to 0.05; below about 0.04 the z response to real climbs gets slow), marker bigger, fly closer to the camera |
| frames rejected (`rejected` counter in the diagnostics rises) | `r_px_x` too small, bad detections | `r_px_x` up; look at `nis_last` (about 8 on average when the model is right; much more = noise assumed too small) |
| tracking lost at the edges | outside the footprint (x +-0.7 h, y +-0.4 h) or marker < 12 px | fly inside, bigger marker |

How to check a change: record a bag of `/droneK/odom_filtered` and `/cam1/markers` ([section 6](#6-recording-data-rosbag)), then replay the raw corners through `Ekf` offline with different `EkfConfig` values and compare the
standard deviation and slope (mm/s) of x, y, z on the still segments, and the lag on the moving ones. The offline script only needs `ekf_core` and the camera file; no ROS is required. Always evaluate
both a still and a moving case: lowering noise always helps the first and hurts the second. `test/test_adaptive_q.py` does this on synthetic data (still marker quieter, moving marker not worse).

Parameter reference (`config/ekf.yaml`, override with `make aruco ARGS="name:=value"`):

| Parameter | Default | Meaning |
|---|---|---|
| `marker_size` / `marker_sizes` | 0.05 | black-border side [m], per drone with `MARKER_MM`; a wrong value is a direct depth error |
| `marker_dz` | 0.032 | marker plane above `base_link` [m] |
| `r_px_x` | 1.5 real / 1.0 sim | assumed corner noise [px]; the main "trust the pixels" knob |
| `r_px` | 0.8 | pixel noise assumed only for the PnP initial covariance |
| `sigma_jerk` / `sigma_angacc` | 4 / 3 | process noise while manoeuvring |
| `sigma_jerk_rest` / `sigma_angacc_rest` | 0.3 / 0.5 | process noise at rest (`adaptive_q`) |
| `move_px_rest`, `move_px_move`, `move_speed_rest`, `move_speed_move` | 0.35, 1.2, 0.03, 0.15 | thresholds of the motion level |
| `rest_damp_tau` | 1.0 | s, v/a decay at rest (0 = off) |
| `z_q_scale` | 0.1 | z process noise factor |
| `calib_rot_deg` | 0.2 | prior of the camera-rotation states (used only with 2+ cameras) |
| `reinit_after`, `reacquire_after`, `coast_time`, `coast_tau` | 15, 1.0 s, 0.3 s, 0.7 s | loss handling |
| `min_updates_to_track`, `max_track_sigma` | 3, 0.10 m | when to start / stop publishing |
| `reorder_s`, `output_rate`, `max_prediction_s` | 0.02, 100, 0.3 | timing |

## 10. Noise: what it is and what was done

With one camera the position noise is mostly **depth**: z is read from the marker's apparent size, so 0.4 px of corner noise on a 20 px marker is a 2 % size error (about 40 mm
of z per frame at 2-3 m), while x and y are 10 times better. What the software does about it (real camera, automatic in `make aruco`):

* **Adaptive process noise** (`adaptive_q`, EKF): the filter is tight while a marker is still or slow (`sigma_jerk_rest` 0.3, `sigma_angacc_rest` 0.5) and opens to the full values
  (`sigma_jerk` 4, `sigma_angacc` 3) as soon as the marker's centre moves faster than the prediction (`move_px_*`, `move_speed_*` in `config/ekf.yaml`). In a noise simulation
  of the real path (50 mm marker at 1080p, 0.4 px corner noise, 30 fps) a still marker went from 4 / 4 / 36 mm (x / y / z RMS) and 1.65 deg yaw to 2 / 1.5 / 19 mm and 0.6 deg,
  fast motion stayed as good as before (5 / 4 / 25 mm). With 0.8 px noise: 8 / 10 / 71 mm to 6 / 4 / 53 mm. `make aruco ARGS="adaptive_q:=false"` switches it off.
* **Camera-rotation states frozen with one camera.** The filter's per-camera rotation correction is only observable with two or more cameras; with one it is exactly
  confounded with the marker position and creeps (measured on a real recording of a still marker: 0.4 deg in 20 s, y drifting about 1 mm/s while the raw corners did not move).
  It is therefore not estimated for a single camera. Replayed on that recording: y creep 1.05 -> 0.02 mm/s, y noise 4.5 -> 0.5 mm, x 5.8 -> 2.2 mm.
* **Rest damping** (`rest_damp_tau`, 1 s): at rest the velocity and acceleration states decay, so a velocity fitted to the first noisy frames is not kept for seconds by the quiet process noise.
* **Less process noise on z** (`z_q_scale`, 0.1): depth is the one noisy axis (about +-5 cm per frame from the +-0.5 px size noise of a 26 px marker), so z is smoothed harder
  (still marker, 0.8 px noise: z RMS 52 -> 24 mm in simulation; z noise on the real recording 17 -> 9 mm).
* **Honest corner noise**: `r_px_x` 1.5 on real cameras (1.0 in the sim), so the filter does not believe every frame.
* Chi-square gating of every frame, re-initialisation after 15 rejected frames, coasting (velocity decays) while the marker is hidden, and no `odom_filtered` at all while not tracking.

What you can do about the rest (all of it shows up in the live plot's JITTER): a **bigger marker** (60 mm halves the depth noise of 40 mm), the camera at **1920 x 1080**, a **calibrated lens**
(`make aruco_calib`) and the **measured marker size** (`MARKER_MM`), flat matte marker on the drone, steady flicker-free light (500+ lux), fly at **1 m** or higher (closer to the camera = bigger marker),
`ARGS="r_px_x:=2.0"` for an even calmer, laggier output. Lower `sigma_jerk` (4 -> 1) in `config/ekf.yaml` for a gentle-flying drone.

## 11. Things to know

* **z bias is not noise.** On a real recording the same height read 0.03 m at one spot and 0.09 m at another: a position-dependent bias from `corner_grow_px` (0.5 px of error on a
  26 px marker is about 5 cm of depth, and one calibration sample is not enough) and the nominal lens (fx 1360, cx 960). No filter setting removes it: run `make aruco_calib`, redo
  `locate_roof_camera.py` with several board positions, and use the measured `MARKER_MM`.

* **Depth (z) accuracy.** With one camera the depth comes only from the marker's apparent size, so a detector that loses 0.1 px of edge costs
  about 25 mm of z at 3 m, and a wrong marker size or roof height is a direct height error. That is why the calibration measures the roof height and
  `corner_grow_px`, and why you measure each printed marker. The EKF's `corner_bias:=true` state needs two cameras to separate the bias from the depth: **leave it off**.
* **Corner bias.** At 15 to 20 px per marker an ArUco detector returns corners that are about 0.3 to 0.5 px
  too far inside (the marker looks smaller). That is 3 % in range, about 10 cm in depth at 3.5 m. In Gazebo
  it is measured with the static drone on the floor against the Gazebo pose and compensated:
  `corner_grow_px` is 0.25 and `r_px_x` is 1.0 in sim (corner noise in Gazebo's renderer is about 1 px, not
  the 0.5 px of the report's model). On the real camera `locate_roof_camera.py` measures it from the test marker on the A1 sheet and `make aruco` uses it (`corner_grow_px` in `cameras_calibrated.yaml`, 0 if absent);
  `r_px_x` is 1.5 for real cameras (set by the launch file; 0.6 is only the `ekf.yaml` fallback).
* **Principal point.** Gazebo renders symmetric about pixel (959.5, 539.5) (its `camera_info` says (960.5, 540.5), 1 px off); the sim run copy of the camera file uses the true centre. Calibrated cameras give theirs.
* **Marker texture.** Gazebo maps the texture 90° off; the plate is rotated by −π/2
  (`hardware.yaml` → `aruco.yaml`) so the marker's top edge points to the nose. `make sim_aruco_check`
  fails on a wrong value (yaw RMSE 90°).
* **Coverage.** The detector needs 12 to 16 px across the marker. The roof camera sees x ±0.70 h, y ±0.40 h at h below it: at 1 m flight height
  (h = 2 m) that is x ±1.4 m, y ±0.8 m around the room centre, beyond that a drone is not seen. Keep the flights inside, and fly at about 1 m.
* Foxy / OpenCV 4.2: `detection.py` has one shim for the old and new aruco API, `ekf_core.solve_pnp_generic`
  for `solvePnPGeneric`. Do not `pip install opencv-contrib-python` in the image.
