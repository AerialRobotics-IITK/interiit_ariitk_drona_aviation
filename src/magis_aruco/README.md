# magis_aruco: drone odometry from ONE camera

One camera (a Gazebo camera in simulation, an external Logitech C920 on the real room), laid flat on the roof centre of the 3 x 3 x 3 m room and
looking straight down, sees an ArUco marker (custom 3x3 dictionary, 40-60 mm) on top of each Pluto. An EKF fuses the marker corner
pixels into `/droneK/odom_in`, which `magis_mocap source:=odom` turns into the `/droneK/odom` that
`magis_control` and everything else already use. Nothing downstream changes.

Results and graphs: [`evaluations/`](../../evaluations/README.md); this page is how to run it.

```
 camera_node (real)  ──► /camK/image_raw/compressed ─┐
 Gazebo camera (sim) ──► /camK/image_raw ────────────┴─► detector_node ─► /camK/markers ─┐
                                                                                         ▼
 /droneK/odom ◄── magis_mocap (source odom) ◄── /droneK/odom_in ◄────────────────── ekf_node
                                                                  eval_node (sim) compares odom_in with /droneK/gz/odom
```

## Commands

| What | Command |
|---|---|
| Simulation, **no cameras** (as always) | `make sim 4` |
| Simulation **with cameras**, drones fly on the camera odometry | `make sim_aruco 2` |
| Same, the drones fly on Gazebo truth and the cameras only run in shadow | `make sim_aruco 2 ODOM=gazebo` |
| Scripted headless check against Gazebo, prints PASS / FAIL | `make sim_aruco_check 2` |
| Real software path without any hardware (fake cameras), PASS / FAIL | `make aruco_selftest` |
| Real drones, **starts the camera** (if `CAM1` exists) | `make real FCU=tcp://192.168.1.101:23` |
| Real camera, **ArUco detection + EKF** (starts the camera too) | `make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40` |
| **Live plot** of `/droneK/odom_in` (map, x y z yaw, jitter in mm) | `make aruco_plot` (`DRONES=1,2`), or `make aruco ... PLOT=true` |
| Lens (checkerboard) | `make aruco_calib CAM1=/dev/video0` |
| Room height + camera pose (A1 ChArUco board on the floor) | `python3 -I calibration/locate_roof_camera.py` ([`calibration/SETUP.md`](../../calibration/SETUP.md)) |
| Camera pose refined from floor reference markers (optional) | `make aruco_extrinsics REFS=refs.yaml` |
| Unit tests | `make test` |

Variables: `MARKER_CM` (5), `MARKER_MM` (per-drone sizes, `make aruco`), `MARKER_DICT` (`3x3`), `CAM_FPS` (30), `ODOM` (aruco | gazebo),
`SPAWN` (`0,0`, centre of the take-off grid), `CAM1` (`/dev/cam1`; the device of the one camera), `CAM_W` / `CAM_H` (1920 x 1080), `CAMERA` (`make aruco`:
start the camera node, default true), `CAMERAS` (`make real`: `auto` | `true` | `false`), `MOCAP_SOURCE`, `GUI=false`.

### Simulation with cameras: `make sim_aruco N`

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
(`/droneK/odom_in`). Only samples above 0.3 m count. The CSV and a plot are written to
`~/.magis/aruco_eval/`. Check it live too: `ros2 topic echo /drone1/odom_in` next to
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

### Real drones: `make real` and `make aruco`

```bash
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 CAMERAS=false   # terminal 1: the drones (camera started by make aruco)
make aruco 2 CAM1=/dev/video0 MARKER_MM=60,50                      # terminal 2: camera + detection + EKF for drones 1..2
# drone K <-> marker id K with its own printed size [mm]; CAMERA=false if `make real` already runs the camera node:
make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40
```

* **`make real` can start the camera.** With `CAMERAS=auto` (default) it passes `CAM1` into the container and starts one `aruco_camera_node`
  when the device exists (`CAMERAS=false` to leave it out, `CAMERAS=true` to insist). Only one process can own the camera: either `make real` or
  `make aruco` starts it (`CAMERA=false`). When the camera runs, the drones' `/droneK/odom` is read from `/droneK/odom_in`; with a mocap system
  also attached use `MOCAP_SOURCE=pose`.
* **`make aruco N` uses the room calibration**: if `calibration/output/cameras_calibrated.yaml` exists it is the cameras file (position = roof height,
  full rotation, intrinsics) and its `corner_grow_px` is used; the first line printed names the file (`CAMERAS_FILE=` overrides). `MARKER_MM=60,50,40` sets one
  printed size per drone (EKF parameter `marker_sizes`, launch arg `marker_sizes:=0.06,0.05,0.04`); `MARKER_DICT=3x3` (default) selects the custom 3x3 dictionary. It also starts
  the camera node on `CAM1` (1920x1080, `CAM_W`/`CAM_H`) unless `CAMERA=false`.
* **`make aruco N` runs the detection**: the detector (`/cam1/markers`) and the EKF
  (`/droneK/odom_in`), drones 1..N. Marker id *K* is `droneK`.
* **Watch it live: `make aruco_plot`** (second terminal, same `ROS_DOMAIN_ID`; `DRONES=1,2,3`; `make aruco ... PLOT=true` opens it too). The window shows a top-down map of the
  3 x 3 m room with the camera's footprint and the last 10 s of each drone, x / y / z / yaw over the last 30 s, and a text panel: TRACKING / NOT TRACKING, position, speed, the EKF's 1-sigma
  and the **JITTER**: the noise of x, y, z (mm) and yaw (deg) over the last 2 s *after removing the real motion* (a marker lying still should read a few mm in x, y and
  roughly 2-4 times that in z). That number is what to compare when you change something (lighting, marker, parameters). Keys: SPACE pause, `c` clear.
  Parameters: `ARGS`-style `PLOT_ARGS="-p window_s:=60.0 -p csv:=/home/magis/.magis/aruco_eval/odom.csv"` (`csv` writes every sample, `png` saves the figure).
* Nothing is published on `odom_in` while a drone is not tracked; `magis_control`'s `odom_timeout`
  then takes over, as designed.

**Set up the camera once** (the full step-by-step with the boards: [`calibration/SETUP.md`](../../calibration/SETUP.md)):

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

## Nodes

| Node | Does |
|---|---|
| `aruco_camera_node` (real) | V4L2 capture, MJPEG 1080p30, UVC controls; publishes `/camK/image_raw/compressed` (the camera's own JPEG), `/camK/camera_info`, stamps each frame at its estimated mid-exposure (`latency_s`, default 0.1). `publish_raw:=true` also publishes `/camK/image_raw` (calibration) |
| `aruco_detector_node` | image → `/camK/markers` (`MarkerDetections`): sub-pixel corners, undistorted with the calibration, stamped at the marker's rolling-shutter row. Reads Gazebo's raw image (sim) or the compressed one (real). ROI tracking (full frame every 10th). `/camK/debug/compressed` shows the detections. Sim options: `inject_latency_s`, `inject_sigma_px` |
| `aruco_ekf_node` | the TIGHT+X EKF of the report, one per drone: corner pixels of the camera, online camera rotation correction, tilt from acceleration. Output gated (publishes only while tracking) and predicted forward to "now". `/droneK/odom_in`, `/droneK/aruco_ekf/diag`, static TF `world → camK_optical` |
| `aruco_eval_node` (sim) | compares `/droneK/odom_in` with `/droneK/gz/odom` |
| `aruco_flight_check` (sim) | arm, take off, waypoints, land, for `make sim_aruco_check` |
| `aruco_fake_cameras` | renders a marker through the camera models and publishes JPEG frames + truth (`make aruco_selftest`) |
| `aruco_extrinsics` | camera poses from the floor reference markers |

Launch files: `aruco_detect.launch.py` (detectors + EKF, `mode:=sim|real`), `aruco_cameras.launch.py`
(the real camera). Parameters: `config/ekf.yaml`, `config/detector.yaml`, `config/cameras_*.yaml`.

Python modules without ROS (`detection.py`, `ekf_core.py`, `geometry.py`, `synthetic.py`) are tested on
their own (`make test`).

## Noise: what it is and what was done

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
* Chi-square gating of every frame, re-initialisation after 15 rejected frames, coasting (velocity decays) while the marker is hidden, and no `odom_in` at all while not tracking.

What you can do about the rest (all of it shows up in the live plot's JITTER): a **bigger marker** (60 mm halves the depth noise of 40 mm), the camera at **1920 x 1080**, a **calibrated lens**
(`make aruco_calib`) and the **measured marker size** (`MARKER_MM`), flat matte marker on the drone, steady flicker-free light (500+ lux), fly at **1 m** or higher (closer to the camera = bigger marker),
`ARGS="r_px_x:=2.0"` for an even calmer, laggier output. Lower `sigma_jerk` (4 -> 1) in `config/ekf.yaml` for a gentle-flying drone.

## Things to know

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
  `r_px_x` defaults to 0.6 for real cameras.
* **Principal point.** Gazebo renders symmetric about pixel (959.5, 539.5) (its `camera_info` says (960.5, 540.5), 1 px off); the sim run copy of the camera file uses the true centre. Calibrated cameras give theirs.
* **Marker texture.** Gazebo maps the texture 90° off; the plate is rotated by −π/2
  (`hardware.yaml` → `aruco.yaml`) so the marker's top edge points to the nose. `make sim_aruco_check`
  fails on a wrong value (yaw RMSE 90°).
* **Coverage.** The detector needs 12 to 16 px across the marker. The roof camera sees x ±0.70 h, y ±0.40 h at h below it: at 1 m flight height
  (h = 2 m) that is x ±1.4 m, y ±0.8 m around the room centre, beyond that a drone is not seen. Keep the flights inside, and fly at about 1 m.
* Foxy / OpenCV 4.2: `detection.py` has one shim for the old and new aruco API, `ekf_core.solve_pnp_generic`
  for `solvePnPGeneric`. Do not `pip install opencv-contrib-python` in the image.
