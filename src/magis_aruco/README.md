# magis_aruco: drone odometry from two cameras

Two cameras (Gazebo cameras in simulation, two Logitech C920x on a real room) look at an ArUco
marker (`DICT_4X4_50`, 5 cm) on top of each Pluto. An EKF fuses the marker corner pixels of both
cameras into `/droneK/odom_in`, which `magis_mocap source:=odom` turns into the `/droneK/odom` that
`magis_control` and everything else already use. Nothing downstream changes.

The design, the simulation behind the numbers and the reasoning are in
[`external_tracking_ekf/report.md`](../../external_tracking_ekf/report.md); this page is how to run it.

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
| Real drones, **starts the cameras** (if `/dev/cam1`, `/dev/cam2` exist) | `make real FCU=tcp://192.168.1.101:23` |
| Real drones, **ArUco detection + EKF** (second terminal) | `make aruco 2` |
| Camera poses from floor reference markers | `make aruco_extrinsics REFS=refs.yaml` |
| Camera intrinsics (checkerboard) | `make aruco_calib CAM=1` |
| Unit tests | `make test` |

Variables: `MARKER_CM` (5), `CAM_LAYOUT` (`ceiling` | `wide` | `wall`), `CAM_TILT` (degrees; ceiling 5 from straight down, wall 65 down), `CAM_FPS` (30), `ODOM` (aruco | gazebo),
`SPAWN` (`0,0`, centre of the take-off grid), `CAM1` / `CAM2` (`/dev/cam1`, `/dev/cam2`), `CAMERAS`
(`auto` | `true` | `false`), `MOCAP_SOURCE`, `GUI=false`.

### Simulation with cameras: `make sim_aruco N`

Starts everything of `make sim` plus, in the 5 × 5 × 4 m `aruco_room` world (origin = centre of the
floor, x along the 5 m breadth, y from the cam1 wall to the cam2 wall):

* two `c920_camera` models, 1920 × 1080 @ 30 Hz, 70.4° HFOV, **on the ceiling at (0, ∓0.5, 4) m looking straight
  down** (tilted 5° outward, long image axis along x; `CAM_LAYOUT=wall` gives the previous wall mounting);
* an ArUco marker plate (id = drone number) on top of every drone, and four 15 cm reference markers
  (ids 40..43) on the floor at (±2, ±0.35);
* two `aruco_detector_node`, one `aruco_ekf_node`, and `aruco_eval_node`.

With `ODOM=aruco` (default) `/droneK/odom` comes from the cameras, so `take_off`, `cmd_pos` and
`magis_control` fly on camera odometry exactly as they will on the real drones. The drones spawn
around `SPAWN` (default the room centre). With the ceiling cameras every spot of the floor is
17 px or more across, so every drone can start from where it stands. (The previous wall layout saw a marker on the
floor at 11 to 17 px at a grazing angle.)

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

Results of this check on the development machine (`ODOM=aruco`, 5 cm marker, drones spawned on the default
grid and flying on their own camera odometry), against Gazebo's pose:

| | drones | position RMSE | on ground / hovering / moving | yaw RMSE | tracked |
|---|---|---|---|---|---|
| ceiling layout (default) | 4 | 20-23 mm | 11-19 / 11-14 / 34-40 mm | 0.4° | 98-100 % |
| wall layout (`CAM_LAYOUT=wall`, previous) | 4 | 44-60 mm | 65-105 / 37-59 / 45-63 mm | 2.5° | 84-100 % on the floor |

Graphs and the simulation study behind the choice: `external_tracking_ekf/results/orientation/` and report
section 10.

### Real drones: `make real` and `make aruco`

```bash
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23     # terminal 1: drones + the two cameras
make aruco 2                                                     # terminal 2: detection + EKF for drones 1..2
```

* **`make real` starts the cameras.** With `CAMERAS=auto` (default) it passes `/dev/cam1` and
  `/dev/cam2` into the container and starts one `aruco_camera_node` each, when they exist
  (`CAMERAS=false` to leave them out, `CAMERAS=true` to insist). When cameras run, the drones'
  `/droneK/odom` is read from `/droneK/odom_in`; with a mocap system also attached use
  `MOCAP_SOURCE=pose`.
* **`make aruco N` runs the detection**: a detector per camera (`/camK/markers`) and the EKF
  (`/droneK/odom_in`), drones 1..N. Marker id *K* is `droneK`. It does not touch the cameras, so you
  can restart it, change `MARKER_CM`, or run it on another machine on the same `ROS_DOMAIN_ID`.
* Nothing is published on `odom_in` while a drone is not tracked; `magis_control`'s `odom_timeout`
  then takes over, as designed.

**Set up the cameras once** (report sections 5 to 6.8):

1. *Stable names.* Edit the serial numbers in [`udev/99-c920.rules`](udev/99-c920.rules), copy it to
   `/etc/udev/rules.d/`, reload (instructions inside), so the cameras are `/dev/cam1` / `/dev/cam2`.
2. *Intrinsics*, per camera, with the focus locked: `python3 -I calibration/calibrate_intrinsics.py --camera 1 --install`
   (chessboard 10 × 7 squares, 25 mm, from `calibration/generate_chessboard.py`; see [`calibration/README.md`](../../calibration/README.md),
   which also measures the camera poses and the corner bias with a ChArUco board). The result
   goes to `~/.magis/cameras/cam1_c920.yaml`. Aim for a reprojection error of 0.3 px or less. Without it
   the nominal C920x (fx = 1360 px) is used and a warning appears.
3. *Where the cameras are*: mount them on the ceiling 0.5 m either side of the room centre, looking straight down,
   tilted 5° outward, long image axis (landscape) along the room's x axis, and edit
   [`config/cameras_real.yaml`](config/cameras_real.yaml) (`position` in metres, `nadir_tilt_deg`; the same file format
   also takes `yaw_deg` + `pitch_deg` or `forward` + `up_hint`). `CAM_LAYOUT=wall` uses `cameras_real_wall.yaml`.
4. *Refine it (recommended)*: put four 15 cm markers (ids 40..43) flat on the floor at surveyed points that **both** cameras see (|y| < 0.4 m, e.g. x = ±2), write
   them into a copy of [`config/references_example.yaml`](config/references_example.yaml), start `make real`
   and `make aruco ARGS="roi_tracking:=false"`, then `make aruco_extrinsics REFS=your.yaml`. It writes
   `~/.magis/cameras/cameras_refined.yaml` and prints the reprojection error (below 1 px is good). Use it
   with `make aruco ARGS="cameras_file:=/home/magis/.magis/cameras/cameras_refined.yaml"`. The EKF also
   estimates a small rotation correction per camera online (see `/droneK/aruco_ekf/diag`).
5. *The marker*: print it, **measure the black border with calipers** and give that size:
   `make aruco MARKER_CM=5.1`. A 1 % size error is a 1 % range error.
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
| `aruco_ekf_node` | the TIGHT+X EKF of the report, one per drone: corner pixels of both cameras, online camera rotation correction, tilt from acceleration. Output gated (publishes only while tracking) and predicted forward to "now". `/droneK/odom_in`, `/droneK/aruco_ekf/diag`, static TF `world → camK_optical` |
| `aruco_eval_node` (sim) | compares `/droneK/odom_in` with `/droneK/gz/odom` |
| `aruco_flight_check` (sim) | arm, take off, waypoints, land, for `make sim_aruco_check` |
| `aruco_fake_cameras` | renders a marker through the camera models and publishes JPEG frames + truth (`make aruco_selftest`) |
| `aruco_extrinsics` | camera poses from the floor reference markers |

Launch files: `aruco_detect.launch.py` (detectors + EKF, `mode:=sim|real`), `aruco_cameras.launch.py`
(the real cameras). Parameters: `config/ekf.yaml`, `config/detector.yaml`, `config/cameras_*.yaml`.

Python modules without ROS (`detection.py`, `ekf_core.py`, `geometry.py`, `synthetic.py`) are tested on
their own: `ekf_core` reproduces `external_tracking_ekf/ekf_sim.py` to 1e-9 on the same measurement stream.

## Things to know

* **Depth (z) accuracy.** The camera sees depth through the marker's apparent size, so a detector that loses 0.1 px of edge costs
  about 25 mm of z at 3 m, and only a second camera looking from a clearly different direction can tell that bias from the true
  depth. `CAM_LAYOUT=wide` (cameras 2 m apart, tilted 6° inward, more of the room seen by both) was the best layout in Gazebo: z RMSE
  11 to 12 mm with 2 and with 4 drones vs 15 to 28 mm for the default (report section 11); it is opt-in, not the default.
  The EKF's `corner_bias:=true` state is also opt-in and **best left off**: on the default layout it failed the 4-drone check
  (z bias −40 mm) and on `wide` it made z worse. Measure the bias with `calibration/calibrate_environment.py` and set `corner_grow_px`.
* **Corner bias.** At 15 to 20 px per marker an ArUco detector returns corners that are about 0.3 to 0.5 px
  too far inside (the marker looks smaller). That is 3 % in range, about 10 cm in depth at 3.5 m. In Gazebo
  it is measured with the static drone on the floor against the Gazebo pose and compensated:
  `corner_grow_px` is 0.25 and `r_px_x` is 1.0 in sim (corner noise in Gazebo's renderer is about 1 px, not
  the 0.5 px of the report's model). On the real cameras measure it in Phase 0 / 5 of the report (a marker
  at a surveyed pose) and set `corner_grow_px` / `r_px_x`; both default to 0 / 0.6 for real cameras.
* **Principal point.** Gazebo renders symmetric about pixel (959.5, 539.5) (its `camera_info` says (960.5, 540.5), 1 px off); `cameras_sim.yaml` uses the true centre. Calibrated cameras give theirs.
* **Marker texture.** Gazebo maps the texture 90° off; the plate is rotated by −π/2
  (`hardware.yaml` → `aruco.yaml`) so the marker's top edge points to the nose. `make sim_aruco_check`
  fails on a wrong value (yaw RMSE 90°).
* **Coverage.** The detector needs 12 to 16 px across the marker. The ceiling cameras cover the whole floor, but at
  1 m height their field of view ends about 1.7 to 2 m from the room centre in y (and x at 2.1 m): beyond that
  a drone is not seen (the previous wall layout saw more of the air volume near the walls). Keep flights within
  about ±1.7 m, or add cameras. `CAM_TILT` and `MARKER_CM` change it (report sections 4 and 10).
* Foxy / OpenCV 4.2: `detection.py` has one shim for the old and new aruco API, `ekf_core.solve_pnp_generic`
  for `solvePnPGeneric`. Do not `pip install opencv-contrib-python` in the image.
