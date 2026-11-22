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
8. [The EKF in brief](#8-the-ekf-in-brief) (full theory, tuning and noise: [docs/EKF.md](docs/EKF.md))
9. [Things to know](#9-things-to-know)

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
| `/droneK/odom_in` | `nav_msgs/Odometry` | **Raw**: single-frame PnP pose of the marker (x, y, z, roll, pitch, yaw), no filtering, no gating, one message per detection (stamped at the exposure), with the PnP covariance. Noisy, no velocity |
| `/droneK/odom_filtered` | `nav_msgs/Odometry` | **Filtered**: EKF output (position, velocity, yaw) + roll / pitch = smoothed PnP tilt (§8), gated (published only while tracking) and predicted forward to "now", 100 Hz |
| `/droneK/odom` | `nav_msgs/Odometry` | what the controllers use: `odom_filtered` re-framed by `magis_mocap` (plus `/droneK/pose`, TF) |
| `/camK/markers` | `MarkerDetections` | detected corner pixels (input of the EKF) |
| `/droneK/aruco_ekf/diag` | `DiagnosticArray` | tracking, updates, rejected, NIS, ... |
| `/droneK/gz/odom` (sim) | `nav_msgs/Odometry` | Gazebo ground truth |

Both odometry streams are in the same ENU world frame, so they compare directly (`ros2 topic echo /drone1/odom_in` next to `/drone1/odom_filtered`).
That frame is the calibrated one shifted by `world_offset` (§4, default 0).
The EKF is tightly coupled (it uses the corner pixels, not the raw pose), see [docs/EKF.md](docs/EKF.md#1-how-the-ekf-works-theory).

## 2. Commands

| What | Command |
|---|---|
| Simulation, **no cameras** (as always) | `make sim 4` |
| Simulation **with cameras**, drones fly on the camera odometry (ideal camera / the real camera's picture) | `make sim_aruco 2` / `make sim_aruco_real 2` |
| Same, the drones fly on Gazebo truth and the cameras only run in shadow | `make sim_aruco 2 ODOM=gazebo` |
| Scripted headless check against Gazebo, prints PASS / FAIL | `make sim_aruco_check 2` |
| Real software path without any hardware (fake cameras), PASS / FAIL | `make aruco_selftest` |
| Real drones, **starts the camera** (if `CAM1` exists) | `make real FCU=tcp://192.168.1.101:23` |
| Real camera, **ArUco detection + EKF** (starts the camera too) | `make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40` |
| **Live plot** of `/droneK/odom_filtered` (map, x y z, roll pitch yaw, jitter) | `make aruco_plot` (`DRONES=1,2`), or `make aruco ... PLOT=true` |
| Lens (checkerboard) | `make aruco_calib CAM1=/dev/video0` |
| Room height + camera pose (A1 ChArUco board on the floor) | `python3 -I calibration/locate_roof_camera.py` ([`calibration/SETUP.md`](../../calibration/SETUP.md)) |
| Camera pose refined from floor reference markers (optional) | `make aruco_extrinsics REFS=refs.yaml` |
| Unit tests | `make test` |
| Record a rosbag (raw + filtered odometry, markers, images) | `make run CMD="ros2 bag record ..."`, see [section 6](#6-recording-data-rosbag) |

Variables: `MARKER_CM` (5), `MARKER_MM` (per-drone sizes, `make aruco`), `MARKER_DICT` (`3x3`), `CAM_FPS` (30), `ODOM` (aruco | gazebo),
`SPAWN` (`0,0`, centre of the take-off grid), `CAM1` (`/dev/cam1`; the device of the one camera), `CAM_W` / `CAM_H` (1920 x 1080), `CAMERA` (`make aruco`:
start the camera node, default true), `CAMERAS` (`make real`: `auto` | `true` | `false`), `MOCAP_SOURCE`, `GUI=false`.

## 3. Simulation with cameras

### Two simulation methods, one calibrated camera

Both use the camera of the real room: the **fitted lens** (fx 1415.7, principal point 966.6 / 509.9, 4 % longer than the nominal C920x) and the **calibrated roof pose**
(6 deg off vertical, toward -x / +y, corrected for the lens it was computed with). Nothing about it is guessed: [`config/camera_error_c920.yaml`](config/camera_error_c920.yaml),
provenance in [`evaluations/realism/REPORT.md`](../../evaluations/realism/REPORT.md).

| | `make sim_aruco [N]` + `make sim_aruco_check [N]` | `make sim_aruco_real [N]` + `make sim_aruco_real_check [N]` |
|---|---|---|
| picture | Gazebo's: sharp, noise-free, full contrast, exact stamp | the real C920x's: motion blur (effective exposure ~27 ms), softness, noise, grey "black", JPEG, 6 % dropped frames, 40 ms latency |
| what the detector / EKF are told | the exact lens and pose | a calibration's lens and pose (`CAM_PROFILE=real_calibrated`), or the nominal lens that `make aruco` uses without `make aruco_calib` (`CAM_PROFILE=real_uncalibrated`) |
| detector / EKF configuration | simulation (level marker, fixed noise) | as on the real drones (adaptive noise, tilt states with a level prior, blur correction, corner jitter) |
| check controller | default limits (1 m/s) | 0.25 m/s, 0.6 m/s^2 (`CONTROL_ARGS=`): above ~0.4 m/s this camera loses the marker |
| typical result (4 drones, closed loop) | 100 %, 13-15 mm | 100 %, 44-50 mm (hover 26-29 mm); `real_uncalibrated`: ~91 mm, FAIL (limit 60) |

`CAM_PROFILE=ideal|real_calibrated|real_uncalibrated` overrides the profile of either target. `SPAWN` (default `-0.08,0.23`) is the middle of what the tilted roof
camera sees at 1 m flight height: at (0, 0) the lower edge of the room is outside the picture for a flying drone. `ODOM=gazebo` runs the camera chain in shadow (the drones fly on
Gazebo truth), which is how the simulated camera is compared with the real one: [`ekf_analysis/analyze_sim_run.py`](../../ekf_analysis/analyze_sim_run.py).

**Formation flights** (`make sim_aruco_formation_check [N]`, `make sim_aruco_real_formation_check [N]`, headless): the drones take off to their own altitude layers (0.8 m + 0.15 m each) and fly
line along x -> circle -> circle rotated 45 deg -> line along y -> line along x, centred on `SPAWN`. Per shape it prints the error against the slots, the shape's own error (spread of the radii / of the
line), the camera-odometry error and every drone's distance to its slot every 2 s; at the end the minimum separation and PASS / FAIL (`formation_check.py`, limits are parameters). Slots are assigned
so that the straight-line transitions keep >= 0.18 m of horizontal clearance: altitude layers prevent collisions, but a drone passing above another **hides its marker from the roof camera**
(the first version lost a drone that way). Results: [`evaluations/realism/REPORT.md`](../../evaluations/realism/REPORT.md#9-formation-flights).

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
  3 x 3 m room with the camera's footprint and the last 10 s of each drone, x / y / z / yaw / **roll / pitch** over the last 30 s, and a text panel: TRACKING / NOT TRACKING, position,
  roll / pitch / yaw, speed, the EKF's 1-sigma and the **JITTER**: the noise of x, y, z (mm) and roll, pitch, yaw (deg) over the last 2 s *after removing the real motion* (a marker lying
  still should read a few mm in x, y and roughly 2-4 times that in z, below 1 deg in roll / pitch). That number is what to compare when you change something (lighting, marker, parameters).
  Keys: SPACE pause, `c` clear. Parameters: `ARGS`-style `PLOT_ARGS="-p window_s:=60.0 -p csv:=/home/magis/.magis/aruco_eval/odom.csv"` (`csv` writes every sample incl. roll / pitch / yaw,
  `png` saves the figure).
* **Shift the world origin: `WORLD_OFFSET=x,y,z`** (m). Setting the calibrated frame exactly where you want it is hard, so the EKF node subtracts an
  offset from every published position (`odom_in`, `odom_filtered`, the camera TF): published = calibrated − `world_offset`. Put the drone on the spot that
  should be the origin, read its position, and enter that:
  ```bash
  make aruco 2 CAM1=/dev/video0 WORLD_OFFSET=0.05,-0.12,0          # at start (launch arg world_offset:=0.05,-0.12,0)
  ros2 param set /aruco_ekf world_offset "[0.05, -0.12, 0.0]"       # while running (takes effect at once; a bad value is refused)
  ros2 param get /aruco_ekf world_offset
  ```
  The offset is absolute (not added to the previous one) and is not saved: pass it again with `WORLD_OFFSET=` on the next run. It only shifts, it does not rotate.
* **Attitude offset: `ATT_OFFSET=roll,pitch,yaw`** (deg). Subtracted from the published roll / pitch / yaw of `odom_in` and `odom_filtered` (yaw wrapped to ±180°), e.g. for a
  marker glued on slightly tilted or turned. Set the drone level, facing the heading that should be yaw 0, read its roll / pitch / yaw and enter them:
  ```bash
  make aruco 2 CAM1=/dev/video0 ATT_OFFSET=2.0,-1.5,30              # at start (launch arg attitude_offset:=2.0,-1.5,30)
  ros2 param set /aruco_ekf attitude_offset_deg "[2.0, -1.5, 30.0]" # while running
  ```
  Absolute and not saved, like `world_offset`. It changes the orientation only: a yaw offset does **not** rotate the x / y positions.
* Nothing is published on `odom_filtered` while a drone is not tracked; `magis_control`'s `odom_timeout`
  then takes over, as designed.

### Zero at the drone's current pose: `make aruco_zero`

Put the drone where the origin should be, level and facing the heading that should be yaw 0, and run (second terminal, same `ROS_DOMAIN_ID` as `make aruco`):

```bash
make aruco_zero               # drone 1 now reads x, y, z = 0, 0, 0 and roll, pitch, yaw = 0
make aruco_zero DRONE=2       # use drone 2's pose
make aruco_zero RESET=1       # clear both offsets (back to the calibrated frame)
# the same without make (e.g. from a make dev shell):
ros2 service call /drone1/set_origin std_srvs/srv/Trigger
```

It calls the service `/droneK/set_origin` of the EKF node, which sets `world_offset` = the drone's current position and `attitude_offset_deg` = its current roll / pitch / yaw
(both in the calibrated frame, so calling it again re-zeroes, it does not add up). The drone must be tracked (otherwise `success: false` and nothing changes).
The reply prints the values and the line to reuse them next run (`WORLD_OFFSET=... ATT_OFFSET=...`): **they are not saved**. Notes: the origin includes z, so the drone's
`base_link` height at that moment becomes 0 (zero it on the floor); a yaw offset turns the heading only, x / y keep the calibrated directions. Roll / pitch of a
5-6 cm marker are only good to a few degrees, so a zeroed tilt is too; average a few seconds still before zeroing (the smoother does this at rest).

### Changing the offsets while it runs

With `make aruco` running, use a **second terminal** in the repo root, with the **same `ROS_DOMAIN_ID`** as `make aruco` (e.g. `ROS_DOMAIN_ID=41 make dev`), or the node
`/aruco_ekf` is not found. Three ways:

```bash
# 1. a ROS shell (best when adjusting several times)
make dev
ros2 param set /aruco_ekf world_offset "[0.05, -0.12, 0.0]"          # x, y, z [m]
ros2 param set /aruco_ekf attitude_offset_deg "[2.0, -1.5, 30.0]"    # roll, pitch, yaw [deg]
ros2 param get /aruco_ekf world_offset                               # current values
ros2 param get /aruco_ekf attitude_offset_deg
ros2 topic echo /drone1/odom_filtered --once                         # check the output

# 2. one command, no shell
make run CMD='ros2 param set /aruco_ekf world_offset "[0.05, -0.12, 0.0]"'
make run CMD='ros2 param set /aruco_ekf attitude_offset_deg "[2.0, -1.5, 30.0]"'

# 3. inside the running aruco container
docker exec -it magis-aruco bash -c 'source install/setup.bash && ros2 param set /aruco_ekf world_offset "[0.05, -0.12, 0.0]"'
```

* **Write every number with a decimal point** (`0.0`, not `0`): `[0.05, -0.12, 0]` is a mixed list and ROS may refuse it.
* Success prints `Set parameter successful`, and the `make aruco` terminal logs `world offset now [...]` / `attitude offset now [...]`. A bad value prints
  `Setting parameter failed` with the reason and nothing changes.
* **Each set replaces the previous value; it does not add to it.** To move the origin to where the drone stands now: read `odom_filtered`, add the offset already set
  (`ros2 param get`), and set the sum. The same for the attitude.
* **Not saved.** To keep the values for the next run, pass them at start: `make aruco ... WORLD_OFFSET=0.05,-0.12,0 ATT_OFFSET=2,-1.5,30`.
* To zero at a drone's current pose instead of typing numbers: `make aruco_zero` (above).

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
* Record `/cam1/markers` (corner pixels) with the odometry: with it the EKF can be re-run offline with other `EkfConfig` values ([docs/EKF.md](docs/EKF.md#2-how-to-tune-it)); raw `odom_in` alone cannot.
* To compare raw and filtered on a **still marker**, record 30 s and compare the standard deviation of x, y, z of the two topics; on a **moving** one compare the lag.
* In the sim, `odom_in` and `odom_filtered` are stamped with simulation time: record `/clock` as well and play with `--clock`.
* Do not leave bags in the repo (`~/.magis/aruco_eval/bags/` is outside it).

## 7. Nodes

| Node | Does |
|---|---|
| `aruco_camera_node` (real) | V4L2 capture, MJPEG 1080p30, UVC controls; publishes `/camK/image_raw/compressed` (the camera's own JPEG), `/camK/camera_info`, stamps each frame at its estimated mid-exposure (`latency_s`, default 0.1). `publish_raw:=true` also publishes `/camK/image_raw` (calibration) |
| `aruco_detector_node` | image → `/camK/markers` (`MarkerDetections`): sub-pixel corners, undistorted with the calibration, stamped at the marker's rolling-shutter row. Reads Gazebo's raw image (sim) or the compressed one (real). ROI tracking (full frame every 10th). `/camK/debug/compressed` shows the detections. Sim options: `inject_latency_s`, `inject_sigma_px` |
| `aruco_ekf_node` | the TIGHT+X EKF of the report, one per drone: corner pixels of the camera, online camera rotation correction (two cameras or more), constant-velocity model, level attitude inside the filter, roll / pitch of the output = smoothed PnP tilt. `world_offset` shifts the output position, `attitude_offset_deg` the output attitude; service `/droneK/set_origin` sets both from drone K's current pose. Output gated (publishes only while tracking) and predicted forward to "now". raw `/droneK/odom_in`, filtered `/droneK/odom_filtered`, `/droneK/aruco_ekf/diag`, static TF `world → camK_optical` |
| `aruco_eval_node` (sim) | compares `/droneK/odom_filtered` with `/droneK/gz/odom` |
| `aruco_flight_check` (sim) | arm, take off, waypoints, land, for `make sim_aruco_check` |
| `aruco_fake_cameras` | renders a marker through the camera models and publishes JPEG frames + truth (`make aruco_selftest`) |
| `aruco_extrinsics` | camera poses from the floor reference markers |

Launch files: `aruco_detect.launch.py` (detectors + EKF, `mode:=sim|real`), `aruco_cameras.launch.py`
(the real camera). Parameters: `config/ekf.yaml`, `config/detector.yaml`, `config/cameras_*.yaml`.

Python modules without ROS (`detection.py`, `ekf_core.py`, `geometry.py`, `synthetic.py`) are tested on
their own (`make test`).

## 8. The EKF in brief

One filter per drone, state `x = [p, v, yaw, yaw_rate]` (+ a camera-rotation correction when there are two cameras), constant-velocity model, measurement = the eight corner pixels of the marker
(tightly coupled, with a chi-square gate), output predicted forward over the camera latency. The parameters live in `config/ekf.yaml` (names as `ekf_core.EkfConfig`); the main knobs:

| Parameter | Default | Effect |
|---|---|---|
| `sigma_acc` / `sigma_acc_rest` | 3 / 0.1 m/s^2 | process noise while manoeuvring / at rest (`adaptive_q`, on for the real camera) |
| `r_px_x` | 1.5 (real), 1.0 (sim) | corner noise [px]: higher = calmer and laggier |
| `z_q_scale` | 0.3 | depth is the noisy axis: its process noise is scaled by this |
| `coast_time`, `reinit_after` | 0.2 s, 15 | loss handling |
| `sigma_angacc` / `sigma_angacc_rest` | 3 / 0.1 rad/s^2 | yaw process noise while manoeuvring / at rest (tuned on the real bag) |
| `rp_tau` / `rp_tau_rest` | 0.05 / 1.0 s | roll / pitch low-pass time constant while moving / still (bigger = smoother, laggier) |
| `world_offset` | [0, 0, 0] m | node parameter: published position = calibrated − offset (live: `ros2 param set`) |
| `attitude_offset_deg` | [0, 0, 0] deg | node parameter: published roll / pitch / yaw = estimate − offset (live: `ros2 param set`) |

**Roll / pitch.** They are not EKF states (inside the filter the drone is level). The output takes the per-frame PnP tilt and smooths it with a plain
exponential low-pass (`RpSmoother`): time constant `rp_tau_rest` (1 s) while the drone is still and `rp_tau` (0.05 s) while it moves, blended by the EKF's motion level
(`adaptive_q`, real camera; the sim always uses `rp_tau`). A complementary filter would need a gyro to blend with, which the camera does not have. Tuned on the real
35 min bag ([`bag_analysis/attitude_tuning`](../../bag_analysis/attitude_tuning/README.md)): rest jitter 0.80 / 0.55 deg (raw PnP 3.9 / 2.6 deg), and as good while moving as
the earlier Kalman version. **Absolute accuracy is limited by the camera**: a 6 cm marker at 3 m is ~28 px, and a 10 deg tilt changes its edge lengths by only ~0.1 px,
so expect several degrees of slow error; yaw is far better (0.26 deg rest jitter).

Details: [docs/EKF.md](docs/EKF.md) (theory, tuning table, noise study). Evaluation on the real recording (old constant-jerk vs new constant-velocity): [`bag_analysis/REPORT.md`](../../bag_analysis/REPORT.md).

## 9. Things to know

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
* **No NaN on the odometry.** When a marker's image is an exact square (about 0.1 % of real frames), OpenCV 4.2's IPPE returns its second solution as NaN.
  This used to make one `odom_in` NaN and, through the roll / pitch smoothing, the whole `odom_filtered` orientation (yaw included) NaN until the next re-init.
  `pnp_world` now drops non-finite solutions, the smoothing ignores a non-finite tilt, and the node never publishes a non-finite estimate
  (it logs a warning and counts `nonfinite_dropped` in `/droneK/aruco_ekf/diag`).
* Foxy / OpenCV 4.2: `detection.py` has one shim for the old and new aruco API, `ekf_core.solve_pnp_generic`
  for `solvePnPGeneric`. Do not `pip install opencv-contrib-python` in the image.
