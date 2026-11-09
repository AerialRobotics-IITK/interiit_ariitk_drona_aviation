# magis_apriltag: odometry from an overhead RealSense D435i + Isaac ROS AprilTag

Gives every drone a world-frame `/droneK/odom` from **one camera fixed above the arena** that watches a
**tag36h11 AprilTag on top of each drone**. It works in the simulation and with the real camera, and it
replaces the Gazebo ground truth or the mocap system without changing anything downstream
(`magis_control`, `take_off`, `cmd_pos`...).

```
 Intel RealSense D435i (USB)   or   Gazebo camera plugin            /ceiling_cam/color/{image_raw, camera_info}
        │
        ▼   one component container, images stay on the GPU
 isaac_ros_image_proc RectifyNode ──► isaac_ros_apriltag AprilTagNode ──► /tag_detections   (tag pose in the camera)
                                                                              │
 world ► ceiling_cam_link ► …_color_optical_frame  (static TF, camera pose)   ▼
                                                                         tag_bridge ──► /droneK/tag_pose (body pose in the world)
                                                                              │
                                                                         magis_mocap (source:=pose) ──► /droneK/odom, /droneK/pose, TF
```

| You want | Command |
|---|---|
| Simulation, odometry from the simulated camera | `make sim_with_camera 4` (`CAM_HEIGHT=4.0` default) |
| Simulation without any camera or Isaac ROS | `make sim_without_cam 4` |
| Try the **real camera** now, no drones | `make apriltag` |
| Real drones with the camera | `make real FCU=tcp://192.168.1.101:23 ODOM=apriltag` |

Isaac ROS 3.2 needs the NVIDIA GPU in Docker, so everything on this page except `sim_without_cam` does too
(see *Set up* below). No GPU in Docker (yet)? `DETECTOR=cpu` (e.g. `make sim_with_camera 4 DETECTOR=cpu`,
`make apriltag DETECTOR=cpu`) swaps Isaac for an OpenCV detector that publishes the same `/tag_detections`:
slower and less precise, but the whole chain (camera, bridge, odometry, calibration) runs on any PC.

## How good is it? (at a glance)

Measured in the simulation against Gazebo's exact ground truth (`make eval`, real Isaac ROS 3.2 detector, camera 4 m up, 12 cm tag,
drone at 1 m, one drone flying on the camera odometry). Error = AprilTag position minus Gazebo position:

| Case | Horizontal RMS | Horizontal p95 / max | z RMS | Yaw RMS | Rate | Longest gap |
|---|---|---|---|---|---|---|
| **Hovering** (static, 10 s per corner at 0 m amplitude) | **0.7 mm** | 1.0 / 1.4 mm | 11.0 mm | 0.12° | 20 Hz | 0.14 s |
| **Moving** (2 laps of a 2 m square, up to 1.0 m/s) | **5.4 mm** | 7.7 / 59.8 mm | 11.1 mm | 1.14° | 20 Hz | 0.63 s |

![hovering: AprilTag position and Gazebo position over time, and the error](docs/eval_static_vs_moving/static-hover/position.png)
![moving: AprilTag position and Gazebo position over time, and the error](docs/eval_static_vs_moving/moving-square/position.png)

In each picture the grey line is Gazebo, the dots are the camera, and the bottom panel is the error (solid: 3D, dashed: horizontal). Reading them:
the camera follows Gazebo to a few millimetres in x and y, **z is the weakest axis** (about 11 mm: it comes from the apparent size of the tag),
and moving costs about 8x in horizontal error and 10x in yaw. The one big excursion of the moving run (60 mm, 130 mm in 3D, 15° in yaw, a 0.63 s gap just above
the 0.6 s acceptance limit) is a single event: the drone overshoots the corner at (-1.1, 1.0) m, 1.5 m from the camera axis, while it yaws; the detector
then returns a few bad poses and loses the tag. It was not investigated further. How to reproduce, and what every file is: [section 9](#9-evaluation-camera-odometry-against-gazebo-ground-truth).

## Quick start

**Simulation: watch the tags detect the drones.**

```bash
make sim_with_camera 2                      # terminal 1: Gazebo, 2 drones with a tag each, the overhead camera, Isaac ROS detector
make dev                                    # terminal 2:
ros2 topic echo /tag_detections --once      #   the detector's output: tag ids 1, 2, corners (px), pose in the camera frame
ros2 topic hz /drone1/odom                  #   odometry made from the camera, 25-30 Hz
ros2 run rqt_image_view rqt_image_view /ceiling_cam/color/image_raw    #   the camera image: the tags are the black squares
```

**Real camera, no drones (bench test):** `make apriltag TAGS=2` prints where tag 1 and tag 2 are in the world.
**Real drones:** `make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 ODOM=apriltag` (section 5).
**Does it all work:** `make check` (headless, one verdict). **How good is it:** `make eval 4` (graphs, section 9).

## 1. Set up

The full checklist of what you have to do yourself (GPU in Docker, udev rules, camera mount, printing the tags, calibration
file, private ROS domain) is in [src/magis_bringup/README.md](../magis_bringup/README.md#things-you-need-to-do-yourself-checklist).
The steps in short:

1. **Docker image** (once; ROS 2 Humble, Gazebo 11, Isaac ROS 3.2, RealSense driver, ~15 GB):
   `make docker && make build`. (`make docker WITH_ISAAC=0` builds a small image with no CUDA / Isaac /
   RealSense, enough for `make sim_without_cam`.)
2. **NVIDIA GPU in Docker.** Install `nvidia-container-toolkit` on the host, then
   `sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker` and check
   `docker run --rm --gpus all magis-sim:humble nvidia-smi`. Driver 560 or newer (CUDA 12.6).
   `make` detects the GPU by itself (`GPU=auto`); it tells you what is missing if it can't find one.
   (Without it the simulation still renders the camera on the CPU, real-time factor about 0.9 at 1280x720 on a laptop.)
3. **RealSense on the host** (real camera only): install the librealsense udev rules
   (`99-realsense-libusb.rules`, from the librealsense repo, then `sudo udevadm control --reload-rules && sudo udevadm trigger`)
   and plug the D435i into a **USB 3** port with a USB 3 cable. The container reaches the camera through
   `/dev/bus/usb` and works with hot-plugging.
4. **Tags.** Print **tag36h11**, ids **1..N** (tag *k* = drone *k*), the black square exactly **12 cm** (`TAG_SIZE`), on matte
   white paper **with a white margin of at least 1 cell, 2 cells (3 cm) better**, and tape each flat on the drone's shell, **top edge
   towards the nose**. 12 cm is not arbitrary: from a camera 4 m up it is 28 pixels wide, and the Isaac ROS detector found nothing
   at 8 cm (19 pixels). A tag that small is at the edge of what can be decoded at all (2.3 pixels per cell): the OpenCV fallback
   decodes it or not depending on the sub-pixel phase of the cells on the pixel grid (it lost a drone sitting exactly on the image
   centre; it now retries small candidates on an upscaled crop, `tag_detect.py`). The simulated drones carry the same tags
   (`magis_gazebo/models/magis_x2/materials/textures/`, ids 0..9).

## 2. The simulation: `make sim_with_camera`

```bash
make sim_with_camera 4                       # 4 drones, camera 4 m above the arena centre looking down
make sim_with_camera 4 CAM_HEIGHT=3.0        # your height, metres
make sim_with_camera 10 CAM_YAW=1.5708       # 10 drones: long image side along the grid (x)
make sim_with_camera 2 CAM_RES=640x480x30 CAM_XY="0.5 0"
```

`sim.launch.py odom_source:=apriltag` (this is what the make target runs) does this on top of the usual
drones: spawns the camera model `magis_gazebo/models/overhead_camera` at the requested pose (a D435i colour
camera: 1280x720, 69° HFOV, from `config/d435i.yaml`), puts a tag on every drone, includes
`apriltag.launch.py source:=sim`, and starts `error_monitor`. `/droneK/odom` then comes from the tags. Ground
truth stays on `/droneK/gz/odom`, and `error_monitor` prints the difference every 5 s:

```
[error_monitor] drone1: 303 samples  RMS xyz 11.4 2.2 72.2 mm, yaw 0.00 deg | max xy 14.0 mm
```

**What accuracy to expect** (hover and moving side by side with graphs: *How good is it?* at the top). Measured in this simulation, headless (`make eval 2`), camera 4 m up, 12 cm tags, two drones flying
laps at 1 m on the camera odometry, against Gazebo truth, with the **real Isaac ROS 3.2 AprilTag detector** (VPI CPU backend,
RTX 3050): about **4 mm horizontal RMS** (95 % of the time under 7 mm, worst 19 mm), **12 mm in z**, **0.8° in yaw**, 23 Hz, longest gap
0.14 s, no time-stamp offset. The OpenCV fallback (`DETECTOR=cpu`) gives the same order (6 mm horizontal, 21 mm in z flying). Height (z) is
always the weakest axis of a single camera: it comes from the size of the tag in the image, so a 1 % size error is 4 cm at 4 m,
and it grows when the drone is far from the camera (60 mm sitting on the ground, 4 m away, with the fallback). The error also
grows towards the edge of the view. A flight in the closed loop (arm, `take_off`, `cmd_pos`, land, all on the camera odometry)
reached the commanded points within 3 cm. These are best-case numbers of an ideal camera (see *Limits of the simulation*); the
detector's accuracy on the real camera has to be measured with the real camera.

Then fly as always (`make dev`; `arm`, `take_off`, `cmd_pos`... see the main README), the controller
uses the camera odometry. Check that it works first:

```bash
ros2 topic echo /tag_detections --once        # ids of the tags the detector sees
ros2 topic hz /drone1/odom                    # ~ camera rate (30 Hz)
ros2 run rqt_image_view rqt_image_view /ceiling_cam/color/image_raw    # what the camera sees
```

**What `make sim_with_camera` starts** (beside the drones' own SITL, `magisros` and the Gazebo physics, which are the same as without camera):

| Process | What it does | Topics |
|---|---|---|
| Gazebo camera `ceiling_cam` | the simulated D435i, 4 m up, looking down | publishes `/ceiling_cam/color/image_raw`, `.../camera_info` |
| `static_transform_publisher` (2) | `world -> ceiling_cam_link` (the camera pose) and the optical frame below it | TF |
| `apriltag_container` (Isaac ROS) | `RectifyNode` + `AprilTagNode` on the GPU (`detector:=cpu`: `cpu_detector` instead) | `.../image_rect`, `.../camera_info_rect`, **`/tag_detections`** |
| `tag_bridge` | tag pose in the camera -> drone body pose in the world (tag id *k* = drone *k*), outlier gate, status line | **`/droneK/tag_pose`** |
| `magis_mocap` (`source:=pose`) | pose -> odometry with a filtered velocity | **`/droneK/odom`**, `/droneK/pose`, TF `world -> droneK/base_link` |
| `error_monitor` | camera odometry against Gazebo's truth (`/droneK/gz/odom`), every 5 s | log |

At start the log shows `overhead D435i 1280x720@30 ... looking down; tag size 0.120 m`, then `tag_bridge: drone1: not seen` for a few seconds until the
first frames have gone through the detector, then `drone1: x -0.485 y 0.000 z 0.009 yaw 0.1 deg` (the pose the tag gives the drone), and
`error_monitor` lines with the error against the truth. To start the same pieces from your own swarm manager see `magis_bringup` README, section 4.

**Coverage.** The D435i colour camera is 69° x 42° (16:9). A drone `d` metres below the camera is seen in
a window `1.39 d` wide and `0.78 d` high: at the default 4 m with the drone at 1 m (`d` = 3 m) that is
4.2 x 2.3 m. The wide side is along world y (`CAM_YAW=1.5708`: along x). The spawn grid is 1 m apart and spreads
along x first, so the default covers 4 drones comfortably; with `CAM_YAW=1.5708` even 10 fit (the outer tags close to
the edge of the view: lower accuracy there). Higher cameras see more but each tag gets fewer pixels.
The tag must be big enough in the image: with the default 12 cm tag it is 28 pixels wide from 4 m (`924 x 0.12 / 3.96`) and 37 pixels
with the drone at 1 m. **Isaac ROS did not detect an 8 cm tag (19 pixels) at all** in the simulation, and 12 cm is detected in every
frame: for another camera height or resolution keep the tag at least ~25 pixels wide (`hardware.yaml` `apriltag.size` in the
simulation, `TAG_SIZE` for the real camera). A drone outside the window has no odometry: after
`odom_timeout` (0.3 s) `magis_control` releases the sticks and the firmware just holds altitude.

## 3. The real camera, without drones: `make apriltag`

Test the tag system on the bench: plug in the D435i, hang it (or hold it) above the tags, then

```bash
make apriltag                     # tag id 1, camera 4 m above the world origin, looking down
make apriltag TAGS=3 CAM_HEIGHT=2.0
```

It starts the RealSense driver (colour stream only, USB bandwidth stays low), the Isaac pipeline, `tag_bridge`
and `magis_mocap`, and every 2 s prints where each tag is in the world:

```
[tag_bridge] drone1: x 0.412 y -0.138 z 0.032 yaw 91.3 deg | other tags seen: 5
```

`drone1` is tag 1 (the position is that of the drone's body origin, i.e. 32 mm under the tag centre).
Other tags are listed but ignored. The same topics exist as with drones: `/drone1/odom`, `/drone1/pose`, TF
`world -> drone1/base_link`, so you can watch the tag move in `rviz2`. Useful variations:

```bash
make apriltag CAM_RES=640x480x60          # any colour mode of the datasheet (section 7); a wrong one is refused with the list
make apriltag CAM_SERIAL=845112070123     # several RealSense plugged in
make apriltag ARGS="level_only:=false"    # full tag orientation instead of position + yaw only
```

**The camera pose.** Without calibration the launch assumes the camera is `CAM_HEIGHT` m above the world
origin, looking straight down, image "up" = world +x. For real positions of real drones give it your camera
calibration file (next section).

**D435i calibration.** The driver publishes the factory calibration stored in the device (`camera_info`,
intrinsics and the colour-to-body extrinsics as TF) and the pipeline uses exactly that, there is nothing to
calibrate for the lens. To make the *simulated* camera match your unit: with `make apriltag` running,
`make camera-dump` writes your unit's `fx, fy, cx, cy` for the current mode into `config/d435i.yaml`.

## 4. Camera pose: your calibration file

The pipeline needs the camera's pose in the world (`world -> ceiling_cam_link`). Two ways to give it:

1. **Just the height** (default): the camera is `CAM_HEIGHT` m above the world origin (default 4 m), looking
   straight down, image "up" = world +x. Adjust with `CAM_HEIGHT`, `CAM_XY="x y"`, `CAM_YAW=rad`.
2. **A calibration file of yours** (use this for real positions of real drones): a YAML with the pose of
   `ceiling_cam_link` in the world,

   ```yaml
   xyz: [0.12, -0.05, 3.94]          # metres
   rpy: [0.0, 1.5707963, 0.0]        # radians, ROS convention (R = Rz(yaw) Ry(pitch) Rx(roll)); pitch +90 deg = looking down
   ```

   `ceiling_cam_link` is the RealSense `camera_link` convention (x forward along the optical axis, y left, z up). Put the
   file at `~/.magis/sitl/camera_calibration.yaml` and `make apriltag` / `make real ODOM=apriltag` use it
   automatically, or point to it anywhere inside the workspace or `~/.magis/sitl`: `make apriltag CALIB=path/to/file.yaml`
   (launch argument `calibration_file:=`). It wins over `CAM_HEIGHT` / `CAM_XY` / `CAM_YAW`; delete it (or point `CALIB` to a
   file that does not exist) to go back to the height. If your calibration gives the pose of the camera's *optical*
   frame (x right, y down, z forward), convert it first: `T_link = T_optical * inv(T_link_optical)`, where the optical
   frame is `rpy = (-90 deg, 0, -90 deg)` from the link.
   Check it against reality: put a drone (or a tag) at a measured point; `/droneK/pose` should agree.

A camera pose is only as good as the calibration behind it: 1° of camera tilt is already 7 cm on the floor at 4 m.
The lens itself needs no calibration here (section 3: the device's factory calibration is used).

## 5. Real drones: `make real ODOM=apriltag`

**Before the first flight** (the setup checklist in section 1 and in the `magis_bringup` README, section 2, covers the one-off steps):

1. The D435i on a **USB 3** port, mounted overhead **looking straight down**, high enough to see every drone for the whole flight
   (4.2 x 2.3 m at 4 m, section 2); the host udev rules installed; GPU in Docker (or `DETECTOR=cpu`).
2. A **12 cm tag36h11 tag** with the drone's number (ids 1..N) taped flat on each Pluto, nose up, on white paper with a margin.
3. `make apriltag TAGS=N` with a tag in view: it prints the world position of each tag every 2 s. Move a tag by hand and check the
   numbers follow; put one at a point you measured and check x, y. (Optional: your camera calibration file, section 4.)

**Then:**

```bash
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 ODOM=apriltag CAM_HEIGHT=4.0
```

In one container this starts one `magisros` per Pluto (drone1 = the first address, drone2 = the second, ...), the RealSense driver (colour
stream only), the Isaac ROS detector, `tag_bridge` and `magis_mocap`: `/droneK/odom` now comes from the camera and everything else is as
with mocap (`ODOM=mocap`, the default, is unchanged). The options are the ones of section 6 (`CAM_HEIGHT`, `CAM_XY`, `CAM_YAW`, `CALIB`,
`CAM_RES`, `CAM_SERIAL`, `TAG_SIZE`, `DETECTOR`, `ISAAC_BACKENDS`). In a second terminal: `make dev`, then the same sequence as in simulation
(`control.launch.py` without `use_sim_time`, `arm`, `take_off`...). If it does not come up: `ros2 topic hz /ceiling_cam/color/image_raw` (camera),
`ros2 topic echo /tag_detections --once` (detector), the `tag_bridge` status line (which drone is `not seen`), and the troubleshooting table. Notes: the camera runs at 30 Hz and the velocity is estimated by differencing (low-pass
`velocity_lpf_hz`, 5 Hz), so the controller sees a little more lag and noise than with mocap: lower
`max_vel_xy` first if it oscillates. The camera must see the tag all the time, don't fly out of view.

## 6. Parameters

`ros2 launch magis_apriltag apriltag.launch.py` arguments (the make variables map to them):

| Argument | Default | What |
|---|---|---|
| `source` | `realsense` | `realsense` (USB camera) or `sim` (Gazebo camera) |
| `detector` | `isaac` | `isaac` (Isaac ROS AprilTag, GPU) or `cpu` (OpenCV fallback, any PC; `DETECTOR=cpu`) |
| `count` | `1` | drones = tag ids 1..count |
| `camera_height` | `4.0` | m above the world, camera looking down (`CAM_HEIGHT`) |
| `camera_xy`, `camera_yaw` | origin, 0 | camera position over the world, turn about the vertical (`CAM_XY`, `CAM_YAW`) |
| `calibration_file` | none | your camera pose YAML (`xyz`, `rpy`, section 4) (`CALIB`); wins over height / xy / yaw |
| `cam_pose` | none | `'x y z roll pitch yaw'` of `ceiling_cam_link`; wins over everything (the simulation uses it) |
| `resolution` | `1280x720x30` | colour stream WxHxFPS, one of the datasheet modes (section 7) (`CAM_RES`) |
| `serial_no` | any | D435i serial number (`CAM_SERIAL`) |
| `tag_size` | `0.12` | edge of the black square, m (`TAG_SIZE`) |
| `backends` | `CPU` | Isaac detector backend (VPI): `CPU` or `CUDA` (`ISAAC_BACKENDS`); see *Isaac ROS: what was measured* |
| `tag_frame_rotz` | auto | deg, how far the detector's tag frame is turned about the tag's z axis from the convention of `core.py`: 180 for `isaac`, 0 for `cpu` (measured) |
| `tag_offset` | `0 0 0.032` | tag centre in the drone body frame, m |
| `level_only` | `true` | position + yaw from the tag, roll = pitch = 0 |
| `flip_tag_z` | `false` | the detector reports the tag z axis OUT of the tag (see Troubleshooting) |
| `odom` | `true` | also start `magis_mocap` (odometry topics) |
| `velocity_lpf_hz` | `5.0` | velocity filter of `magis_mocap` |

Nodes: `tag_bridge` (detections to `/droneK/tag_pose`, status line, outlier gate `max_jump_m` 0.5 m),
`camera_info_dump`, `cpu_detector` (fallback), `error_monitor` (simulation: error against Gazebo truth).
Math (frames, the pose chain, calibration solve, gate): `magis_apriltag/core.py`, unit tests in `test/`
(`make test`).

**Frames.** `world` is ENU (z up, the frame of `cmd_pos`). `ceiling_cam_link` follows the RealSense
`camera_link` convention (x forward along the optical axis, y left, z up); with the camera looking down
(pitch +90°, the default) image "up" is world +x and image "right" is world -y. The detector reports tag poses
in the optical frame (x right, y down, z forward). The tag frame is x right, y down, z into the tag; the tag lies flat
on the drone with its top edge towards the nose, which gives the fixed tag-to-body rotation `R_TAG_BODY`.

## 7. The camera: datasheet facts

From the *Intel RealSense D400 Series Product Family Datasheet*, document 337029-009 (June 2020), which is what the
configuration files and defaults here are checked against (`test/test_camera_config.py`):

| | D435i colour camera | Datasheet |
|---|---|---|
| Sensor | OmniVision OV2740, discrete colour ISP, 1920 x 1080 active pixels, 16:9 | Table 3-16 |
| Optics | f/2.0, focal length 1.88 mm, fixed focus | Table 3-16 |
| Field of view | **69.4° (H) x 42.5° (V) x 77° (D)** | Table 3-16 |
| Shutter / distortion | **rolling shutter**, distortion <= 1.5 % | Table 3-16 |
| Colour modes (WxH @ fps) | 1920x1080 @ 6/15/30, 1280x720 @ 6/15/30, 960x540 and 848x480 and 640x480 and 640x360 and 424x240 @ 6/15/30/60, 320x240 and 320x180 @ 6/30/60 (YUY2) | Table 4-2 |
| Body | 90 x 25 x 25 mm, **72 g** (the Pluto weighs 60 g: the camera cannot ride on it, hence overhead) | Table 3-44 |
| IMU (D435i) | 6 DoF, accelerometer +-4 g at 62.5 / 250 Hz, gyroscope +-1000 deg/s at 200 / 400 Hz; not used here (the driver is started with the IMU off) | Table 4-16 |

Consequences: the default `1280x720x30` is a valid mode; `1280x720x60` is not (colour at 720p tops out at 30 fps) and
is refused. The simulated camera uses the pinhole intrinsics that follow from 69.4° x 42.5° at the chosen resolution
(`config/d435i.yaml`: fx = 924.3 at 1280x720); the 4:3 modes (640x480) are not in the datasheet, their entry is an
estimate. On the real camera the factory calibration of your unit is used, not these numbers.

## 8. Limits of the simulation

The simulated camera is an ideal pinhole: no lens distortion (the real one has up to 1.5 %, which Isaac's Rectify node
removes with the device's calibration), a global shutter (the real one is rolling: fast drones are skewed in the
image), no sensor noise, constant lighting, and tags rendered with clean, filtered edges. So the accuracy above is
a best case: the real error is larger, mostly in z, and a moving drone adds latency (one frame, 33 ms, plus the
`velocity_lpf_hz` filter). Use the simulation to test the whole chain and the controller, and `make apriltag` with the
real camera to find your real numbers.

## 9. Evaluation: camera odometry against Gazebo ground truth

Scripts that take the exact pose of every drone from Gazebo (`/droneK/gz/odom`, the physics engine's own state, no noise) and
compare it with what the camera pipeline publishes (`/droneK/odom`: camera, detector (Isaac ROS), `tag_bridge`,
`magis_mocap`), then print the numbers and draw the graphs.

```bash
make eval 4                       # everything in one command: 4 drones, Isaac ROS detector, camera 4 m up
make eval 4 DETECTOR=cpu          # same with the OpenCV fallback detector (no GPU in Docker needed)
make eval 4 CAM_HEIGHT=3 EVAL_LAPS=3 EVAL_AMPL=0.4 EVAL_ALT=1.2     # camera height, laps, size of the square, flight height
```

`make eval` (script `eval_run`) starts the simulation with the camera, waits until every drone is connected and has camera
odometry, starts the position controllers, records, then arms all drones, takes off, flies laps of a small square around the
spawn point (all drones at once) and lands, stops everything, and writes the report. **The drones fly on the camera odometry**,
which is what is being tested; Gazebo's truth is only recorded. Moving drones matter: a drone sitting on the ground does not
show the lag of the camera or the growth of the error towards the edge of the view.

**Static against moving.** The same command measures both: `EVAL_AMPL` is the half side of the flown square (m), `EVAL_DWELL` the hold time at
each corner (s). With amplitude 0 the drone takes off and hovers; with a real square it moves.

```bash
make eval 1 EVAL_AMPL=0   EVAL_LAPS=1 EVAL_DWELL=10 EVAL_NAME=static-hover    # static: hover at the spawn point, ~40 s
make eval 1 EVAL_AMPL=1.0 EVAL_LAPS=2               EVAL_NAME=moving-square   # moving: 2 laps of a 2 m square
```

Results of exactly these two commands (2026-11-09, Isaac ROS CPU backend, ROS_DOMAIN_ID=41) are kept in
[docs/eval_static_vs_moving](docs/eval_static_vs_moving) (`position.png`, `error_time.png`, `error_range.png`, `summary.md`, `summary.json` of each run), and
the table is at the top of this page. A hover is not perfectly still: the controller wanders a few centimetres, which is what the graph shows.
The error is still measured sample by sample against the truth, so the wander does not enter the numbers.

Already running a simulation and flying it yourself? Record it, and analyse later (or again, e.g. with another threshold):

```bash
make sim_with_camera 4            # terminal 1
make eval-record 4 DURATION=60    # terminal 2: records 60 s of simulation time, then stops
make eval-report                  # analyse the newest run (EVAL_RUN=<folder> for another one)
```

Results go to `~/.magis/sitl/eval/<time>/` (print the folder's path with `ls ~/.magis/sitl/eval`):

| File | What |
|---|---|
| `summary.md` | the table below, per drone and over all drones, flying and all samples |
| `summary.json` | the same numbers for scripts (RMS, bias, std, p95, max of x, y, z, horizontal, 3D, yaw; rate, gaps; best time shift) |
| `trajectories.png` | top view: truth (line) and camera estimate (dots), and where the camera axis is |
| `position.png` | **x, y, z against time, Gazebo (grey line) and AprilTag camera (dots), and the position error below**: the one picture to look at first |
| `timeseries.png` | x, y, z, yaw against time, truth and estimate |
| `error_time.png` | error against time (x, y, z, yaw): drifts, jumps, lost tags show up here |
| `error_dist.png` | histogram of the horizontal error and the cumulative distributions (horizontal and z): "95 % of the time better than ..." |
| `error_range.png` | error against the distance from the camera axis and against the altitude, with the RMS per bin: where the error grows |
| `lag.png` | horizontal RMS error against a time shift of the truth: how late the camera estimate is (best shift marked) |
| `est.csv`, `truth.csv`, `meta.json` | the raw recording (`drone,t,x,y,z,yaw,vx,vy,vz`, ROS time of the message headers), how it was recorded |
| `sim.log`, `flight.log`, `controller_*.log`, `recorder.log` | what each process said |

**An example** (`make check`'s camera test: 2 drones, 12 cm tags, real Isaac ROS detector; the files are in [docs/eval_example](docs/eval_example)):

![top view: truth and camera estimate](docs/eval_example/trajectories.png)
![where the error grows](docs/eval_example/error_range.png)

**Definitions.** error = estimate - truth, in the world frame, at the estimate's own time stamps (the truth, 100 Hz, is
linearly interpolated there; yaw is unwrapped first). *Bias* is the mean error (a constant offset), *std* the scatter around
it, *RMS* the two together. *Horizontal* is `sqrt(ex^2 + ey^2)`. *Flying* means the truth altitude is above 0.5 m
(`--airborne-z`, `ros2 run magis_apriltag eval_report <folder> --airborne-z 0.3`); *all samples* include the drone sitting on the
ground, the worst case (farthest from the camera). *Rate / max gap* are of the estimate: a gap is the camera not seeing the tag.
*Best lag* is the time shift of the truth that fits the estimate best: negative means the estimate is late (shows the past).
The estimate carries the time stamp of the camera image, so a lag here is a stamp offset or the processing of the pipeline
as seen by the stamps, not the delay that the controller sees on top of it.

**As a pass / fail test.** `make eval 2 EVAL_CHECK=1` (and `make check`, which also runs the controller test) judges the
flying samples against acceptance limits (`evaluation.ACCEPT`): horizontal RMS < 30 mm and max < 100 mm, z RMS < 80 mm, yaw RMS < 3°,
at least 15 Hz and no gap above 0.6 s. The exit code is the verdict; the table is in `check.md`.

**What it can and cannot tell.** The simulation is an ideal camera (no noise, no distortion, global shutter), so these are
best-case numbers and a regression test for the pipeline: if a change makes them worse, it made the pipeline worse.
The Isaac ROS detector's accuracy on the real camera has to be measured with the real camera, e.g. against a motion capture
system or a drone placed at measured points (`make apriltag` prints the positions).

## 10. Isaac ROS: what was measured

Running the real Isaac ROS 3.2 AprilTag pipeline (RTX 3050, Docker with the NVIDIA runtime) against Gazebo's truth in this simulation
found four things, each of which is now handled:

| Finding | Evidence | What the code does |
|---|---|---|
| **Isaac's tag frame is ours turned 180° about the tag's z axis** | for a drone with its nose up it reports `R = diag(-1, -1, 1)` (we expect the identity) and lists the corners starting at the bottom right; uncorrected, the yaw is off by 177-180° and the controller spins the drone | `tag_bridge` parameter `tag_frame_rotz_deg`, set to 180 for `detector:=isaac` by the launch file; unit test `test_isaac_tag_frame_turned_by_pi_is_corrected` |
| **A tag under ~25 px is not detected** | 8 cm (19 px at 4 m): 164 detection messages, none with a tag. 12 cm (28 px), 16 cm, 24 cm: every frame | default tag 12 cm; the README sizing rule above |
| **The `CUDA` backend is biased and drops frames** | corners are whole pixels (a 12 cm tag's edges are exactly 27.0 px, truth 28.0): depth 4.108 m against a true 3.959 m (3.8 % too far); 14-16 Hz with gaps up to 0.37 s, over the controller's 0.3 s timeout: the drones never flew | default backend `CPU` (`ISAAC_BACKENDS`): depth 3.951 m (0.2 %), 23 Hz, gaps 0.14 s |
| **The detector loses tags that the plain OpenCV decoder also loses** | tag exactly on the image centre, 18.7 px: found as a square, not decoded | OpenCV fallback retries small candidates on an upscaled crop; for Isaac the cure is a bigger tag |

Same flight, 12 cm tags, 2 drones, headless, drones on the camera odometry (`make eval 2 HW=...`):

| Isaac backend | flying samples | rate | longest gap | horizontal RMS | z RMS | yaw RMS | flight |
|---|---|---|---|---|---|---|---|
| `CPU` (default) | 1253 | 23 Hz | 0.14 s | 3.6 mm | 11.7 mm | 0.8° | completed |
| `CUDA` | 17 | 14-16 Hz | 0.37 s | (unusable) | (unusable) | (unusable) | failed: `odom lost`, never reached the altitude |

(The `CUDA` backend of VPI is the one made for the Jetson; the `CPU` one runs on the host and was both the more accurate and the more
reliable here. If your GPU runs `CUDA` better, `make eval 2 ISAAC_BACKENDS=CUDA` tells you in five minutes.)

## Troubleshooting

| Problem | Fix |
|---|---|
| `needs the NVIDIA GPU in Docker` | see *Set up* step 2; `docker run --rm --gpus all magis-sim:humble nvidia-smi` must work |
| `Failed to load library ... libnvvpi.so.3` (Isaac nodes) | the image predates the VPI fix: `make docker` again (the Dockerfile installs `libnvvpi3` from NVIDIA's repo) |
| `the D435i colour camera has no WxH@FPS mode` | `CAM_RES` is not a colour mode of the camera (section 7 lists them) |
| odometry of drones that are not yours, `TF_OLD_DATA` warnings by the thousand, odom at twice the expected rate | **another ROS 2 system on the same network and `ROS_DOMAIN_ID` is publishing `/drone1/...`** (a teammate's simulation on the lab network). Run yours isolated: `make sim_with_camera 4 ROS_DOMAIN_ID=41`, and `make dev ROS_DOMAIN_ID=41` for your shells |
| `make apriltag`: no camera / `No RealSense devices were found` | USB 3 port and cable; host udev rules (step 3); `lsusb | grep 8086` on the host shows `Intel Corp.` (D435i is `8086:0b3a`); replug, the container sees hot-plugged cameras |
| `/tag_detections` messages arrive but contain no tags (Isaac) | the tag is too small in the image (under ~25 px): bigger tag (`TAG_SIZE`, `apriltag.size` in `hardware.yaml`) or a lower camera; at 4 m the tag must be 12 cm |
| the yaw is 180° off | the detector's tag frame is turned from the convention: `tag_frame_rotz` (automatic: 180 for Isaac, 0 for the OpenCV fallback) |
| `make sim_with_camera`: the controller says `odom lost` right after take-off | the camera odometry has gaps over 0.3 s (`odom_timeout`): the Isaac `CUDA` backend does this (14-16 Hz, gaps up to 0.37 s); use the default `CPU` backend |
| camera starts but `/tag_detections` stays empty | the tag is too small in the image (aim for 20+ pixels per tag edge: lower the camera, use 1280x720, or print a bigger tag), out of focus, glare on glossy paper, or the wrong family (must be tag36h11). `TAG_SIZE` does not affect detection, only the scale of the positions |
| positions are scaled wrong (too near / too far) | `TAG_SIZE` is not the black square's edge; measure it |
| `no TF world -> ...` warning | the camera pose is published by the same launch file; start `apriltag.launch.py` / `make apriltag`, not the pieces |
| `tag N: its z axis points UP ...` warning | the tag lies flat but the detector uses z OUT of the tag: restart with `ARGS="flip_tag_z:=true"` (or `flip_tag_z:=true` on the launch file) |
| the yaw is off by 90° / 180° | the tag is mounted turned: its top edge must point to the nose; or the camera yaw is not what you think: check `CAM_YAW` / your calibration file |
| odometry jumps | `max_jump_m` rejected a wrong detection (the status line counts `jumps rejected`); two drones with the same tag; reflections |
| `make sim_with_camera`: the drones fly, `/droneK/odom` silent | the camera does not see the tag: `ros2 topic echo /tag_detections --once`; the drone is outside the window (coverage in section 2): raise `CAM_HEIGHT` |
| `make sim_with_camera`: black camera image / no GL | the Gazebo camera needs OpenGL: run from the desktop session (`xhost +local:`), with the GPU |
| `make camera-dump`: waiting for camera_info | needs `make apriltag` running in another terminal with the same `CAM_RES` |
