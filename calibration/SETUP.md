# Real-room calibration: ONE roof camera, step by step

Final setup: **one** external Logitech C920 laid flat against the roof of the 3 x 3 x 3 m room, in the centre, looking straight down.
A printed **chessboard** gives the lens (intrinsics); a **ChArUco board lying on the floor** gives the camera's exact position,
height, tilt and heading in the room's ENU frame, so `/droneK/odom_in` is metric ENU. Run everything from `calibration/` with
`python3 -I`. Tool details: [README.md](README.md).

World frame: origin on the floor at the **room centre**, x east (along the long image side), y north (image up), z up.
Decide and mark it first: tape a cross at the floor centre and an arrow toward +y.

## Contents

- [The camera: external Logitech C920 (1920x1080)](#the-camera-external-logitech-c920-1920x1080)
- [What you need](#what-you-need)
- [0. Install](#0-install)
- [1. Mount](#1-mount)
- [2. Lens calibration: the ROS 2 `camera_calibration` package (chessboard)](#2-lens-calibration-the-ros-2-camera_calibration-package-chessboard)
- [3. Camera pose and room height (A1 ChArUco board on the floor)](#3-camera-pose-and-room-height-a1-charuco-board-on-the-floor)
- [4. Run the detection: odometry of your markers](#4-run-the-detection-odometry-of-your-markers)
- [5. Check it](#5-check-it)

## The camera: external Logitech C920 (1920x1080)
Everything runs at **1920x1080 MJPG 30 fps** (the defaults of `make aruco`, `make aruco_calib` and `locate_roof_camera.py`), focus locked at 0.
Find the camera with `python3 -I check_cameras.py` (the C920 is usually `/dev/video0`; the laptop's built-in webcam is another vendor, never use it)
and pass it as `CAM1=/dev/video0` (or install the udev rule for `/dev/cam1`). Markers of 40-60 mm: at 1080p (fx ~1360) a 40 mm marker is ~18 px
on the floor (3 m) and ~27 px at 1 m flight height, which the detector needs (>= ~16 px). (A 1280x720 camera would need `CAM_W=1280 CAM_H=720` and >= 6 cm markers; not the camera used here.)
Calibrate the lens first (step 2): the pose and height of step 3 use that lens.

## What you need
* Printed + glued flat on a rigid board (print at 100 %, check the 100 mm scale bar): `boards/chessboard_10x7_25mm_A4.pdf`
  and the **A1 ChArUco board** `boards/charuco_8x6_85mm_A1.pdf` (85 mm squares, ~25 px from the roof).
* Tape measure (+-2 mm), a table or box for a raised placement, steady light, `sudo apt install v4l-utils`.
* Measure the printed grid (cols x square) with calipers: pass it as `--square-mm` below.

## 0. Install
```bash
sudo apt install v4l-utils      # v4l2-ctl: locks the focus / exposure; lists cameras with: v4l2-ctl --list-devices
```

## 1. Mount
Roof, centre of the room, lens facing down, long image side along x (cable toward +x or -x, either: the calibration finds the heading).
Active USB cable. `python3 -I check_cameras.py` must list the Logitech; `--udev` prints the rule for `/dev/cam1`.

## 2. Lens calibration: the ROS 2 `camera_calibration` package (chessboard)
```bash
make aruco_calib CAM1=/dev/video0        # from the repo root; /dev/cam1 if the udev rule is installed
```
This starts the camera node (raw 1920x1080 images, focus locked) and the stock `cameracalibrator` window
(`ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025`, the printed 10 x 7-square chessboard, 25 mm).
* Hold the chessboard 0.3-1 m from the camera, flat. Move it until the X / Y / Size / Skew bars are all green and **CALIBRATE** lights up.
* Cover the image corners, vary distance, tilt the board up to 45°. Press **CALIBRATE** (wait), then **SAVE**; the terminal prints the
  reprojection error (want <= 0.5 px). Close the window: the result is copied to `~/.magis/cameras/cam1_c920.yaml`, which
  `cameras_real.yaml` (`intrinsics_file`) and step 3 read. Other board: `make aruco_calib CALIB_SIZE=8x6 CALIB_SQUARE=0.030`.
* The focus is locked (`focus_absolute`); never change it afterwards and fly with the same focus.
* No ROS / Docker? `python3 -I calibrate_intrinsics.py --camera 1 --install` does the same offline and writes the same file.

## 3. Camera pose and room height (A1 ChArUco board on the floor)
Board: `boards/charuco_8x6_85mm_A1.pdf` (8 x 6 squares of 85 mm = 680 x 510 mm; tiled A4 pages in `charuco_8x6_85mm_A1_tiles_A4.pdf`).
Glue it **flat** on a rigid board / the floor (print at 100 %; check the 100 mm scale bar) and measure the square size with calipers.
```bash
cd calibration
python3 -I locate_roof_camera.py --square-mm <measured>     # A1 board; picks the external Logitech, never the laptop webcam
```
It prints `USING /dev/videoN ... usb 046d:...` (check it is the external camera: `python3 -I check_cameras.py`; a laptop webcam shows
up as another vendor and is refused/warned) and opens a **live window** with the detected board corners ("board corners 35 / 35 OK").
Adjust the board until it says OK, press **SPACE** to capture (q aborts); `--no-preview` disables the window, `--device` overrides the camera.
The camera sees the board with its top edge in the direction you enter as heading: look at the window and enter the true heading.
1. Lay the board on the floor at the **room centre**, its top edge toward +y (image up). Tape a mark on its centre. Enter `0 0`, height `0`, heading `0`.
   Keep it flat and still; 15 frames are taken. **This one placement already gives the room height.**
2. Optional but recommended (tightens tilt and x, y from ~2 cm to a few mm): answer `y` and put the board on a table / box at ~1 m;
   enter its centre (x y) and the measured surface height.

The report starts with **ROOF HEIGHT (camera above the floor)** and the position / tilt / heading with 1-sigma, the reprojection RMS
(< 0.5 px good) and the differences from the nominal `cameras_real.yaml` (0, 0, 3.0). Result: `output/cameras_calibrated.yaml`
(position + full rotation + intrinsics) and `corner_grow_px` from the test marker on the sheet (pass `--marker-mm` = measured size).
Height comes from the board's size, so the caliper-measured square (`--square-mm`) matters: 0.5 % error in it is 1.5 cm of height.
`python3 -I locate_roof_camera.py --session <name> --solve-only --square-mm <v>` re-solves stored frames.

## 4. Run the detection: odometry of your markers
Markers: **custom 3x3 dictionary** (`MARKER_DICT=3x3`, the default), drone K carries marker **id K** (ids 1..10), printed 40-60 mm
(`boards/drone_markers_3x3_{4,5,6}cm_A4.pdf`). Measure every printed marker with calipers (a 1 % size error is a 1 % height error) and give the sizes
**per drone in mm**, in drone order:
```bash
make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40        # drone1 = 60 mm, drone2 = 50 mm, drone3 = 40 mm
make aruco 2 CAM1=/dev/video0 MARKER_CM=5                # or one size for all
```
`make aruco` starts the camera node (`CAMERA=false` if `make real` already runs it), the detector and the EKF in one container, and it uses
the calibration automatically: `calibration/output/cameras_calibrated.yaml` (camera position = room height, tilt, heading, intrinsics) and its
`corner_grow_px`. The first line it prints says which cameras file it took (`NOMINAL` = you have not calibrated yet; `CAMERAS_FILE=...` overrides).
Output, in the ENU frame of step 3 (origin = floor centre, z up):
```bash
ros2 topic echo /drone1/odom_in        # nav_msgs/Odometry: position (m), orientation, velocity; only while the marker is tracked
```
**Live plot** (map, x / y / z and roll / pitch / yaw over time, and the jitter): `make aruco_plot DRONES=1,2,3`, or add `PLOT=true` to `make aruco`. Adaptive filtering (quiet when the marker is still, agile when it moves) is on by default; more in
[../src/magis_aruco/docs/EKF.md](../src/magis_aruco/docs/EKF.md#3-noise-what-it-is-and-what-was-done). (a second terminal: `make dev`; `ROS_DOMAIN_ID` must match). Debug picture with the detections: `/cam1/debug/compressed`. `make real FCU=...` in
another terminal feeds the drones' `/droneK/odom` from it.

## 5. Check it
Put a drone (3x3 marker on top) on the floor on a taped point; `/drone1/odom_in` should read that ENU point within about 1 cm in x, y and z
(z = marker plane height above the floor, base_link is `marker_dz` = 32 mm below it). Raise it on a table of known height: z must follow.

**Origin a little off?** Rather than recalibrating, shift the output. Quickest: put the drone on the floor where the origin should be, level and facing the heading that
should be yaw 0, and run `make aruco_zero` (second terminal, same `ROS_DOMAIN_ID`): it then reads 0, 0, 0 and roll / pitch / yaw 0 (`DRONE=K` for another drone, `RESET=1` to undo;
not saved, the reply prints `WORLD_OFFSET=... ATT_OFFSET=...` for the next run). By hand: read its position `(x, y, z)` and run
`make aruco ... WORLD_OFFSET=x,y,z` (or live: `ros2 param set /aruco_ekf world_offset "[x, y, z]"`). Published position = calibrated − offset; it is not saved,
so pass it again next time. Likewise for the attitude: drone level and facing the heading that should be yaw 0, read roll / pitch / yaw and run
`make aruco ... ATT_OFFSET=roll,pitch,yaw` (deg; live: `ros2 param set /aruco_ekf attitude_offset_deg "[r, p, y]"`); this does not rotate positions.
How to run the live commands (second terminal, same `ROS_DOMAIN_ID`): [Changing the offsets while it runs](../src/magis_aruco/README.md#changing-the-offsets-while-it-runs). Roll / pitch on `odom_filtered` come from the marker's tilt and are only good to a few degrees with a 5-6 cm marker (yaw is far better).
If x, y are mirrored or rotated, the heading entered in step 3 was wrong: redo step 3. Redo steps 2-3 whenever the camera is moved or refocused.
