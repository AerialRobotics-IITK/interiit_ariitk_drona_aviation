# Real-room calibration: ONE roof camera, step by step

Final setup: **one** Logitech C920x laid flat against the roof of the 3 x 3 x 3 m room, in the centre, looking straight down.
A printed **chessboard** gives the lens (intrinsics); a **ChArUco board lying on the floor** gives the camera's exact position,
height, tilt and heading in the room's ENU frame, so `/droneK/odom_in` is metric ENU. Run everything from `calibration/` with
`python3 -I`. Tool details: [README.md](README.md).

World frame: origin on the floor at the **room centre**, x east (along the long image side), y north (image up), z up.
Decide and mark it first: tape a cross at the floor centre and an arrow toward +y.

## The camera: w200 (or a C920x)
The w200 (`/dev/video2`, usb 0620:0269) only offers MJPG 1280x720 @ 30 fps and has no focus control (fixed focus), so everything runs at 720p:
`make aruco_calib CAM1=/dev/video2` (CAM_W=1280 CAM_H=720 are the defaults; a C920x: `CAM_W=1920 CAM_H=1080`). At 720p use the **6 cm** marker
(`MARKER_CM=6`, A4 sheets in `boards/drone_markers_3x3_6cm_A4.pdf`): a 5 cm marker is only ~15 px at the floor and a drone on the floor is not seen
(simulation: drone 4 never detected); 6 cm tracks all drones, 11-22 mm. Calibrate the lens first: the true field of view of the w200 is not known.

## What you need
* Printed + glued flat on a rigid board (print at 100 %, check the 100 mm scale bar): `boards/chessboard_10x7_25mm_A4.pdf`
  and a ChArUco board. **Use A2** (`boards/charuco_7x5_70mm_A2.pdf`, tiled A4 pages in `*_tiles_A4.pdf`; 70 mm squares are 32 px
  from the roof, 22 px in the corner of the floor). The A4 sheet is too small to pin the pose from 3 m.
* Tape measure (+-2 mm), a table or box for a raised placement, steady light, `sudo apt install v4l-utils`.
* Measure the printed grid (cols x square) with calipers: pass it as `--square-mm` below.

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

## 3. Camera pose (ChArUco board on the floor)
```bash
python3 -I locate_roof_camera.py --square-mm <measured>      # --device /dev/video2; captures at 1280x720 (--width/--height)        # asks for each placement, captures, solves
```
Placements (it proposes these, you type the **measured** values; keep the board flat, still, fully visible):
1. board centre on the floor cross, top edge toward +y (heading 0), z = 0,
2. floor, centre about (+0.6, +0.4), turned 30°,
3. floor, centre about (-0.6, -0.4), turned -35°,
4. recommended: board on a table at the **flight height (~1 m)**, measure the surface height: pins height and tilt where the drones fly.

Read the report: reprojection RMS < 0.5 px; position 1-sigma of a few mm; "looks X deg from straight down toward heading H";
the differences from the nominal `cameras_real.yaml` (0, 0, 3.0) (> 20° means a wrong heading entry). Result:
`output/cameras_calibrated.yaml` (position + full rotation + intrinsics) and `corner_grow_px` from the 50 mm test marker.
`python3 -I locate_roof_camera.py --session <name> --solve-only` re-solves stored frames.
Accuracy rule of thumb: tape errors in the board position go 1:1 into the odometry offset (+-2 mm is fine); use >= 3 placements.

## 4. Use it
```bash
make real FCU=...                                                   # terminal 1: drone + camera
make aruco MARKER_CM=5.0 ARGS="cameras_file:=$PWD/calibration/output/cameras_calibrated.yaml corner_grow_px:=<value>"
```

## 5. Check it
Put a drone (3x3 marker on top) on the floor on a taped point; `ros2 topic echo /drone1/odom_in` should read that ENU point within
about 1 cm in x, y and z. Redo steps 2-3 whenever the camera is moved or refocused.
