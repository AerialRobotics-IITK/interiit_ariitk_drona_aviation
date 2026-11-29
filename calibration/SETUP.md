# Real-room calibration: ONE roof camera, step by step

Final setup: **one** Logitech C920x laid flat against the roof of the 3 x 3 x 3 m room, in the centre, looking straight down.
A printed **chessboard** gives the lens (intrinsics); a **ChArUco board lying on the floor** gives the camera's exact position,
height, tilt and heading in the room's ENU frame, so `/ekf2/droneK/odom` is metric ENU. Run everything from `calibration/` with
`python3 -I`. Tool details: [README.md](README.md).

World frame: origin on the floor at the **room centre**, x east (along the long image side), y north (image up), z up.
Decide and mark it first: tape a cross at the floor centre and an arrow toward +y.

## What you need
* Printed + glued flat on a rigid board (print at 100 %, check the 100 mm scale bar): `boards/chessboard_10x7_25mm_A4.pdf`
  and a ChArUco board. **Use A2** (`boards/charuco_7x5_70mm_A2.pdf`, tiled A4 pages in `*_tiles_A4.pdf`; 70 mm squares are 32 px
  from the roof, 22 px in the corner of the floor). The A4 sheet is too small to pin the pose from 3 m.
* Tape measure (+-2 mm), a table or box for a raised placement, steady light, `sudo apt install v4l-utils`.
* Measure the printed grid (cols x square) with calipers: pass it as `--square-mm` below.

## 1. Mount
Roof, centre of the room, lens facing down, long image side along x (cable toward +x or -x, either: the calibration finds the heading).
Active USB cable. `python3 -I check_cameras.py` must list the Logitech; `--udev` prints the rule for `/dev/cam1`.

## 2. Lens (chessboard) - before mounting is easiest
```bash
python3 -I calibrate_intrinsics.py --camera 1 --install        # -> ~/.magis/cameras/cam1_c920.yaml
```
Hold the chessboard 0.3-1 m away, flat, cover the image corners, tilt it up to 45°. Wanted: reprojection RMS <= 0.35 px, all `[ok]`.
The focus is locked (`--focus`); never change it afterwards, and mount/fly with the same focus.

## 3. Camera pose (ChArUco board on the floor)
```bash
python3 -I locate_roof_camera.py --square-mm <measured>        # asks for each placement, captures, solves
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

### 3b. No tape measure: the board is the world (recommended)
```bash
python3 -I locate_roof_camera.py --board-is-world --board boards/charuco_8x6_85mm_A1.yaml --device /dev/video2
```
Type only the board thickness (and a table height if you use one). Placement 1: flat on the floor, roughly at the room centre, top edge of
the print toward where you want +y: its grid centre **becomes** the origin, its top edge +y, the floor z = 0. Then 4 or more floor
placements **anywhere, any heading**, near the corners of the picture (nothing typed: they are solved with the camera and pin its tilt),
and (recommended) one on a table at ~1 m (type its surface height). Report: RMS < 0.5 px, each solved placement and "its own plane ...
deg from the floor" (> 2 deg = not flat). Tested on rendered images: camera within 5 mm and 0.15 deg, placements within 1 cm.

## 4. Use it
```bash
make use real-camera; make camera; make drones FCU=...             # terminal 1: camera driver; terminal 2: the drone (magisros)
make aruco MARKER_CM=6.0 ARGS="cameras_file:=$PWD/calibration/output/cameras_calibrated.yaml corner_grow_px:=<value>"
```

## 5. Check it
Put a drone (3x3 marker on top) on the floor on a taped point; `ros2 topic echo /ekf2/drone1/odom` should read that ENU point within
about 1 cm in x, y and z. Redo steps 2-3 whenever the camera is moved or refocused.
