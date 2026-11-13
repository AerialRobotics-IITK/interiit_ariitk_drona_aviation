# calibration: the roof camera and the room

**Doing it for real: [SETUP.md](SETUP.md)** (`calibrate_intrinsics.py --camera 1` = chessboard lens, `locate_roof_camera.py` = camera pose in ENU and the room height from the A1 ChArUco board lying on the floor; one placement is enough, a second on a table tightens tilt). The rest of this file describes the general (also two-camera) tools.

Everything to calibrate the one Logitech C920 roof camera of `magis_aruco` (the tools also handle a second camera, which the final setup does not use) lives in this folder, apart from the ROS packages.
Plain Python + OpenCV, no ROS, no Docker; it runs on the host (OpenCV 4.2 ... 5.x all work; on a machine with several
Python installs use `python3 -I script.py` to get the system OpenCV).

| File | What it does |
|---|---|
| `check_cameras.py` | Are the cameras there? Lists them, tells a C920 from a laptop webcam, grabs a frame, prints the udev line for `/dev/cam1` |
| `generate_chessboard.py` | The chessboard for the **intrinsics** (10 × 7 squares of 25 mm, A4) → `boards/*.png / .pdf / .yaml` |
| `generate_charuco.py` | The ChArUco board for the **environment**: **A4** by default (4 × 3 squares of 50 mm, with a 50 mm test marker on the sheet); `--preset a1` for a plotter-size 8 × 6 × 85 mm board |
| `calibrate_intrinsics.py` | Intrinsics of **one** camera (focal length, principal point, distortion), live or from images |
| `calibrate_environment.py` | Camera **poses in the room** (height, tilt, spacing), the marker size seen from there, and the detector's **corner bias** |
| `boards/` | The printable boards (generated, committed) |
| `output/` | Results: `camN_c920.yaml`, `cameras_calibrated.yaml`, reports, stored frames, check images |
| `tests/` | `python3 -I -m pytest -q tests` renders boards through a distorted camera and checks the tools recover the truth |

The cameras are not needed for the tests. Nothing here replaces the existing nodes: the results are files that
`magis_aruco` already reads.

## Contents

- [0. Install and check the hardware](#0-install-and-check-the-hardware)
- [1. Print the boards](#1-print-the-boards)
- [2. Intrinsics, one camera at a time](#2-intrinsics-one-camera-at-a-time)
- [3. The environment: where the cameras are, and what the marker looks like from there](#3-the-environment-where-the-cameras-are-and-what-the-marker-looks-like-from-there)
- [4. Order](#4-order)
- [Tests](#tests)

## 0. Install and check the hardware

```bash
sudo apt install v4l-utils      # v4l2-ctl: the tools use it to lock focus and exposure (recommended)
v4l2-ctl --list-devices         # shows the /dev/videoN of the camera
```

```bash
python3 -I check_cameras.py            # lists /dev/video*, vendor:product, serial; grabs a frame from each
python3 -I check_cameras.py --udev     # the 99-c920.rules lines with the serial numbers filled in
```

It needs **one external Logitech camera** (`046d:...`). A laptop's built-in webcam shows up as a different vendor and is not the
measuring camera; the tool says so (`locate_roof_camera.py` also refuses to pick it). Install the udev rule (`sudo cp`, then `sudo udevadm control --reload && sudo
udevadm trigger`) to get the fixed name `/dev/cam1`. `sudo apt install v4l-utils` lets the tools lock focus
and exposure through `v4l2-ctl` (without it they fall back to OpenCV's properties and print which controls they could set).

## 1. Print the boards

```bash
python3 -I generate_chessboard.py     # boards/chessboard_10x7_25mm_A4.pdf
python3 -I generate_charuco.py        # boards/charuco_4x3_50mm_A4.pdf  (--preset a1 | a2 | a3 for bigger paper)
```

* Print at **100 % / actual size** (no "fit to page"). The PDF page is the paper size, with a 100 mm scale bar: check it
  with a ruler. Glue **flat** on something stiff (glass, aluminium composite, MDF). A warped sheet ruins everything.
* The chessboard (A4) is for the intrinsics, held a few decimetres from the camera. The ChArUco board (A4 too) is for the
  room. A 50 mm square is only 17 px from 4 m and its marker cells under 2 px, too few to decode and locate the corners: **raise the sheet** (box, table,
  stool, pole) so it is 2 to 2.5 m from the cameras (z = 1.7 ... 2.0 m: markers decode up to ~2.5 m; nearer than that it leaves the
  image's short side) and use several heights.
  With an A1 print (`--preset a1`, 85 mm squares, 29 px from 4 m) it can lie on the floor.
* **Bigger boards from an A4 printer**: `--preset a3 | a2 | a1` also write `boards/<name>_tiles_A4.pdf`: the sheet cut into
  A4 pages (page 1 = assembly overview, then the tiles row by row). Print all pages at 100 %, cut off the printer margin and the
  strip beyond each dashed CUT line, glue every tile over its left / upper neighbour with the registration crosses (+) on top
  of each other, then glue the whole sheet flat on a rigid board and measure the grid with a tape (`--square-mm`).
  A3 = 2 × 2 tiles, A2 = 3 × 3, A1 = 4 × 4 (the A1 board is the one that can lie on the floor 4 m below the cameras).
* Measure what you printed with calipers / a tape: the grid (`cols × square`) and the 50 mm test marker. If it differs,
  pass `--square-mm` / `--marker-mm` below.
* The ChArUco ids come from `DICT_5X5_250`, so they can never be mistaken for a drone marker (`DICT_4X4_50`, ids 1..10, 40..43).

## 2. Intrinsics, one camera at a time

```bash
python3 -I calibrate_intrinsics.py --camera 1          # /dev/cam1 (or the first Logitech found); --device /dev/videoN to choose
python3 -I calibrate_intrinsics.py --camera 2
```

The camera is opened in the mode the system uses (1920 × 1080 MJPEG, 30 fps) with the **focus locked** (`--focus`, default 0 =
`aruco_camera_node`'s default). **The intrinsics only hold at that focus**: never calibrate with autofocus on, and fly with
the same focus. Hold the printed chessboard in front of the camera. A view is stored automatically when the board is found,
still, and different enough from the stored views; the overlay shows the 4 × 3 image cells that already have corners (green)
and what to do next. Cover the corners of the image, vary distance and tilt the board up to 45° (a board facing the camera
head-on cannot give the focal length). Keys: `q` finish, `c` store now, `u` undo, `a` auto on/off. 30 views take two minutes.

It then fits fx = fy, the principal point and k1 k2 p1 p2 (`--model radial2|standard|full`, `--free-aspect`), throws out
outlier views, cross-validates (fit on 4/5 of the views, test on the rest) and prints a verdict:

```
fx 1352.38  fy 1352.38  cx 950.02  cy 542.12  (1 sigma: f 0.97, cx 0.72, cy 0.68)
  [ok  ] reprojection RMS 0.061 px (<= 0.35 good, <= 0.6 acceptable)
  [ok  ] cross-validated RMS 0.061 px
  [ok  ] fx = 1352.4 px (nominal C920x 1360, -0.6 %)
  [ok  ] image coverage: 100 % of the 4x3 cells have corners
  [ok  ] 11 of 28 views tilted more than 20 deg (max 37 deg)
```

(that is the tool on rendered images; real cameras will not reach 0.06 px: below 0.35 px is good). Output:
`output/camN_c920.yaml` (the ROS camera_calibration format `magis_aruco` reads), `output/camN_intrinsics_report.json`, the stored
frames (`output/captures/`, re-run offline with `--images 'dir/*.png'`) and an undistortion preview. `--install` copies the
YAML to `~/.magis/cameras/`, where `cameras_real.yaml` looks for it (`intrinsics_file`). Warnings tell you what to fix
(coverage holes, too little tilt, an fx more than 4 % from the nominal 1360 px = another lens / crop / video mode).

## 3. The environment: where the cameras are, and what the marker looks like from there

World frame (as everywhere in `magis_aruco`): ENU, origin at the **centre of the floor**, x east along the long image side, y north, z up. First look at what to expect with the nominal layout:

```bash
python3 -I calibrate_environment.py plan                     # which corners / how many pixels per square each camera sees
```

Hold or fix the ChArUco sheet **flat, face up and level** (an A1 sheet may lie on the floor) and measure where its centre is. Then, for every
placement ("station") grab frames with the camera and, at the end, solve (`locate_roof_camera.py` does exactly this with the A1 board and one placement):

```bash
# A4 sheet held flat and level at 1.7 m above the floor at the room centre, top edge toward +y (heading 0)
python3 -I calibrate_environment.py capture --session room1 --station z170 --board-xy 0 0 --board-z 1.7
# the same sheet at 1.85 and 2.0 m, moved sideways and turned (measure the height of the sheet surface each time)
python3 -I calibrate_environment.py capture --session room1 --station z185 --board-xy 0.2 0.05 --board-z 1.85 --board-yaw 30
python3 -I calibrate_environment.py capture --session room1 --station z20 --board-xy -0.2 -0.05 --board-z 2.0 --board-yaw -35
python3 -I calibrate_environment.py solve   --session room1      # add --square-mm / --marker-mm if the print differs
```

`--board-xy` is the centre of the grid in metres, `--board-z` the height of the sheet's surface, `--board-yaw` the heading of
the sheet's top edge (0 = +y, 90 = −x). **Use at least three stations at different heights**: one flat board seen from 4 m
leaves the camera's tilt and position partly ambiguous (the tool warns; in the tests a single station was 6 cm off while
its own noise-based sigma said 1 cm; three stations were within 1 cm). The camera must see the whole sheet in every station;
the tool prints how many corners each found.

`solve` prints, per camera: the position (x, y, **z = height**), how far the optical axis leans from straight down and
toward which heading, the heading of the image's right side, the 1-sigma of all that, the reprojection RMS of the board corners
(< 0.5 px good), and the differences from the nominal `cameras_real.yaml`. Then (with two cameras only) their spacing, the
triangulation angle at the room centre (z = 0.2 / 1.0 / 1.8 m: this is what separates a depth error from a bias), how many pixels
the 50 mm drone marker has at z = 0 / 0.5 / 1.0 / 1.5 m over the room (the detector needs about 16), and the **corner bias**:

```
=== detector corner bias, measured on the test marker (id 1, 49.5 mm) ===
cam1 / box05   range 3.52 m: edge 19.0 px detected vs 19.3 px expected -> the detector loses 0.30 px
=> corner_grow_px = 0.30
   cam1: if corner_grow_px stayed 0, the depth of a drone at z = 0.5 / 1.0 / 1.5 m would be off by 150 / 95 / 55 mm
```

That bias is what limits the depth (z) accuracy of the camera odometry: the camera sees depth only through the marker's apparent
size, so every 0.1 px the detector loses is about 25 mm at 3 m. The 50 mm test marker on the sheet is detected with the same
detector the drones use and compared with where the ChArUco corners say it is. With stations at two or more different ranges
the tool also separates the corner bias from a print-scale error (`MARKER_CM`).

Results, written to `output/`:

* `cameras_calibrated.yaml`: position + full rotation + intrinsics + distortion per camera, and `marker.corner_grow_px`.
  Use it as the camera file: `make aruco 2 ARGS="cameras_file:=$PWD/calibration/output/cameras_calibrated.yaml corner_grow_px:=0.30"`
  (the same file works for `aruco_extrinsics`' refinement; `corner_grow_px` default is 0 on real cameras).
* `environment_report.txt`, `check_camN_<station>.jpg` (green = detected, red = reprojected: they must sit on each other).
* Write the measured marker size into `MARKER_CM` (`make aruco MARKER_CM=5.0`).

## 4. Order

1. `check_cameras.py` until the C920 is listed → (optional) udev rule → `/dev/cam1`, or use `--device /dev/video0`.
2. Print the chessboard and the A1 ChArUco board. 3. `make aruco_calib CAM1=/dev/video0` (or `calibrate_intrinsics.py --camera 1 --install`).
4. Mount the camera on the roof centre, then `python3 -I locate_roof_camera.py --square-mm <measured>` (A1 board, one placement; a second on a table tightens it).
5. `make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40`: it picks `output/cameras_calibrated.yaml` and `corner_grow_px` up itself. Repeat step 4 whenever the camera is touched.

## Tests

```bash
cd calibration && python3 -I -m pytest -q tests          # 14 tests, ~60 s; also run inside the Foxy image (OpenCV 4.2)
```

They render the generated boards through a lens with distortion, blur, noise and JPEG (`tests/synth.py`) and check that the
intrinsics are recovered (focal length 0.4 %, principal point 3 px), that the board-to-world convention matches a
first-principles derivation, that cameras 4 m up are placed within 1 cm and 0.25° from three stations, that a board entered
with the wrong heading is flagged, and that the corner-bias measurement behaves. They do not replace a run with the real cameras.
