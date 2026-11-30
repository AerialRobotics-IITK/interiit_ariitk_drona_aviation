# calibration: the roof camera and the room

**Doing it for real: [SETUP.md](SETUP.md)** (`calibrate_intrinsics.py --camera 1` = chessboard lens, `locate_roof_camera.py` = camera pose in ENU from a ChArUco board lying on the floor). The rest of this file describes the general (also two-camera) tools.

Everything to calibrate the two Logitech C920 / C920x of `aruco_detection` lives in this folder, apart from the ROS packages.
Plain Python + OpenCV, no ROS, no Docker; it runs on the host (OpenCV 4.2 ... 5.x all work; on a machine with several
Python installs use `python3 -I script.py` to get the system OpenCV).

| File | What it does |
|---|---|
| `check_cameras.py` | Are the cameras there? Lists them, tells a C920 from a laptop webcam, grabs a frame, prints the udev lines for `/dev/cam1` and `/dev/cam2` |
| `generate_chessboard.py` | The chessboard for the **intrinsics** (10 × 7 squares of 25 mm, A4) → `boards/*.png / .pdf / .yaml` |
| `generate_charuco.py` | The ChArUco board for the **environment**: **A4** by default (4 × 3 squares of 50 mm, with a 50 mm test marker on the sheet); `--preset a1` for a plotter-size 8 × 6 × 85 mm board |
| `calibrate_intrinsics.py` | Intrinsics of **one** camera (focal length, principal point, distortion), live or from images |
| `calibrate_environment.py` | Camera **poses in the room** (height, tilt, spacing), the marker size seen from there, and the detector's **corner bias** |
| `locate_roof_camera.py` | Pose of the **one** roof camera in the room's ENU frame from a ChArUco board lying on the floor (sections 3a, 3b; SETUP.md) → `cameras_calibrated.yaml` with `corner_grow_px` |
| `make mocap_extrinsics` | Not a script of this folder (it lives in `src/magis_mocap_udp`): camera pose in the **mocap frame** → `cameras_mocap.yaml` (section 4 below) |
| `boards/` | The printable boards (generated, committed) |
| `output/` | Results: `camN_c920.yaml`, `cameras_calibrated.yaml`, `cameras_mocap.yaml`, reports, stored frames, check images |
| `cam1_c920.yaml` | The lens calibration of the roof C920 (12 Nov 2026, 1920x1080, fx 1466 px), committed. The nodes read `~/.magis/cameras/cam1_c920.yaml`: on a new PC `mkdir -p ~/.magis/cameras && cp calibration/cam1_c920.yaml ~/.magis/cameras/`. Recalibrate if the focus or resolution changed |
| `cam1_pole.yaml` | The lens calibration of the Jetson pole camera (Arducam AR2034, 29 Nov 2026, 1920x1080, fx 1137.6 px, about 81 deg horizontal), committed. `camera_driver` mode `jetson` reads `~/.magis/cameras/cam1_pole.yaml`: on a new PC `mkdir -p ~/.magis/cameras && cp calibration/cam1_pole.yaml ~/.magis/cameras/`. Made with `make calibrate SIZE=7x5 SQUARE=0.032` (the square size was typed, not re-measured). Recalibrate if the lens, focus or resolution changes |
| `tests/` | `python3 -I -m pytest -q tests` renders boards through a distorted camera and checks the tools recover the truth |

The cameras are not needed for the tests. Nothing here replaces the existing nodes: the results are files that
`aruco_detection` already reads.

## 0. Is the hardware there?

```bash
python3 -I check_cameras.py            # lists /dev/video*, vendor:product, serial; grabs a frame from each
python3 -I check_cameras.py --udev     # the 99-c920.rules lines with the serial numbers filled in
```

It needs **two Logitech cameras** (`046d:...`). A laptop's built-in webcam shows up as a different vendor and is not one of
the two measuring cameras; the tool says so. Install the udev rule (`sudo cp`, then `sudo udevadm control --reload && sudo
udevadm trigger`) to get the fixed names `/dev/cam1`, `/dev/cam2`. `sudo apt install v4l-utils` lets the tools lock focus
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
`camera_driver`'s default (`usb.focus_absolute`)). **The intrinsics only hold at that focus**: never calibrate with autofocus on, and fly with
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
`output/camN_c920.yaml` (the ROS camera_calibration format `aruco_detection` reads), `output/camN_intrinsics_report.json`, the stored
frames (`output/captures/`, re-run offline with `--images 'dir/*.png'`) and an undistortion preview. `--install` copies the
YAML to `~/.magis/cameras/`, where `cameras_real.yaml` looks for it (`intrinsics_file`). Warnings tell you what to fix
(coverage holes, too little tilt, an fx more than 4 % from the nominal 1360 px = another lens / crop / video mode).

### 2a. With the ROS calibration window: `make calibrate` (Jetson pole camera or USB)

The same intrinsics with the ROS 2 `camera_calibration` GUI (live picture, X / Y / Size / Skew bars) on the camera of `camera_driver`, one command:

```bash
make calibrate                          # Jetson pole camera (UDP)  -> ~/.magis/cameras/cam1_pole.yaml
make calibrate MODE=usb                 # USB camera                -> ~/.magis/cameras/cam1_c920.yaml
make calibrate SIZE=9x6 SQUARE=0.025    # inner corners of the board, square side in METRES (these are the defaults)
```

* It starts the camera driver itself (`publish_raw`, `strict: false`, so it works before any calibration file exists), opens the window, and
  copies the result to `~/.magis/cameras/` when the window is closed. The old file is kept as `<file>.bak`. Run it from the desktop session
  (`DISPLAY`), not over plain ssh.
* **Stop `make camera`, `make cam_check` and `pole_viewer.py` first**: the Jetson UDP port 5600 has one receiver.
* `SIZE` counts INNER corners (a board of 10 x 7 squares is `9x6`), `SQUARE` is measured with a ruler, in metres (a wrong value only scales
  the translation, but wrong `SIZE` finds nothing).
* In the window: move the board until all four bars are green (all corners and the centre, tilted, near and far), press **CALIBRATE**
  (about a minute), then **SAVE** and close the window. Closing without SAVE writes nothing (the command says so). Do not press COMMIT.
* Restart `make camera` afterwards: the "no intrinsics_file: nominal fx" warning is gone and `camera_info` carries the new lens.
* The window is first a small 320x240 `display` window at the top-left until the first picture arrives; no picture at all = look at
  `/tmp/camera_driver.log` in the container (frames lost, fps).
* The raw topic `/real/camera/image_raw` is RELIABLE and decoded in its own thread in the Jetson driver (decoding in the UDP receiver thread
  once dropped the feed to 2 fps / 95 % lost, and a best-effort topic never reaches the calibration GUI). `/real/camera/image_raw/compressed`
  (what `make aruco` reads) is unchanged.
* Alternative without ROS: `experiments/jetson_camera_aruco/detect_stream.py calibrate=true` (its own window, 30 views automatic, writes
  `calibration/jetson_cam_intrinsics.yaml`, to copy to `~/.magis/cameras/cam1_pole.yaml`).
* The camera POSE (section 3) must be made again for the Jetson camera: another lens and another mounting (the picture is rotated by 90 degrees).

## 3. The environment: where the cameras are, and what the marker looks like from there

World frame (as everywhere in `aruco_detection`): ENU, origin at the **centre of the floor**, x along the breadth, y from cam1 to
cam2, z up. First look at what to expect with the nominal layout:

```bash
python3 -I calibrate_environment.py plan                     # which corners / how many pixels per square each camera sees
```

Hold or fix the ChArUco sheet **flat, face up and level** (an A1 sheet may lie on the floor) and measure where its centre is. Then, for every
placement ("station") grab frames with both cameras and, at the end, solve:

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
its own noise-based sigma said 1 cm; three stations were within 1 cm). Both cameras must see the sheet in every station;
the tool prints how many corners each found.

`solve` prints, per camera: the position (x, y, **z = height**), how far the optical axis leans from straight down and
toward which heading, the heading of the image's right side, the 1-sigma of all that, the reprojection RMS of the board corners
(< 0.5 px good), and the differences from the nominal `cameras_real.yaml`. Then the spacing of the two cameras, the
triangulation angle at the room centre (z = 0.2 / 1.0 / 1.8 m: this is what separates a depth error from a bias), how many pixels
the 60 mm drone marker has at z = 0 / 0.5 / 1.0 / 1.5 m over the room (the detector needs about 16), and the **corner bias**:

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
* Write the measured marker size into `MARKER_CM` (`make aruco MARKER_CM=6.0`).

## 3a. The one roof camera: `locate_roof_camera.py` (board lying on the floor)

This gives the **extrinsics** (position, height, tilt, heading) of the single roof camera in the room's ENU frame, for the
camera test (profile `real-camera`). It captures and solves in one run. There is no separate "locate floor" script.

### Which point of the board is its centre

The centre is the **centre of the square grid**, not of the paper. For the A1 board (8 × 6 squares of 85 mm, 59.5 mm
markers) the grid is 680 × 510 mm, so the centre is **340 mm from the grid's left edge and 255 mm from its top edge**: the
inner corner after 4 squares from the left and 3 from the top. On the sheet that is 348 / 263 mm from the paper's top-left
corner (8 mm margins); the paper's centre is about 72 mm right of it and 34 mm below it.

The **bottom edge** is the one with the printed text and the small test marker. The heading you enter is the direction the
**top edge** points: 0 = +y, positive anticlockwise seen from above (90 = −x).

### Before you start

* **Lens calibrated and installed** (section 2): `~/.magis/cameras/cam1_c920.yaml`. Without it the solver only warns and
  assumes a nominal lens with no distortion. Same focus for the lens calibration, this step and flying.
* **Camera free and picture good:** look at it (`make cam_check`), then stop it and `make camera`. `/dev/cam1` or the first
  Logitech is used; `--device /dev/videoN` chooses one (`python3 -I check_cameras.py` lists them).
* Floor centre taped with a cross, and an arrow toward +y.

### Run

A1 board, printed exactly at its design size:

```bash
cd calibration
python3 -I locate_roof_camera.py --session roof1 \
  --board boards/charuco_8x6_85mm_A1.yaml --square-mm 85 --marker-mm 49.5
```

Replace `85` and `49.5` with what you **measure** on your print. Add `--device /dev/videoN` if `/dev/cam1` does not exist
and another Logitech would be picked.

For every placement it asks three things, and **captures 15 frames as soon as you answer the third**: place the board first
and stay out of the view.

| Placement | board centre x y [m] | height [m] | heading [deg] |
|---|---|---|---|
| 1 | `0 0` (on the cross) | board thickness | `0` |
| 2 | about `0.6 0.4` | board thickness | about `30` |
| 3 | about `-0.6 -0.4` | board thickness | about `-35` |
| 4 | `0 0`, on a table / box | about `1.0` | about `15` |

* Type what you **measured** (the values in brackets are only suggestions). The height is that of the **printed surface**,
  including the backing board (5 mm = `0.005`).
* Keep the board flat, level, still and fully in view. Each placement should find it in most of the 15 frames.
* **Do placement 4.** With every board at one height the tilt and position can be several cm off, and the corner bias
  cannot be separated from the print scale (section 3b).

### The sizes: which number goes where

The sheet has **two kinds of markers**:

| On the sheet | Designed size | How the tool gets it | What it affects |
|---|---|---|---|
| ChArUco **square** | 85 mm | `--square-mm` (measured grid width / 8) | the camera pose: this is the important one |
| ChArUco **marker** inside the white squares | 59.5 mm | read from the board file (`marker_mm: 59.5` in `boards/charuco_8x6_85mm_A1.yaml`, selected by `--board`); **no option needed** | only finding the board; the pose comes from the square corners |
| **Test marker** below the grid | 49.5 mm | `--marker-mm` | only `corner_grow_px` (section 3b) |

**Never run `locate_roof_camera.py --marker-mm 59.5`.** Here the option replaces the size of the **test marker**: the tool
would expect it 20 % larger than it is and report a `corner_grow_px` that is about 4.5 px too high (at 3 m). The pose
itself would not change.

The same option name means something else in `calibrate_intrinsics.py`: there `--marker-mm` is the **ChArUco** marker (only
used when the lens is calibrated with a ChArUco board, and only together with `--square-mm`).

| Option | Meaning in `locate_roof_camera.py` |
|---|---|
| `--board` | board file; **always pass it**, the default is the A2 board (7 × 5 squares of 70 mm: divide its grid width by 7) |
| `--square-mm` | measured ChArUco square |
| `--marker-mm` | measured test marker (black square) |
| `--session` | name of this calibration, used to solve it again |
| `--device` | camera, e.g. `/dev/video2` |
| `--marker-size` | **drone** marker in metres (default `0.06`) |

### Check the result (`output/`)

| File | Content |
|---|---|
| `cameras_calibrated.yaml` | pose, intrinsics, distortion, and `marker.corner_grow_px` |
| `environment_report.txt` | the numbers below |
| `check_cam1_p*.jpg` | the red dots (reprojected) must sit inside the green circles (detected) |

* Reprojection RMS below 0.5 px.
* Position near x 0, y 0 and your tape-measured camera height (3.0 m).
* Close to straight down. More than 20° from the nominal orientation usually means a wrong heading.

Solve the stored frames again, without capturing (keep `--board`):

```bash
python3 -I locate_roof_camera.py --session roof1 --solve-only \
  --board boards/charuco_8x6_85mm_A1.yaml --square-mm 85 --marker-mm 49.5
```

A mistyped position, height or heading can be corrected in `output/sessions/roof1/pK/station.yaml` before solving again.
Reusing a session name overwrites `p1`, `p2`, ... but keeps older placements beyond the ones you redo, and they are solved
too: use a new name for a new calibration.

## 3b. Finding `corner_grow_px` (the detector's corner bias)

The ArUco detector finds a marker's edges slightly too small. The camera judges distance from the marker's apparent size, so
this shifts the drone's height. `corner_grow_px` is how many pixels per edge to add back.

**It is computed by the same run as 3a**, from the small **test marker** printed below the grid (`DICT_4X4_50` id 1): the
ChArUco corners say how large it should appear, the detector says how large it does appear, and the difference is
`corner_grow_px`.

1. **Measure the black square of the test marker** with calipers (designed: 49.5 mm) and give it as `--marker-mm`.
   `--marker-mm` is **this test marker, not the 59.5 mm ChArUco markers** (table in 3a).
2. Keep the test marker flat and in view in every placement, including the raised one (it needs at least 16 px).
3. Read the end of the report (also in `environment_report.txt`):

   ```
   === detector corner bias, measured on the test marker (id 1, 49.5 mm) ===
   cam1 / p1   range 3.00 m: edge ... px detected vs ... px expected -> the detector loses 0.30 px
   => corner_grow_px = 0.30
   ```

   The same value is saved in `cameras_calibrated.yaml` under `marker: corner_grow_px`.

How to judge it:

| Report says | Meaning |
|---|---|
| value between 0 and 1 px | plausible, use it |
| `[WARN] a corner bias outside 0..1 px is unusual` | check the 100 % print and `--marker-mm`; do not use it |
| `(one range only: ...)` | all views at about one distance: the value relies on `--marker-mm` being exact; add the raised placement |
| `test marker not detected in any station` | no value: move it closer, check light, focus and exposure |

**Do not copy the report's `use MARKER_CM=...` line to the drones.** With two ranges the tool also prints the size of the
*test* marker (about 4.95 cm). `MARKER_CM` is the size of the **drone** markers (6 cm): measure those with calipers.

The value is measured with a 4×4 marker and the default detector settings; the drone markers are 3×3, so treat it as a close
estimate and check the height on a real drone (below).

**Use it.** The detector does **not** read it from the camera file; give it explicitly (default on real cameras: 0):

```bash
make camera CORNER_GROW=0.30                      # one step by hand (profile real-camera)
./swarm_up.sh real_camera 3 CORNER_GROW=0.30      # the whole use case
```

To keep it, add `corner_grow_px: 0.30` to `src/magis_bringup/profiles/real-camera.yaml`. The calibrated camera file is
already picked up there (`cameras_file`).

**Check:** put a drone on a taped point on the floor, then at a known height (on a box), and compare
`make echo T=/drone3/odom ROS_DOMAIN_ID=21` (the domain of `swarm_up.sh`) with the tape measure. Redo 3a and 3b whenever the
camera is moved or refocused.

## 4. The camera pose in the MOCAP frame (`make mocap_extrinsics`)

For the accuracy test in the mocap lab (profile `real-vision-test`) the camera pose must be in the **mocap frame**, so that the raw
detection, the EKF and the mocap are in one frame. The mocap measures it for you, no tape measure and no board on the floor.

**Idea.** Move one ArUco plate that also carries mocap balls under the camera. The calibration **always uses marker 1** and exactly two
topics: the mocap pose of the plate, **`/real/mocap/charuco/pose`**, and the raw detection of marker 1, **`/raw_aruco_detection/drone1/odom`**
(only its pose part; `make aruco` publishes it). The detection pose is in the world frame of the camera pose file `make aruco` used, so the tool
converts it back to the camera frame with that same file (the run's `cameras_runtime.yaml`, else the nominal `cameras_real.yaml`). From the
two it solves where the camera is in the mocap frame, where the marker sits on the plate's mocap body (`T_BM`) and the time offset between the
camera and the mocap clocks. (After the calibration the drone numbers K of `/raw_aruco_detection/droneK/odom` and `/ekf2/droneK/odom` are the
ArUco ids of the markers on the drones, as always.)

**Prepare once.** The plate: marker id 1 (`generate_drone_markers.py`), glued flat on a stiff plate, the black square measured with
calipers (60 mm) and that size given to `make aruco` (`MARKER_CM`, the PnP is done there); 4-5 reflective balls in an asymmetric
layout, outside the marker area, 2-5 cm from its edge; defined as the mocap rigid body `charuco`. The lens intrinsics first (section 2;
`~/.magis/cameras/cam1_c920.yaml`). `make build`.

**Run** (the full step list: [docs/mocap/06-calibration.md](../docs/mocap/06-calibration.md)):

```bash
make use real-vision-test
make mocap                    # terminal 1: the mocap receiver (/real/mocap/{camera,charuco}/{pose,velocity})
make camera                   # terminal 2: the camera driver
make aruco                    # terminal 3: the detector + raw_pose_node (/raw_aruco_detection/drone1/odom); marker size MARKER_CM, default 6 (60 mm)
make record NAME=calib        # terminal 4: record, then move the plate under the camera for 60-120 s (below), Ctrl-C
make mocap_extrinsics RUN=calib_<date>_<time>        # or RUN=latest;  make runs lists the runs
```

While recording: cover the whole floor area under the camera (at 1 m below it about ±0.7 m × ±0.4 m), several heights (floor to about
1.5 m), tilt ±20-30° both ways and turn a full yaw circle (rotation is what separates "where the camera is" from "where the marker sits on
the body"), move slowly (under 0.5 m/s, faster frames are dropped), and never hide the balls from the mocap or the marker from the camera.

**Result:** `calibration/output/cameras_mocap.yaml`, plus `cameras_mocap_report.txt` and `cameras_mocap_residuals.png`. Good: the
**sideways residual below about 8 mm** (the printout line "residual in the camera axes"; the depth residual of a small marker is always larger and is
down-weighted on purpose), a rotation residual median of a few degrees, **no WARNING lines** (a warning says what was missing: more area, a higher plate, more rotation; record again). Options through `ARGS=` (for example `--pivot 0,0,0.01`) are in
[src/magis_mocap_udp/README.md](../src/magis_mocap_udp/README.md).

**Same file format as `locate_roof_camera.py`.** Both write the normal cameras file, loaded by the same code
(`aruco_detection.geometry.load_cameras`): `cameras: [{index, name, position: [x, y, z], R_wc: <9 numbers, camera optical frame ->
world>, intrinsics: ...}]`. They differ in two things only: **the frame** (the floor board defines the room's ENU frame, the mocap
defines the mocap frame) and an extra section (`calibration:` from the board tool; `mocap:` from `mocap_extrinsics`, holding `T_BM` and the
time offset that the evaluation's truth needs). `mocap_extrinsics` starts from `cameras_calibrated.yaml` if it exists (so the lens
intrinsics are kept) and replaces the pose. If the mocap frame is ENU and its origin is where the board's centre was (heading
matching), the two files should agree: a good check of both.

## 5. Order

1. `check_cameras.py` until both C920 are listed → udev rule → `/dev/cam1`, `/dev/cam2`.
2. Print both boards. 3. `calibrate_intrinsics.py --camera 1 --install`, then `--camera 2 --install`.
4. Mount the cameras (`src/aruco_detection/config/cameras_real.yaml`), then `calibrate_environment.py` with ≥ 3 stations
   (or `locate_roof_camera.py` for the one roof camera) → `cameras_calibrated.yaml`.
5. `make aruco 2 ARGS="cameras_file:=... corner_grow_px:=..."`. Repeat step 4 whenever a camera is touched.
6. In the mocap lab, for the accuracy test: section 4 (`make record NAME=calib`, `make mocap_extrinsics RUN=...`) → `cameras_mocap.yaml`.

## Tests

```bash
cd calibration && python3 -I -m pytest -q tests          # 14 tests, ~60 s; also run inside the Foxy image (OpenCV 4.2)
```

They render the generated boards through a lens with distortion, blur, noise and JPEG (`tests/synth.py`) and check that the
intrinsics are recovered (focal length 0.4 %, principal point 3 px), that the board-to-world convention matches a
first-principles derivation, that two cameras 4 m up are placed within 1 cm and 0.25° from three stations, that a board entered
with the wrong heading is flagged, and that the corner-bias measurement behaves. They do not replace a run with the real cameras.
