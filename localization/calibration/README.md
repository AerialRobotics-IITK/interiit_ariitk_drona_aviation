# calibration: the lens (intrinsics) and the pose (extrinsics) of the roof camera

Two things are calibrated, in this order. Everything else in this folder helps with them.

| | What it gives | Command | Result | Needed by |
|---|---|---|---|---|
| **1. Intrinsics** | the lens: focal length, centre, distortion | `make calibrate` | `~/.magis/cameras/cam1_pole.yaml` (Jetson) or `cam1_c920.yaml` (USB) | every camera test |
| **2. Extrinsics** | where the camera is in the room: x, y, **height**, tilt, heading; and how the detector sees the drone marker (`corner_grow_px`, size scale) | `make calibration_ext` | `config/localization/calibration/cameras_calibrated.yaml` | `real_camera` flights: the EKF flies with it |
| 3. Extrinsics in the mocap frame | the same camera in the lab's mocap frame | `make mocap_extrinsics` | `config/localization/calibration/cameras_mocap.yaml` | only the accuracy test and the graphs: see [docs/MOCAP_README.md](../../docs/MOCAP_README.md) section 7 |

```
 chessboard ──► make calibrate ──► cam1_pole.yaml ─┐
                                                   ├─► make calibration_ext ──► cameras_calibrated.yaml ──► camera + EKF steps of ./docker/scripts/swarm_up.sh
 ChArUco + drone-marker board on the floor ────────┘        (also corner_grow_px and the marker size scale)
```

Redo **1** when the lens, focus or resolution changes. Redo **2** whenever the camera is touched, moved or refocused.
All tools are plain Python + OpenCV, no ROS, no Docker; `make` runs them on the host (`python3 -I`).

---

## 1. Before you start (once)

### 1.1 Mount the camera and check it

| Camera | Mount | Check |
|---|---|---|
| **Jetson pole camera** (the one in use) | flat against the roof, lens straight down, in the room centre. Greyscale 1080p JPEG over **Ethernet UDP** (Jetson `192.168.10.2` -> this PC `192.168.10.1`, port 5600). One time on this PC: Ethernet port `192.168.10.1/24`, `net.core.rmem_max=26214400`, `sudo ufw allow 5600/udp` (commands: [localization/camera_driver/README.md](../camera_driver/README.md)) | power the Jetson, wait about 40 s, `ping 192.168.10.2`, `make cam_check` |
| **USB C920x** | the same; use an **active** USB cable | `python3 -I check_cameras.py` lists it; `--udev` prints the rule for the fixed name `/dev/cam1`: `sudo cp localization/camera_driver/udev/99-c920.rules /etc/udev/rules.d/` (serial inserted), `sudo udevadm control --reload && sudo udevadm trigger` |

The camera step of `./docker/scripts/swarm_up.sh` and `make calibration_ext` find the camera by themselves: Jetson frames on UDP 5600 if they arrive, else the USB camera (`MODE=udp|usb` or
`CAM_DEVICE=/dev/videoN` pins it). **Only one program may receive the Jetson stream**: `make stop` before calibrating.
Camera settings (1920x1080, focus locked, manual exposure 5 ms) are in `config/localization/camera_driver/camera_driver.yaml`. **Never change the focus after the intrinsics.**

### 1.2 Print the boards

Print at **100 % / actual size** (no "fit to page"), on matt paper, and glue **flat** on something stiff (foam board, aluminium composite). A bent sheet ruins the calibration.
The PDF carries a 100 mm bar: check it. **Then measure one printed square with a ruler** (a wrong print scale is the commonest mistake: see section 6).

| Board (`boards/`) | For | Print |
|---|---|---|
| `chessboard_10x7_25mm_A4.pdf` | **intrinsics** (inner corners 9x6, 25 mm squares) | A4 |
| `charuco_7x5_85mm_drone_A1.pdf` | **extrinsics**: 7 x 5 squares of 85 mm **and six real drone markers** (3x3, 60 mm, ids 5..10) beside the grid | A1, or `*_tiles_A4.pdf` (cut, glue the tiles over their neighbours on the + marks) |
| `drone_markers_3x3_6cm_A4.pdf` | **the drones' markers** (ids 1..10, black square 60 mm, white margin) | A4, glue flat on each drone |
| `charuco_8x6_85mm_A1.pdf` | the older extrinsics board (`CALIB_BOARD=old`) | A1 |

Regenerate or make others with `generate_charuco.py`, `generate_chessboard.py`, `generate_drone_markers.py` (`--help`).

### 1.3 Mark the room frame

World = ENU: origin on the floor, x east, y north (image up), z up. **Nothing has to be aligned for `make calibration_ext`:** after the
solve, (0, 0) is moved to the middle of the camera's usable view at 1 m (picture shrunk by 90 px) and +x to the picture's right side;
the floor stays z = 0. The report's last section says where that point is from the first board's centre.
`ARGS="--center-height 0.8"` centres at another height; `ARGS=--keep-board-origin` gives the old behaviour (first board = origin, top edge = +y).

### 1.4 Measure the drones' markers

Measure the **black square** of a drone marker with calipers and write it into `config/markers.yaml` (`drone_marker_cm`, now `6.0`).
The calibration only adds a small correction on top of this value: a marker that is really 58 mm but configured 60 mm reads about 10 cm too low at 3.4 m.

---

## 2. Intrinsics: the lens

```bash
make stop                               # nothing else may hold the camera
make calibrate                          # Jetson pole camera -> ~/.magis/cameras/cam1_pole.yaml
make calibrate MODE=usb                 # USB camera         -> ~/.magis/cameras/cam1_c920.yaml
make calibrate SIZE=9x6 SQUARE=0.025    # inner corners of the board, square side in METRES (these are the defaults)
```

| Option | Meaning |
|---|---|
| `MODE=udp\|usb` | which camera (default `udp`) |
| `SIZE=9x6` | **inner** corners of the chessboard (10 x 7 squares = `9x6`); a wrong value finds nothing |
| `SQUARE=0.025` | square side in **metres** (here metres; in `calibration_ext` the same name is millimetres) |

1. It starts the camera driver, opens the ROS `camera_calibration` window (run it from the desktop session, not over ssh).
2. Hold the chessboard **0.3 to 1 m** from the lens, flat. Move it until all four bars (X, Y, Size, Skew) are green: corners and centre, near and far, **tilted up to 45°** (a board facing the camera head-on cannot give the focal length).
3. Press **CALIBRATE** (about a minute), then **SAVE**, then close the window. Closing without SAVE writes nothing.
4. The result is copied to `~/.magis/cameras/`; the old file is kept as `<file>.bak`. Restart the experiment (`./docker/scripts/swarm_up.sh stop`, then start it again): the "no intrinsics_file" warning is gone.

**Good:** reprojection error below about 0.5 px, and fx close to the previous value (Jetson pole camera: **1137.6 px**; more than 4 % different = another lens, crop or mode).
The committed copies `config/localization/calibration/lens/cam1_pole.yaml` and `cam1_c920.yaml` are for a **new PC**: `mkdir -p ~/.magis/cameras && cp config/localization/calibration/lens/cam1_*.yaml ~/.magis/cameras/`.

**Without ROS** (USB camera, offline images, ChArUco board): `python3 -I calibrate_intrinsics.py --camera 1 --install` (live; a view is stored when the board is found and still; 30 views, about 2 min;
prints a verdict per check, wanted RMS <= 0.35 px) or `--images 'dir/*.png'`.

---

## 3. Extrinsics: the camera pose in the room

```bash
make stop
make calibration_ext                    # asks for each board placement, captures, solves, writes the file
```

### 3.1 What it does

```
 for every placement: 15 frames  ──► output/sessions/<name>/pN/{cam1/*.png, station.yaml}
 solve:
   1. find the ChArUco corners (averaged over the frames)
   2. camera pose: one least-squares fit of p1 + the floor placements  (6 camera numbers + x, y, heading of every board)
   3. every raised board: its height and tilt from its own corners (and your typed height, checked: 3.3)
   4. the six drone markers on every board: detected edge length vs the true one  ->  corner_grow_px and size scale
 ──► cameras_calibrated.yaml  +  environment_report.txt  +  check_cam1_pN.jpg
```

The old `cameras_calibrated.yaml` is kept as `cameras_calibrated.<time>.yaml`. A new capture is stored in `sessions/roof_<date>_<time>` and **never overwrites an older session**.

| Option (on the command line) | Meaning |
|---|---|
| `MODE=udp\|usb`, `CAM_DEVICE=/dev/videoN` | pin the camera (default: found by itself, the report line says which and why) |
| `SQUARE=<mm>` | the **measured** square of your print (default 85.0). The markers inside the board follow it |
| `MARKER=<mm>` | the measured ChArUco marker inside the squares (default 59.5) |
| `SESSION=<name>` | name of this session |
| `SOLVE=1` | no capture: solve a stored session again (newest, or `SESSION=<name>`) |
| `CALIB_BOARD=old` | the 8x6 board with the small test marker (`TEST_MARKER=<mm>`) instead of the drone-marker board |
| `MEASURED=1` | the tape-measure mode: you type every board's position (3.7) |
| `ARGS="..."` | anything else: `--frames 15`, `--height-tol-mm 40`, `--ignore-heights`, `--device` |

### 3.2 The placements

The board lies **flat and still** while 15 frames are taken; stay out of the picture (shadows too). **The whole sheet, including the drone markers on both sides, must be in view.**
First it asks the **board thickness** (the height of the printed surface above the floor, `0.005` for 5 mm foam board). Then for every placement:

| # | Answer | What to do | Why |
|---|---|---|---|
| 1 | (Enter) | flat on the floor near the room centre, any heading | defines the floor (origin and axes are moved to the camera view afterwards, 1.3) |
| 2 to 5 | `floor` (the default) | flat on the floor near the **four corners of the picture**, any heading; move the board each time | these give the camera's tilt and height |
| 6 to 11 | `raised` (the default after five floor placements) | on boxes, a chair, a stand: about **0.25, 0.5, 0.8, 1.0, 1.3, 1.5 m**, spread over the picture, a little tilt is fine | the drone-marker calibration at the heights the drones fly; optional check of the camera height |
| last | `done` | | solves |

* **Answer by what you did.** A board on a table that is saved as `floor` is forced flat onto the floor: everything then reports "not flat" and RMS is 10 px or more.
  After every answer it prints what it saved: `-> p7 saved as RAISED ...`: read it.
* If the board was hardly seen it says so and **saves nothing**: move it into the picture and the same placement is asked again.
* Unclear answers are asked again. `raised 0.75`, `r 0.75` or just `0.75` mean "raised at 0.75 m".

### 3.3 The height of a raised placement (optional, recommended)

After `raised` it asks: `height of the printed surface at the board centre [m] (Enter = unknown)`. Measure from the floor to the **printed surface**.

* The height is first **estimated from the picture** (the board's own corners, camera from p1 + floor placements; your number is not used for this).
* If your number and the estimate agree within **40 mm**, and there are **3 or more floor placements besides p1**, the camera is solved again with it (tilt solved, never assumed level; height weighted for a tape, +-5 mm). This checks the scale where the drones fly.
* If not, the placement still serves the drone-marker calibration, and the report says why it was not used for the pose.
* Enter = unknown: the placement is used only for the drone markers.
* All typed heights off by the same percentage: the **print is not the size you told** (`SQUARE=`) or the lens file is wrong; a tape does not err in proportion.

### 3.4 Read the report

`localization/calibration/output/environment_report.txt` (also printed). What good looks like:

| Line | Good | If not |
|---|---|---|
| `reprojection RMS` | **below 0.5 px** (about 0.2 to 0.3 in a good run) | one odd placement (a shadow, a bent board, a person in the picture): move its folder out of the session, `make calibration_ext SOLVE=1` |
| `cam1: position` / `looks N deg from straight down` | your measured camera height (within a few cm); tilt a few degrees | height 1.4x too big or too small: the print scale (section 6) |
| camera `1 sigma` | a few mm | too few or too similar placements |
| floor placements `its own plane is N deg from the floor` | below 2 deg | a bent board, or a raised board answered as `floor` |
| `raised placements` table | typed vs estimated within 40 mm | a wrong typed height, or a scale problem (see 3.3) |
| `drone markers on the board`: every placement lists 6 markers | 6 per placement, `fit rms` about 0.2 px | markers cut off the picture, glare, a dark print |
| `corner_grow_px` | 0 to 1.5 (about 0.7 to 1.0 here) | outside 0..1 is unusual: check the print and lighting |
| `marker size scale` | 0.97 to 1.03 | a wrong print size or `drone_marker_cm` |
| `x / y / z error ... before -> after` | x, y within about 5 mm, z within about 10 mm above 0.6 m | |
| `check_cam1_pN.jpg` | the red dots sit in the green circles | |

The "after" error is measured on the same pictures as the fit, so it is a consistency check, not an independent test: do section 3.6.

### 3.5 What is written

`config/localization/calibration/cameras_calibrated.yaml`:

| Section | Contents | Read by |
|---|---|---|
| `cameras:` | `position`, `R_wc` (optical frame -> world), intrinsics, distortion | the detector, `ekf_fusion`, `raw_pose_node` (the camera and EKF steps) |
| `marker:` | `corner_grow_px`, `size_scale`, fit quality, error before / after per height | profiles `real-camera`, `real-mocap-camera` (`from_cameras_file`): the camera and EKF steps of `./docker/scripts/swarm_up.sh` apply them by themselves; the start lines print the values and where they came from |
| `calibration:` | session, board, reprojection RMS, position sigma | you |
| `placements:` | every board's solved pose, typed / estimated height | `mocap_board_align.py` |

The marker size used in flight = `drone_marker_cm` x `size_scale`. Override for one run: `./docker/scripts/swarm_up.sh real_camera 1 MARKER_CM=5.9` (no scale then), `CORNER_GROW=0.8`.

### 3.6 Check it on a real drone

Put a drone (or just its marker) flat on the floor on a taped point, `./docker/scripts/swarm_up.sh real_camera 1` (wait for READY), then in `ROS_DOMAIN_ID=21 make dev`: `ros2 topic echo /raw_aruco_detection/drone1/odom`.
The topic reports the drone's **body centre**, which is 32 mm below its marker: a marker on the floor must read **z = -0.032**, a marker 0.75 m up reads 0.718.
Do it at the floor and at one height. x and y should be within about 1 to 2 cm. A single reading from 3 m scatters by 2 to 3 cm in z (20 px marker: 0.1 px = 17 mm).
A constant z error of several cm means the **marker's real size differs from `drone_marker_cm`**: measure it (section 1.4).

### 3.7 Re-solve, fix, other modes

* **Solve again** (nothing recaptured): `make calibration_ext SOLVE=1 [SESSION=<name>]`. To leave a placement out, move its folder `sessions/<name>/pN/` away first.
* **Wrong typed value**: edit `sessions/<name>/pN/station.yaml` (`typed_z`, `board_z`) and solve again.
* **Tape-measure mode** (`MEASURED=1`): you type each board's x, y, height and heading; use at least three heights. Details in `python3 -I locate_roof_camera.py --help`.
* **Old board** (`CALIB_BOARD=old`, 8x6 with a 49.5 mm test marker below the grid, `--marker-mm` = its measured size): gives `corner_grow_px` from that one marker; the drone-marker board replaces it. **Never** give the 59.5 mm ChArUco marker as `--marker-mm`.

---

## 4. Order for a new camera or a moved camera

1. Mount, `make cam_check` shows the picture and a marker (1.1).
2. Print and measure the boards and the drone markers (1.2, 1.4); tape the floor cross (1.3).
3. `make calibrate` (section 2), only if lens, focus or resolution changed.
4. `make calibration_ext` (section 3): 1 + 4 floor + 6 raised placements, with heights if you can.
5. Check on a drone at the floor and at one height (3.6).
6. For the accuracy test with the mocap: [docs/MOCAP_README.md](../../docs/MOCAP_README.md) section 7 (camera pose in the mocap frame).

## 5. Files in this folder

| File | What it does |
|---|---|
| `locate_roof_camera.py` | the front end of `make calibration_ext`: asks for the placements, captures, calls the solver |
| `calibrate_environment.py` | the solver (board corners -> camera pose, drone-marker fit, report). Its `plan` / `capture` / `solve` commands also serve a two-camera room |
| `calibrate_intrinsics.py` | lens calibration without ROS (section 2) |
| `calib_common.py` | boards, detection, camera access, printing: shared by all |
| `generate_charuco.py`, `generate_chessboard.py`, `generate_drone_markers.py` | make the printable sheets in `boards/` |
| `mocap_board_align.py` | camera pose in the mocap frame from a board that carries a mocap body: `make board_mocap_calib` (docs/MOCAP_README.md) |
| `99-c920.rules` | udev rule for the fixed name `/dev/cam1` (one camera; two cameras: `localization/camera_driver/udev/`) |
| `check_cameras.py` | lists USB cameras, grabs a frame, prints the udev lines |
| `config/localization/calibration/lens/cam1_pole.yaml`, `cam1_c920.yaml` | committed lens files, to copy to `~/.magis/cameras/` on a new PC (the scripts also look there when a PC has no copy) |
| `config/localization/calibration/cameras_calibrated.yaml`, `cameras_mocap.yaml` | the committed pose files the profiles read; `make calibration_ext` / `make mocap_extrinsics` write them (the old one is kept as `<name>.<time>.yaml`) |
| `boards/` | the printable boards (generated, committed) |
| `output/` | stored sessions, reports and check pictures (git-ignored) |
| `tests/` | `cd localization/calibration && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q tests`: boards are rendered through a distorted lens and the tools must recover the truth (camera within 5 mm / 0.15 deg, prompts, heights, `make` reading the values) |

Sessions are large (about 170 MB each): delete old ones in `output/sessions/` when you do not need them.

## 6. Problems

| Symptom | Cause | Fix |
|---|---|---|
| camera height about 1.4x too big (or small), drone markers at 14 to 20 px | the **print is not 100 %** (A1 file printed on A2) | measure a square; `make calibration_ext SQUARE=<mm>` (the markers inside follow); reprint at 100 % |
| every placement `not flat`, RMS 10 px or more | raised boards were answered as `floor` | answer `raised`; recapture, or fix `station.yaml` (`free: false`, `raised: true`) and `SOLVE=1` |
| RMS above 0.5 px | one bad placement (shadow, bent board, person), or the lens file of another camera / focus | find it in the `stations:` line, move its folder away, `SOLVE=1`; check the lens file |
| z of a marker on the floor off by 5 to 10 cm | the marker's real size is not `drone_marker_cm` | measure it, set `drone_marker_cm` (1.4), restart `./docker/scripts/swarm_up.sh` |
| `session ... already holds placements` | a new capture would overwrite a session | use another `SESSION=`, or `SOLVE=1` |
| `a camera container is running` | something holds the camera / UDP port 5600 | `make stop` |
| `corner_grow_px` outside 0..1.5, markers not found | dark print, glare, whole sheet not in view, markers cut off | matt black, steady light, keep the sheet in the picture |
| `one placement only` / `N extra placement(s)` warning | too few floor placements | add floor placements near the picture corners (3 or more) |
| `no raised placement` warning | the size scale cannot be separated from the corner bias | add raised placements at about 0.5 / 1.0 / 1.5 m |
| typed heights "not used" | they disagree by more than 40 mm, or fewer than 3 floor placements besides p1 | read the reason in the table; check the tape and `SQUARE=` |
