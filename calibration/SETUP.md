# Real-room calibration: step by step

Two Logitech C920 on the ceiling, a printed **chessboard** (lens calibration) and **ChArUco board + ArUco markers** (position
calibration). Run everything from `calibration/` with `python3 -I`. Details of each tool: [README.md](README.md).

## What you need
* Printed + glued flat on a rigid board: `boards/chessboard_10x7_25mm_A4.pdf`, `boards/charuco_4x3_50mm_A4.pdf` (the ChArUco
  sheet carries a 50 mm test ArUco marker). Print at 100 %; check the 100 mm scale bar with a ruler.
* Tape measure, something to hold the sheet flat and level at 1.7–2.0 m (table on a box, stool, pole + clamp), good steady light.
* `sudo apt install v4l-utils` (focus / exposure locking).

## 1. Hardware
1. Mount the two cameras on the ceiling (4 m): layout `src/magis_aruco/config/cameras_real.yaml` (0.5 m either side of the
   centre, tilted 5° outward) or, better in simulation, `cameras_real_wide.yaml` (2 m apart, 6° inward; `CAM_LAYOUT=wide`).
   Long image side along the room's x axis. Use active USB cables.
2. `python3 -I check_cameras.py` must list **two Logitech** cameras. Then `python3 -I check_cameras.py --udev`, put the printed lines in
   `/etc/udev/rules.d/99-c920.rules`, `sudo udevadm control --reload && sudo udevadm trigger` → `/dev/cam1`, `/dev/cam2`.
3. Edit the tape-measured camera positions into the yaml you chose.

## 2. Lens calibration of both cameras (chessboard)
```bash
python3 -I calibrate_both.py            # cam1, then cam2; results installed to ~/.magis/cameras/camN_c920.yaml
```
* Hold the chessboard 0.3–1 m from the camera, **flat**. The overlay turns cells green as the image gets covered.
* Cover the **corners** of the image, vary distance, tilt the board up to 45° in all directions. A view stores itself when the board
  is still. 30 views, about 2 minutes per camera. `q` finishes early, `u` undoes a view.
* Good result: RMS ≤ 0.35 px, all lines `[ok]`. Otherwise redo (flatter board, more tilt, more corners).
* The focus is locked at the start. Never change it afterwards (and don't let the camera autofocus).

## 3. Camera positions in the room (ChArUco board + ArUco test marker)
World frame: origin on the floor at the room centre, x along the breadth, y from cam1 to cam2, z up.
```bash
python3 -I locate_cameras.py
```
For each of **3 stations** at different heights it asks and captures both cameras:
1. Hold the ChArUco sheet **flat and level**, face up, about 1.7 m above the floor near the centre (both cameras must see it all);
   then about 1.85 m shifted 0.2 m and turned 30°; then about 2.0 m, other side, turned −35°.
2. Measure and type in: centre **x y** of the grid (m), height of the sheet **surface**, and heading of its top edge
   (0 = toward +y, 90 = toward −x). Keep the sheet still while it captures (15 frames per camera).
3. After the third station it solves. Read the report:
   * reprojection RMS per camera < 0.5 px; red dots in `output/check_cam*_*.jpg` sit on the green ones;
   * camera position / tilt close to what you measured (it prints the differences; > 20° means a wrong heading entry);
   * `corner_grow_px` from the 50 mm ArUco test marker (how much smaller the detector sees a marker than it is).
   If you measured the print: add `--square-mm` / `--marker-mm` to `calibrate_environment.py solve`.

## 4. Use it
```bash
make real FCU=...                                   # terminal 1: drones + cameras
make aruco 2 MARKER_CM=5.0 ARGS="cameras_file:=$PWD/calibration/output/cameras_calibrated.yaml corner_grow_px:=<value>"
```
Put the **measured** size of your printed drone marker into `MARKER_CM`. Optional refinement with floor ArUco markers (ids 40–43,
15 cm): `make aruco_extrinsics REFS=refs.yaml` (see `src/magis_aruco/README.md`).

## 5. Check it
Put a drone (marker on top) on the floor at a taped point: `ros2 topic echo /drone1/odom_in` should read that point within about
2 cm in x, y and z. If z is off by cm, redo step 3 (the corner bias is the usual cause). Redo steps 2–3 whenever a camera is moved or refocused.
