# 06. Calibration: camera extrinsics in the mocap frame

`mocap_extrinsics` (`magis_mocap_udp/extrinsics.py`) finds, from one recorded bag, the camera pose in the mocap world and
where the marker sits on the mocap rigid body. Result: `calibration/output/cameras_mocap.yaml`.

**The default body is drone 1** (marker id 1 mounted on it, mocap body `drone1`): move the drone where this page says "plate".
A separate plate still works with `ARGS="--mocap-topic /real/mocap/aruco_marker1/pose"`.

## Before the lab day (once)

| What | How |
|---|---|
| Lens intrinsics | `make aruco_calib` (checkerboard) -> `~/.magis/cameras/cam1_c920.yaml`. Redo if focus or resolution changed. |
| Build | `make build` |
| Calibration plate | Print **marker id 1** (drone 1) at a known size, 60 mm (`calibration/generate_drone_markers.py`, the dictionary you fly). Glue it **flat** on a stiff plate. Measure the printed black square with calipers and give that size to `make aruco` (`MARKER_CM`): the PnP is done there. |
| Mocap balls | 4-5 reflective balls, **asymmetric** layout, **outside** the marker area, 2-5 cm from its edge. If balls glint in the C920 image use smaller ones or move them. |
| Rigid body | Define the plate as one rigid body while it lies flat. Pivot on the marker centre if possible (not required: the offset is estimated). |
| Network | same LAN; `hostname -I`; `sudo ufw allow 5555/udp` |

## Record the calibration bag

Terminal A, camera and detector (any cameras file works, only raw detections are used):

```bash
make aruco     # marker side 6 cm (the profile's marker_cm; MARKER_CM=.. for another size); the camera node must already run
```

The camera driver and the detector are separate: the camera driver (`make camera`, mode usb or browser, settings in
`src/camera_driver/config/camera_driver.yaml`) publishes `/real/camera/image_raw/compressed` and `/real/camera/camera_info`; `make aruco`
then runs the detector on it.

Terminal B:

```bash
make use real-vision-test
make mocap     # (own terminal: the UDP receiver)
make record NAME=calib
```

Watch `/real/camera/debug_image` (`make run CMD="ros2 run rqt_image_view rqt_image_view /real/camera/debug_image"`): steady axes mean a
good detection; flipping axes mean PnP ambiguity of a small or far marker.

Move the plate under the camera for **60-120 s**:

* cover the **whole footprint**, corners and edges (at 1 m below the camera about +-0.7 m x +-0.4 m)
* several **heights**, floor to about 1.5 m
* **tilt** +-20-30 degrees both ways and a full **yaw** circle (rotation separates "where the camera is" from "where the marker sits on the body")
* **slowly** (under 0.5 m/s; faster frames are dropped as blurred), pause now and then
* do not hide the balls from the mocap or the marker from the camera

Ctrl-C. The bag is in the run folder `~/.magis/vision_tests/calib_<date>_<time>/bag/` (`make runs` lists it).

## Solve

```bash
make mocap_extrinsics RUN=calib_20261118_101500     # or RUN=latest
```

```
  detections 4735; 12 seen edge-on (marker normal > 60 deg from the line of sight) are dropped
  time offset, coarse (position only): +65.0 ms  (15.7 mm)
  frames used: 4634 of 4735 (no mocap: 1, faster than 0.6 m/s: 88)
  time offset, final: dt = +68.5 ms;  1124 frames with a flipped / noisy rotation dropped (> 12 deg off the fit)
camera 1 in the mocap frame
  position          [-1.3937, -3.0993, 1.4087] m    (1-sigma [0.2, 0.2, 0.2] mm)
  optical axis      [0.7305, 0.6671, -0.1459]  (81.61 deg from straight down)
marker on the rigid body (T_BM)
  centre            [-3.1, -2.0, -11.7] mm
fit
  residual in the camera axes: sideways 6.1 mm per axis (accurate: this is the quality of the fit), depth 22.7 mm (a small marker's depth is noisy)
  rotation residual median 3.00 deg, p95 9.63 deg
```
(a real recording of 201 s with a 60 mm marker; the camera here looks nearly horizontally.)

**Good:** the **sideways residual below about 8 mm** (the depth residual of a small marker is always 20 mm or more and is down-weighted on purpose),
a rotation residual median of a few degrees, a recording long enough that a few hundred frames survive, and **no WARNING lines**. A warning says what was
missing (more area, higher plate, more rotation): record again. The printed 1-sigma (a fraction of a mm) is the statistical value and too optimistic:
the honest check is to fit the even and odd 10 s blocks of one recording separately. On the real 201 s recording they agree to 2.7 mm in camera
position, 0.2 deg in orientation, 1.5 ms in the time offset and 2.4 mm in the plate offset.

**Inputs: always marker 1, exactly two topics** (both recorded by `make record`):
`/real/mocap/drone1/pose` (the mocap pose of drone 1) and `/raw_aruco_detection/drone1/odom` (the raw detection of marker 1: its
**pose** part only, the twist is not used). The detection pose is in the world frame of the camera pose file that `make aruco` used, so the
tool converts it back to the camera frame with that same file: the run's `cameras_runtime.yaml` (saved by `make record`), else the nominal
`src/aruco_detection/config/cameras_real.yaml` (what `make aruco` uses before any calibrated file exists). The marker size is the one `make aruco`
used (`MARKER_CM`, default 6): the PnP is done there, the calibration never needs it.

Options via `ARGS=`: `--pivot x,y,z` and `--pivot-sigma` (where you think the marker centre is on the body, default 0,0,0 +- 3 cm),
`--max-speed 0.6`, `--time-offset` (skip the search), `--base-cameras` (whose intrinsics and marker section to keep),
`--mocap-topic`, `--detection-topic`, `--detection-cameras FILE` (the camera pose file `make aruco` used), `--camera`.

## Outputs (`calibration/output/`, git-ignored)

| File | Contents |
|---|---|
| `cameras_mocap.yaml` | a normal cameras file (intrinsics and marker section as `cameras_calibrated.yaml`) with the camera pose in the **mocap** frame, plus a `mocap:` section: `time_offset_s`, `body_to_marker` (T_BM), residuals, the bag used |
| `cameras_mocap_report.txt` | the printout above |
| `cameras_mocap_residuals.png` | residuals over time, coverage map, time-offset curve |

Use it with `make aruco ARGS="cameras_file:=$PWD/calibration/output/cameras_mocap.yaml"` so every camera topic is in the
mocap frame.

## How the fit works

For every frame *i* that saw the marker (C camera, M marker, W mocap world, B rigid body):

    T_WC . T_CM(i) = T_WB(i) . T_BM

`T_WB(i)` is the mocap pose interpolated at the exposure stamp + dt. Unknowns: **T_WC** and **T_BM** (12 numbers).

The input is a pose per frame (the raw detection), not the corner pixels. A small marker's PnP pose is accurate sideways (pixel level) and noisy in
depth (about 3 cm at 2 m, growing with the range squared), and now and then the PnP picks the wrong one of its two solutions (a tilt flip). So:

1. **Gate:** frames where the marker is seen edge-on (its normal more than 60 deg from the line of sight) are dropped.
2. **dt**: a coarse search on the positions, then (after the first fit) a search with the full model, wide first (+-60 ms), narrow after.
3. **Fit** on the detection poses: Umeyama, then Levenberg-Marquardt with Huber reweighting, with the position residual weighed **per camera axis**:
   sideways tightly (about 4 mm at 2 m), depth loosely (about 30 mm at 2 m, growing with the range squared). Depth noise and flips then no longer drag the result.
4. **Rotation outliers:** frames whose rotation disagrees with the fit by more than max(12 deg, 2.5 x median) (the flips) are dropped, and the fit is repeated, up to 4 rounds.

Fitting on the corner reprojection error instead would be more accurate still (the library function `calibrate()` supports it, with the corner pixels
given), but the tool reads the raw detection pose as asked. `test/test_extrinsics.py` checks it on synthetic data, also with a fifth of the frames
flipped (camera within 12 mm, dt within 6 ms).

## Notes

* The camera's own mocap body (`/real/mocap/camera/pose`) is recorded too: a sanity check. Expect a fixed offset of a few cm and degrees (the balls are not at the optical centre).
* Mocap IR strobes can flicker in the C920 image: check `/real/camera/debug/compressed`.
* Do not shift the camera output origin during calibration or test runs (see [07](07-recording-analysis.md)).
