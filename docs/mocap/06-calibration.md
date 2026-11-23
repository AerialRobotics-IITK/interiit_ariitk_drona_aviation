# 06. Calibration: camera extrinsics in the mocap frame

`mocap_extrinsics` (`magis_mocap_udp/extrinsics.py`) finds, from one recorded bag, the camera pose in the mocap world and
where the marker sits on the mocap rigid body. Result: `calibration/output/cameras_mocap.yaml`.

## Before the lab day (once)

| What | How |
|---|---|
| Lens intrinsics | `make aruco_calib` (checkerboard) -> `~/.magis/cameras/cam1_c920.yaml`. Redo if focus or resolution changed. |
| Build | `make build` |
| Calibration plate | Print **marker id 1** (drone 1) at a known size, e.g. 50 mm (`calibration/generate_drone_markers.py`, the dictionary you fly). Glue it **flat** on a stiff plate. Measure the printed black square with calipers and use that for `MARKER_MM`. |
| Mocap balls | 4-5 reflective balls, **asymmetric** layout, **outside** the marker area, 2-5 cm from its edge. If balls glint in the C920 image use smaller ones or move them. |
| Rigid body | Define the plate as one rigid body while it lies flat. Pivot on the marker centre if possible (not required: the offset is estimated). |
| Network | same LAN; `hostname -I`; `sudo ufw allow 5555/udp` |

## Record the calibration bag

Terminal A, camera and detector (any cameras file works, only raw detections are used):

```bash
make aruco 1 MARKER_CM=5 ARGS="dictionary:=CUSTOM_3X3"     # marker side 5 cm; the camera node must already run
```

The camera node and the detector are separate here: the C920 node (`/cam1/image_raw`, `/cam1/camera_info`) is started by
`make real` (`CAM1=/dev/video0`, see `src/magis_bringup/README.md`) or by `ros2 launch magis_aruco aruco_cameras.launch.py
cam1_device:=/dev/video0 cam2_device:=none` on the host; `make aruco` then runs the detector + EKF on it.

Terminal B:

```bash
make mocap_record NAME=calib
```

Watch `/cam1/debug_image` (`make run CMD="ros2 run rqt_image_view rqt_image_view /cam1/debug_image"`): steady axes mean a
good detection; flipping axes mean PnP ambiguity of a small or far marker.

Move the plate under the camera for **60-120 s**:

* cover the **whole footprint**, corners and edges (at 1 m below the camera about +-0.7 m x +-0.4 m)
* several **heights**, floor to about 1.5 m
* **tilt** +-20-30 degrees both ways and a full **yaw** circle (rotation separates "where the camera is" from "where the marker sits on the body")
* **slowly** (under 0.5 m/s; faster frames are dropped as blurred), pause now and then
* do not hide the balls from the mocap or the marker from the camera

Ctrl-C. The bag is `mocap_bags/calib_<date>_<time>/`.

## Solve

```bash
make mocap_extrinsics BAG=mocap_bags/calib_20261118_101500 MARKER_MM=50
```

```
  time offset, coarse (position only): +12.5 ms  (14.2 mm)
  frames used: 2830 of 2911 (no mocap: 20, faster than 0.6 m/s: 61)
  time offset, final: dt = +11.0 ms
camera 1 in the mocap frame
  position          [0.0412, 0.0533, 2.9402] m    (1-sigma [0.6, 0.7, 0.5] mm)
  optical axis      [-0.06, 0.08, -0.995]  (5.70 deg from straight down)
marker on the rigid body (T_BM)
  centre            [1.2, -3.4, 8.0] mm
fit
  corner reprojection RMS 0.45 px
```

**Good:** reprojection RMS below 1 px, camera 1-sigma below 2-3 mm, **no WARNING lines**. A warning says what was missing
(more area, higher plate, more rotation): record again.

Options via `ARGS=`: `--pivot x,y,z` and `--pivot-sigma` (where you think the marker centre is on the body, default 0,0,0 +- 3 cm),
`--max-speed 0.6`, `--time-offset` (skip the search), `--base-cameras` (whose intrinsics and marker section to keep),
`--mocap-topic`, `--camera`. Variables: `DRONE` (marker id, default 1), `MARKER_MM=60,50,40` (drone K uses its own size).

## Outputs (`calibration/output/`, git-ignored)

| File | Contents |
|---|---|
| `cameras_mocap.yaml` | a normal cameras file (intrinsics and marker section as `cameras_calibrated.yaml`) with the camera pose in the **mocap** frame, plus a `mocap:` section: `time_offset_s`, `body_to_marker` (T_BM), residuals, the bag used |
| `cameras_mocap_report.txt` | the printout above |
| `cameras_mocap_residuals.png` | residuals over time, coverage map, time-offset curve |

Use it with `make aruco 1 ARGS="cameras_file:=$PWD/calibration/output/cameras_mocap.yaml dictionary:=CUSTOM_3X3"` so every camera topic is in the
mocap frame. If `cameras_mocap.yaml` exists, `make mocap*` automatically passes it to the receiver (adds `/mocap/plate/drone_pose`).

## How the fit works

For every frame *i* that saw the marker (C camera, M marker, W mocap world, B rigid body):

    T_WC . T_CM(i) = T_WB(i) . T_BM

`T_WB(i)` is the mocap pose interpolated at the exposure stamp + dt. Unknowns: **T_WC** and **T_BM** (12 numbers).

1. **dt**: grid search for the time shift that makes both trajectories most rigidly alike.
2. **First fit** on the PnP poses: Umeyama, then Levenberg-Marquardt with Huber reweighting; each frame keeps whichever of the two IPPE solutions agrees with the mocap.
3. **dt refined** with the full model.
4. **Final fit** on the **corner reprojection error** in pixels. A 5 cm marker 2-3 m away has about 2 cm depth noise per frame along the viewing ray while its corners are sub-pixel; minimising pixels removes the bias a 3D fit picks up (about 1 cm in the synthetic test).

1-sigma values come from the Gauss-Newton covariance. `test/test_extrinsics.py` checks the whole fit on synthetic data
(camera within 4 mm and 0.2 degrees, dt within 2 ms).

## Notes

* The camera's own mocap body (`/mocap/camera/pose`) is recorded too: a sanity check. Expect a fixed offset of a few cm and degrees (the balls are not at the optical centre).
* Mocap IR strobes can flicker in the C920 image: check `/cam1/debug/compressed`.
* Do not shift the camera output origin during calibration or test runs (see [07](07-recording-analysis.md)).
