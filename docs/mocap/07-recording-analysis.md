# 07. Recording test runs and analysing them

## Record

Restart the camera in the **mocap frame**, then one bag per test:

```bash
# terminal A
make aruco 1 ARGS="cameras_file:=$PWD/calibration/output/cameras_mocap.yaml dictionary:=CUSTOM_3X3"   # camera node running (see 06)
# terminal B
make mocap_record NAME=static_centre      # Ctrl-C when done
make mocap_record NAME=hand_sweep
make mocap_record NAME=flight1 IMAGES=1   # IMAGES=1 also records compressed camera + debug image (big)
```

`make mocap_record [N] NAME=x [IMAGES=1]` starts the receiver, waits 3 s, takes the cameras file from `CAMERAS_FILE` (the one magis_fusion runs with), checks `/real/mocap/aruco_marker1/pose`, then runs `ros2 bag record` into `mocap_bags/x_<date>_<time>/`. `N` is the number
of drones whose topics are recorded.

Suggested runs: static at about 9 grid points (centre, edges, corners) and 3 heights, 10 s each; slow hand sweeps; yaw turns;
fast moves (lag); real flight; covering the marker for a moment (dropouts).

### Bag contents

| Topic | Type | What |
|---|---|---|
| `/real/mocap/camera/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 1: the camera's mocap rigid body |
| `/real/mocap/aruco_marker1/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 2: the ArUco plate's rigid body (what `mocap_extrinsics` / `mocap_compare` use) |
| `/real/mocap/drone1/pose` | `geometry_msgs/PoseStamped` (+ `/velocity`, `TwistStamped`) | packet body 3 (3-body `!I45d` packets): the drone's rigid body |
| `/real/camera/markers` | `magis_aruco_msgs/MarkerDetections` | corner pixels of every detection (lets you redo everything offline) |
| `/real/camera/camera_info` | CameraInfo | intrinsics |
| `/droneK/ekf2/px4/odom`, `/droneK/ekf2/camera_pnp`, `/droneK/odom` | Odometry | the EKF output, its raw per-frame PnP, what the drone uses |
| `/droneK/ekf2/px4/diag` | DiagnosticArray | EKF state |
| `/tf_static` | | |
| `/real/camera/image_raw/compressed`, `/real/camera/debug/compressed` | CompressedImage | only with `IMAGES=1` |


Next to the bag: `meta.yaml` (name, date, cameras file, `world_offset`, `attitude_offset_deg`, drones, port, body names,
stamp mode), `cameras_runtime.yaml` (copy of the cameras file `make aruco` ran with) and `receiver.log`. The `world_offset` /
`attitude_offset_deg` entries are empty here because this `magis_aruco` has no such parameters.

Live view: `make run CMD="ros2 run rqt_plot rqt_plot /real/mocap/aruco_marker1/pose/pose/position/x /drone1/ekf2/px4/odom/pose/pose/position/x"`.

## Analyse

```bash
make mocap_compare BAG=mocap_bags/hand_sweep_20261118_103000 MARKER_MM=50
```

Truth is `/real/mocap/aruco_marker1/pose` moved to `base_link` with `T_BM` and shifted by the calibrated `dt`. Compared sources:

| Source | What |
|---|---|
| `pnp` | single-frame PnP recomputed from `/real/camera/markers` with the mocap extrinsics: the pure measurement accuracy |
| `ekf2_px4` | the live PX4-style EKF output of magis_fusion (only where the topic was recorded) |

For each source: bias, std, RMSE, p95, max of x/y/z and roll/pitch/yaw, plus the **lag** against the mocap. Output in
`<bag>/compare/`: `report.txt`, `<source>.csv` (columns `t, aruco_x..yaw, mocap_x..yaw, err_x..err_yaw`), and
`*_trajectory.png` / `*_errors.png` (histograms, error map over the floor).

If the bag was recorded while magis_fusion ran with another cameras file (e.g. `cameras_calibrated.yaml`) it still works: the estimate
is converted with `cameras_runtime.yaml` from the bag folder.

## Rules for clean data

* Do not shift the camera origin or attitude during these runs (the working repo's `WORLD_OFFSET` / `ATT_OFFSET` / `make aruco_zero` do not exist in this repo's `magis_aruco`); any shift moves the camera output away from the mocap frame.
* Use `y_up` consistently (`MOCAP_YUP=true` on **every** `make mocap*` command if the world is Y-up).
* Keep `MARKER_MM` identical for `mocap_extrinsics` and `mocap_compare`.
