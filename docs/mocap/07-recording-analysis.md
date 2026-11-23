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

`make mocap_record [N] NAME=x [IMAGES=1]` starts the receiver, waits 3 s, queries the running `/aruco_ekf` for its cameras
file and offsets, checks `/mocap/plate/pose`, then runs `ros2 bag record` into `mocap_bags/x_<date>_<time>/`. `N` is the number
of drones whose topics are recorded.

Suggested runs: static at about 9 grid points (centre, edges, corners) and 3 heights, 10 s each; slow hand sweeps; yaw turns;
fast moves (lag); real flight; covering the marker for a moment (dropouts).

### Bag contents

| Topic | Type | What |
|---|---|---|
| `/mocap/plate/{pose,velocity,rpy_deg}` | PoseStamped, TwistStamped, Vector3Stamped | raw plate rigid body |
| `/mocap/camera/{pose,velocity,rpy_deg}` | same | raw camera rigid body |
| `/mocap/plate/drone_pose`, `/mocap/plate/drone_rpy_deg` | PoseStamped, Vector3Stamped | plate in the drone frame (needs `cameras_mocap.yaml`) |
| `/cam1/markers` | `magis_aruco_msgs/MarkerDetections` | corner pixels of every detection (lets you redo everything offline) |
| `/cam1/camera_info` | CameraInfo | intrinsics |
| `/droneK/odom_in`, `/droneK/odom_filtered`, `/droneK/odom` | Odometry | raw PnP, EKF output, what the drone uses |
| `/droneK/odom_in/rpy_deg`, `/droneK/odom_filtered/rpy_deg` | Vector3Stamped | their rpy in degrees |
| `/droneK/aruco_ekf/diag` | DiagnosticArray | EKF state |
| `/tf_static` | | |
| `/cam1/image_raw/compressed`, `/cam1/debug/compressed` | CompressedImage | only with `IMAGES=1` |

Topics that do not exist in this repo's `magis_aruco` (`odom_filtered`, `odom_filtered/rpy_deg`) are simply not recorded.

Next to the bag: `meta.yaml` (name, date, cameras file, `world_offset`, `attitude_offset_deg`, drones, port, plate/camera body,
stamp mode), `cameras_runtime.yaml` (copy of the cameras file `make aruco` ran with) and `receiver.log`. The `world_offset` /
`attitude_offset_deg` entries are empty here because this `magis_aruco` has no such parameters.

Live view: `make run CMD="ros2 run rqt_plot rqt_plot /mocap/plate/drone_rpy_deg/vector/z /drone1/odom_in/rpy_deg/vector/z"`.

## Analyse

```bash
make mocap_compare BAG=mocap_bags/hand_sweep_20261118_103000 MARKER_MM=50
```

Truth is `/mocap/plate/pose` moved to `base_link` with `T_BM` and shifted by the calibrated `dt`. Compared sources:

| Source | What |
|---|---|
| `pnp` | single-frame PnP recomputed from `/cam1/markers` with the mocap extrinsics: the pure measurement accuracy |
| `odom_in` | the raw odometry as published |
| `odom_filtered` | the live EKF output (only where the topic exists) |
| `ekf_replay` | the EKF core re-run offline on the recorded detections with the mocap extrinsics; tune with `EKF="key=value ..."` (e.g. `EKF="r_px_x=2.0"`) on the same data |

For each source: bias, std, RMSE, p95, max of x/y/z and roll/pitch/yaw, plus the **lag** against the mocap. Output in
`<bag>/compare/`: `report.txt`, `<source>.csv` (columns `t, aruco_x..yaw, mocap_x..yaw, err_x..err_yaw`), and
`*_trajectory.png` / `*_errors.png` (histograms, error map over the floor).

If the bag was recorded while `make aruco` ran with another cameras file (e.g. `cameras_calibrated.yaml`) it still works: odometry
is converted with `cameras_runtime.yaml` from the bag folder.

`ekf_replay` builds its `EkfConfig` from `magis_aruco/config/ekf.yaml` plus the real-camera overrides (`adaptive_q`, `r_px_x 1.5`,
`estimate_tilt`, `tilt_prior_deg 8`, `blur_edge_gain 1.5`). Fields that this repo's `EkfConfig` does not have are skipped (the
overrides that exist are applied), so the replay uses the older filter here.

## Rules for clean data

* Do not shift the camera origin or attitude during these runs (the working repo's `WORLD_OFFSET` / `ATT_OFFSET` / `make aruco_zero` do not exist in this repo's `magis_aruco`); any shift moves the camera output away from the mocap frame.
* Use `y_up` consistently (`MOCAP_YUP=true` on **every** `make mocap*` command if the world is Y-up).
* Keep `MARKER_MM` identical for `mocap_extrinsics` and `mocap_compare`.
