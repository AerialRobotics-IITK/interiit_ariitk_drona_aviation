# localization_eval: accuracy test of the vision positioning against the mocap

A test with **no flight**. One or more drones (carried by hand or standing), each carrying its ArUco marker, are seen by the camera; the
mocap measures each drone and the camera at the same time. **Each drone is compared with its own mocap body, separately**; the drones are
never mixed. Start it with `./docker/scripts/swarm_up.sh vision_test 1,2`, then `./docker/scripts/vision_compare.sh` (live numbers) and `./docker/scripts/swarm_commands.sh` (eval with
one window per drone, record, report; see the root `docs/SCRIPTS_USAGE.md`). Three estimates of the drone's pose are compared, live and afterwards:

| Source | Topic | What it is |
|---|---|---|
| **raw detection** | `/raw_aruco_detection/droneK/odom` | single-frame PnP of the corner pixels (`make aruco`), no filter. Velocity = difference of two frames (noisy). |
| **EKF** | `/ekf2/droneK/odom` | `ekf_fusion`: the same camera + the drone's IMU, attitude (and ToF) from `magisros` |
| **mocap truth** | `/eval/truth/droneK/odom` | the mocap body of the drone itself, `/real/mocap/droneK/{pose,velocity}` (`truth_node`, `truth.source: mocap_drone`); its origin is the base_link unless `truth.body_to_base_m` says otherwise. The old way (the mocap body of an ArUco plate + T_BM) is `truth.source: mocap`. The `charuco` stand is not used. |

K is the ArUco id of the marker on the drone. All three are for the drone's **base_link**, in the **same world frame** (the frame of the
camera pose file given to `make aruco` and `make ekf_fusion`; in this test it is the camera pose **in the mocap frame**, so raw, EKF and
mocap share the mocap's inertial frame).

## The profile `real-vision-test`

```bash
make use real-vision-test
make mocap          # 1  UDP receiver of the lab PC: /real/mocap/{camera,charuco}/{pose,velocity}
make camera         # 2  the camera driver
make aruco          # 3  the detector + the raw detection  -> /real/camera/markers, /raw_aruco_detection/droneK/odom
make drones         # 4  the real drone through magisros (IMU, attitude, altitude); no flight, there is no controller step
make ekf_fusion     # 5  -> /ekf2/droneK/odom
make eval NAME=static_01 NOTE="drone on the floor"     # 6  the live window, error topics, CSV
make record NAME=static_01                              # 7  (optional) a bag of all the inputs
```
Each in its own terminal, each checked before the next. `PLOT=false make eval` = no window (SSH); `DRONE_PLOT=2` shows drone 2.

### First time: the camera pose in the mocap frame

```bash
make record NAME=calib                  # move drone 1 (marker 1 on it) around under the camera (mocap bodies camera and drone1 on), Ctrl-C
make mocap_extrinsics RUN=calib_...     # -> config/localization/calibration/cameras_mocap.yaml
```
`cameras_mocap.yaml` holds the camera pose in the mocap frame, where marker 1 sits on its mocap body (T_BM) and the time offset between
the mocap and the camera. `make aruco`, `make ekf_fusion` and the truth all read it (`cameras_file` / `extrinsics_file` of the profile).
Without it the nominal camera pose is used and every step prints a warning: the numbers are then not comparable.

## The live windows

Two windows per drone (`live.imu_window: false` = only the first).

**1. Position window.** A 3 x 3 figure of the last 30 s (`live.window_s`), three curves in every graph: mocap (black), raw detection
(orange), EKF (blue), plus the top view x-y on the right:

| | x / roll | y / pitch | z / yaw |
|---|---|---|---|
| position [m] | x | y | z |
| velocity [m/s] | vx | vy | vz |
| orientation [deg] | roll | pitch | yaw |

The roll and pitch graphs also show the **flight controller's own roll / pitch** (green, `/droneK/magisros/attitude`; an EKF input; its yaw
is magnetic and is not drawn). In the velocity and angle graphs the y range follows the mocap and the EKF (plus a margin), because the raw
detection is much noisier; raw points further out leave the graph.

Under the graphs, the **error table** (estimate - mocap) of the last window, for the EKF and the raw detection:

```
last 30 s: est - mocap         x       y       z  |      vx      vy      vz  |    roll   pitch     yaw      units: mm | cm/s | deg
EKF  mean (offset)          -2.1     0.8   -66.7  |    -0.4     0.2   -19.8  |   -3.75   -1.95    1.32    n 3000
     rmse                    8.3    15.1    69.3  |     3.1     5.2    20.2  |    3.81    2.29    1.88
raw  mean (offset)   ...
whole run rmse:  EKF pos ... raw pos ...
FC attitude - mocap, mean of the window:  roll +1.73  pitch -1.16 deg
```

The **mean** is the constant offset; when the rmse is about the same as the mean, the error is almost all offset, not noise.

**2. IMU window.** The drone's own IMU (`/droneK/magisros/imu/data`, body FLU, the EKF's prediction input) against what it should read
according to the mocap:

| | x | y | z | |
|---|---|---|---|---|
| accelerometer [m/s^2] | ax | ay | az | \|a\| against g |
| gyro [deg/s] | gx | gy | gz | the EKF's learned accelerometer bias (diag, 1 Hz) |

"Expected from mocap" = `R^T (dv/dt + g)` from the mocap velocity and attitude (the specific force an ideal accelerometer would measure)
and the mocap body rates. The text under it gives the window means: the accelerometer, `|a|` against g, **IMU - expected** (the
accelerometer's own error in body axes: bias, scale), the gyro mean (at rest = its bias), FC attitude - mocap and the EKF's learned biases.
An accelerometer error larger than `imu.accel_bias_limit` cannot be learned by the EKF: its z position then sits below or above the
camera by a constant amount. The comparison assumes the mocap body of the drone is defined level with the nose along +x (its axes = the
IMU's axes).

In the terminal the node logs once a second the running RMSE of the raw detection and of the EKF.

## Topics of the evaluation

| Topic | Type | |
|---|---|---|
| `/eval/truth/droneK/odom` | Odometry | mocap truth for base_link, stamped on the camera clock |
| `/eval/error/<ekf\|raw>/droneK/position` | Vector3Stamped | estimate - truth [m] |
| `/eval/error/<ekf\|raw>/droneK/velocity` | Vector3Stamped | [m/s], NaN where a velocity is unknown |
| `/eval/error/<ekf\|raw>/droneK/orientation` | Vector3Stamped | roll, pitch, yaw error [rad] |
| `/eval/stats` | DiagnosticArray | running RMSE per drone and source, 1 Hz |

They are standard types: `rqt_plot` and PlotJuggler read them too. The truth is interpolated to the stamp of each estimate.

## Runs: record, list, report, replay

Every `make eval` / `make record` works in a run folder `logs/hardware/vision_tests/<NAME>_<date>_<time>/` (the same NAME within two hours shares
one folder between `eval` and `record`): `meta.yaml` (profile, drones, camera pose file, TOF, notes, git commit), the camera and extrinsics
files used, the CSVs (`ekf_`, `raw_`, `truth_drone<K>.csv`, `status_drone<K>.csv`, and `imu_drone<K>.csv` = t ax ay az gx gy gz,
`fc_attitude_drone<K>.csv` = t roll pitch yaw [rad], `ekf_diag_drone<K>.csv` = the EKF's accel / gyro bias, camera z bias, position sigma, horizon, camera age at 1 Hz), `bag/` (the inputs) and `report/`.

```bash
make runs                                       # the list: number, name, data, minutes, note, accuracy
make report RUN=latest                          # or RUN=3 (number in make runs), RUN=static_01, RUN=a,b (a table side by side)
make report RUN=latest SEGMENT=12:40            # only seconds 12 to 40 of the run;  DRONE_N=2 for one drone
make replay RUN=static_01 SET="camera.pos_noise_xy=0.003 imu.accel_noise=0.5"
```
`make report` writes `<run>/report/`: `summary.md` (per axis and 3D: rmse, mean, p95, max of position [mm], velocity [cm/s] and the three
angles [deg], for the EKF and for the raw detection; the time shift that fits best, which says whether the stamps of the camera and the mocap
agree; the EKF status changes and its coverage), `summary.json`, `overview_droneK.png` (the 3 x 3 figure of the whole run) and
`errors_droneK.png` (the errors in time).

`make replay` plays the recorded inputs back (markers, camera_info, IMU, attitude, altitude, ToF, mocap) with its own player
(`bag_player_node`: Foxy's `ros2 bag play` has no `--clock`; the player publishes `/clock` from the stamps inside the messages, so a
replay of a simulated run, whose stamps are Gazebo time, works too) through `raw_pose_node`, `ekf_fusion` (with your `SET` overrides on top
of its normal settings), `truth_node` and `eval_node`, into a **new** run folder `<run>_replay_...` and prints its report: change a filter
setting and see the errors without going back to the lab. Play at `RATE=1` (the default): faster rates can starve the filter's timeouts.
`make record` subscribes best-effort to the detector's markers and the mocap streams (`config/bag_qos.yaml`), otherwise the bag would hold none.

## Settings: `config/eval.yaml`

Topics, the truth source and the mocap body names (`drone_body: drone{k}`, `body_to_base_m`; old way `body: aruco_marker{k}`), the extrinsics file (only its camera pose and time offset are used by `mocap_drone`), the velocity timeout, `marker_dz`, the camera-motion warning, the
truth gap, the warm-up of the running RMSE, the window length. A missing key stops the node. The mocap receiver's `body_names`
(`config/real.yaml`) must name the bodies `camera` and `drone<K>` of the drones under test (the default does: `camera, drone1..drone4, charuco`).

## Things to know

* **The camera must stay fixed** during a run (the camera pose file is a constant); the mocap camera body is watched and a warning says when it moved.
* The comparison point is base_link (the marker plane is `marker_dz` = 32 mm above it, the same value the raw node and the EKF use); the
  truth velocity includes the lever arm w x r.
* A large mean 3D error (the report says so above 30 mm) is a frame or offset problem (wrong camera pose file, wrong plate offset), not noise.
* Dry run without the lab: profile `gazebo-camera`, `make drones TRUTH=true`, then `make eval` (truth from Gazebo, for testing this tool only).

## Files

| File | What |
|---|---|
| `localization_eval/truth_node.py` | mocap body -> base_link truth (T_BM, time offset, lever arm) |
| `localization_eval/eval_node.py` | live comparison, error topics, stats, CSV, the window |
| `localization_eval/core.py`, `plots.py` | the maths (errors, statistics, lag) and the 3 x 3 figure (no ROS) |
| `localization_eval/report.py`, `runs.py` | `make report`, `make runs` / run folders |
| `launch/eval.launch.py`, `launch/replay.launch.py` | `make eval`, `make replay` |
| `config/eval.yaml` | every setting |
| `../aruco_detection/aruco_detection/raw_pose_node.py`, `pnp.py` | the raw detection topic |
