# 09. Reference

## Make targets (`src/magis_bringup/Makefile`, run from the repo root)

| Command | What |
|---|---|
| `make mocap` | the UDP receiver (options: `config/real.yaml`), live only |
| `make drones` (after `make use real-mocap`) | the drones + `drone_odom_publisher` on `/real/mocap/{name}/{pose,velocity}` (options: `config/real.yaml`) |
| `make use real-mocap` | choose the mocap test: steps `make mocap`, `make drones`, `make controller` |
| `make record NAME=x [IMAGES=1]` | (profile real-vision-test) a bag of the inputs into the run `x_<date>_<time>` of `~/.magis/vision_tests` |
| `make eval NAME=x [NOTE=...]`, `make runs`, `make report RUN=...`, `make replay RUN=... SET=...` | the accuracy test (src/localization_eval/README.md) |
| `make mocap_extrinsics RUN=calib_... [ARGS="--pivot 0,0,0.01"]` (always marker 1; reads /real/mocap/aruco_marker1/pose and /raw_aruco_detection/drone1/odom) | -> `calibration/output/cameras_mocap.yaml` |
| `make mocap_probe` | raw UDP check, no ROS |
| `make run CMD="..."` | any command in a workspace container (e.g. `ros2 topic echo /real/mocap/aruco_marker1/pose`) |
| `make stop` | stop all `magis-*` containers (frees the UDP port) |
| `make drones FCU=... [MOCAP=false]` | real drones (+ `drone_odom_publisher` in the real-mocap profile) |

`make mocap` and `make drones` take no count.

## Variables

| Variable | Default | Meaning |
|---|---|---|
| `MOCAP_PORT` | 5555 | UDP port |
| `MOCAP_NAMES` | camera,drone1,drone2,drone3,drone4,aruco_marker1 | name per packet slot 1 to 6 -> `/real/mocap/<name>/{pose,velocity}` |
| `MOCAP_WORLD` | 0,0,0 | m, mocap frame -> room frame offset |
| `MOCAP_WORLD_YAW` | 0 | deg, mocap frame -> room frame yaw |
| `MOCAP_STAMP` | auto | `auto`, `receive`, `sender` |
| `MOCAP_YUP` | false | mocap world is Y-up |
| `MOCAP_FILE` | `calibration/output/cameras_mocap.yaml` | extrinsics file written/read |
| `MOCAP_BAGS` | `mocap_bags` | bag folder |
| `NAME` | run | bag name prefix |
| `IMAGES` | 0 | 1 = record compressed images |
| `DRONE` | 1 | marker id / drone used by the extrinsics and compare tools |

## ROS interface

| Node | Package | Topics |
|---|---|---|
| `mocap_udp_receiver` | `magis_mocap_udp` | out: `/real/mocap/camera/pose`, `/real/mocap/aruco_marker1/pose`, `/real/mocap/drone1/pose` (Odometry, nothing else) |
| `mocap_extrinsics` | `magis_mocap_udp` | offline CLI on a bag |
| `truth_node`, `eval_node`, `localization_report` | `localization_eval` | live comparison, run folders, reports |
| `drone_odom_publisher` | `magisros` | in: `/real/mocap/{name}/pose` + `/velocity`, `/vrpn_mocap/{name}/pose` or `/ekf2/{name}/odom`; out: `/{name}/odom`, `/{name}/pose`, TF |

Run the CLIs directly: `ros2 run magis_mocap_udp mocap_extrinsics <bag> --out calibration/output/cameras_mocap.yaml`.

## Files

| Path | What |
|---|---|
| `src/magis_mocap_udp/magis_mocap_udp/protocol.py` | packet formats, `decode`, `encode_two_body` |
| `.../udp_receiver_node.py` | `mocap_udp_receiver` |
| `.../probe.py` | raw UDP probe (`python3 -I probe.py [port]`) |
| `.../extrinsics.py` | hand-eye calibration + time offset |
| `.../compare.py` | accuracy report |
| `.../common.py` | bag reading, mocap series, `MARKER_DZ = 0.032`, `R_BM_DRONE`, `body_to_drone` |
| `.../se3.py` | SE(3) / quaternion / PnP / Umeyama / Levenberg-Marquardt helpers |
| `src/magis_mocap_udp/launch/mocap.launch.py` | the receiver (options from `config/real.yaml`) |
| `src/magis_mocap_udp/lab_pc/` | lab PC files: `ros1_udp_sender_pose_velocity.py`, `udp_test_send.py`, README.txt |
| `src/magis_mocap_udp/test/` | `test_protocol.py`, `test_extrinsics.py`, `make_synthetic_bag.py` |
| `rishabh_inter_iit.launch` | lab PC roslaunch: the Qualisys driver + the sender (repo root) |
| `src/magisros/magisros/magisros/drone_odom_publisher.py` | `drone_odom_publisher` |

## Dependencies

`magis_mocap_udp` needs `rclpy`, `geometry_msgs`, `nav_msgs`, `rosidl_runtime_py`, `aruco_detection`, `aruco_detection_msgs`,
`python3-opencv`, `numpy`, `yaml`, `matplotlib` (all in the Docker image). The probe, `protocol.py` and `se3.py` need only
Python + numpy. The lab-PC scripts need only `rospy`.

## Tests

```bash
make run CMD="cd src/magis_mocap_udp && python3 -m pytest -q test"
```

Outside Docker (no ROS needed for these 7 tests): `cd src/magis_mocap_udp && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test`
(the ROS `launch_testing` pytest plugin can break plain pytest on a host with ROS sourced; the variable avoids it).

`test_protocol.py` round-trips every packet format; `test_extrinsics.py` solves the calibration on synthetic data and
checks camera position (4 mm), orientation (0.2 degrees) and time offset (2 ms). `make_synthetic_bag.py` writes a synthetic
ROS 2 bag for the full pipeline.

## Version notes

* Receiver, extrinsics and compare were ported unchanged, except `compare.py`: `ekf_config()` now skips real-camera EKF
  overrides that this repo's `EkfConfig` lacks (`adaptive_q`, `estimate_tilt`, `tilt_prior_deg`, `blur_edge_gain`).
* The working repo's `aruco_detection` options used by the original README (`make aruco MARKER_MM=... CAMERAS_FILE=...
  WORLD_OFFSET=...`, `make aruco_zero`, `make aruco_plot`, `make ekf_analysis`, `make ekf_sweep`) are not part of this
  repo, and neither is `ekf_analysis/`.
