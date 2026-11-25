# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

# Drona Aviation / ARIITK — MagisV2 drone swarm (ROS 2 Foxy + Gazebo 11)

Camera-based (ArUco) indoor tracking of Pluto/Magis drones. Read the package READMEs in `src/*/README.md` first.

## Layout (colcon packages in `src/`)
- `MagisV2/` — flight firmware + SITL (not a ROS package; built by `make fw` / `make build`).
- `magis_gazebo/` — models (`magis_x2`, `c920_camera`), worlds (`worlds/aruco_room.world` = camera room), render_model.py.
- `magis_aruco/` — ArUco detection + EKF + camera intrinsics/poses (`config/cameras_{sim,real}*.yaml`), `geometry.py`.
- `magis_aruco_msgs/` — messages. `magisros/` — ROS node per drone (MSP bridge) + `drone_odom_publisher`.
- `ekf_fusion/` — C++ PX4-ekf2-style EKF per drone (IMU + camera + ToF + FC attitude) -> `/droneK/ekf2/<mode>/odom`, modes `px4` / `gazebo` (test); every number in `config/*.yaml`; switches in `magis_bringup/config/estimation.yaml`.
- `magis_swarm_control/` — C++ swarm controller (one node: mission FSM, formations, waves, low level; `ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true`, commands on `/swarm/command`; replaces the old Python `magis_control`). `magis_bringup/` — launch (`launch/sim.launch.py`, `real.launch.py`), Docker, **the Makefile**.
- `magis_mocap_udp/` — lab ROS 1 mocap over UDP -> `/real/mocap/<body>/{pose,velocity}` per rigid body (camera, aruco_marker1, drone1; PoseStamped + TwistStamped, both in the inertial frame; sender `lab_pc/ros1_udp_sender_pose_velocity.py`, packet `!I45d`), consumed by `drone_odom_publisher source:=pose_velocity` (packet slots 1/2/3, `MOCAP_NAMES`); `make mocap` / `mocap_record` / `mocap_extrinsics` (camera pose in the mocap frame -> `calibration/output/cameras_mocap.yaml`) / `mocap_compare` / `mocap_probe`. Lab-PC sender in `lab_pc/`, lab launch file `rishabh_inter_iit.launch` (root). Docs: `docs/mocap/`.
- `pluto_ros2_package/` — original Pluto ROS package. `calibration/`.

## Commands (run from repo root; everything runs in Docker)
- `make build` build workspace; `make sim 4` plain sim; `make sim_aruco [N]` camera sim (default 4 drones);
  `make real FCU=...`; `make aruco`; `make help`; `make stop`.
- Mocap test (every topic in `src/magis_bringup/config/real.yaml`): terminal A `make mocap` (UDP receiver -> `/real/mocap/<body>/{pose,velocity}`), terminal B `make real mocap` (drones + `drone_odom_publisher`: `/real/mocap/{name}/{pose,velocity}` -> `/droneK/odom`), controller in another terminal; each target is its own container, `make dev` = a shell to inspect topics.
- Real drones (`make real [mocap|camera]` flies the enabled drones of `src/magis_bringup/config/drones.yaml`, or `FCU=...`; `make drones` checks them). CAMERA TEST = 5 terminals, each checked before the next: 1 `make camera MODE=usb|browser` (package `camera_driver`, settings `src/camera_driver/config/camera_driver.yaml`; usb = `/dev/cam1`, or `CAM_DEVICE=/dev/videoN`; browser = a page on :8080) -> `/real/camera/image_raw/compressed` + `camera_info`; 2 `make aruco` (the detector, 3x3 markers by default) -> `/real/camera/markers`; 3 `make real camera` (magisros only; IMU rates `camera:` in `src/magis_bringup/config/real.yaml`); 4 `make ekf_fusion TOF=true|false` (package `ekf_fusion`, formerly magis_fusion; the PX4-style filter + `drone_odom_publisher` -> `/droneK/odom`; settings `src/ekf_fusion/config/real.yaml`); 5 the controller. `make docker_app` = standalone image from the root `Dockerfile`.
- The root `Makefile` only includes `src/magis_bringup/Makefile`, where all the targets live. Image `magis-sim:foxy` (`make docker`, `WITH_ISAAC=0` = sim-only image).
- `make dev` = interactive ROS 2 shell in the container (alias `cb` = colcon build + source); `make run CMD='...'` = one command in the sourced workspace.
- Tests: `src/magis_aruco/test` (pytest), `src/ekf_fusion/test` (gtest `ekf_fusion_tests`, no ROS needed). `make test` runs both (`magis_swarm_control` has no test folder).
  Single test: `make run CMD='cd src/magis_aruco && python3 -m pytest -q test/test_geometry.py -k <name>'` or
  `make run CMD='build/ekf_fusion/ekf_fusion_tests --gtest_filter=<Suite>.<Test>'`.
- CI (`.github/workflows/ci.yml`, PRs/pushes to `main`): `make docker WITH_ISAAC=0 && make build && make test`.
- Odometry for the swarm controller comes from Gazebo (`make sim 4 WORLD=aruco_room`, via `drone_odom_publisher`), not from ArUco (`make sim_aruco`: from ekf_fusion, the PX4-style EKF on the marker corners). There is no first-stage constant-velocity EKF any more: detector -> `/camK/markers` -> `ekf_fusion` (mode px4).

## Conventions / gotchas
- World frame = ENU, origin at floor centre, z up. Drone K is namespace `/droneK`; odom `/droneK/odom`, camera chain: `/camK/markers` (real: `/real/camera/markers`) -> `/droneK/ekf2/px4/odom`.
- FINAL setup (competition allows ONE camera): room 3 x 3 x 3 m; one C920x flat on the roof centre (0,0,3.0) looking down (0.5 deg tilt:
  exactly vertical is a Gazebo rpy gimbal lock), 1920x1080, hfov 70.4 (fx 1360.9), `/cam1/image_raw` + `/cam1/camera_info`;
  `config/cameras_sim.yaml` (sim) and `cameras_real.yaml` (nominal real). Detector and EKF take K from camera_info.
  Markers: 5 cm custom 3x3 dictionary (`magis_aruco/marker_dict.py`, `MARKER_DICT=3x3`; `4x4` also works), `MARKER_CM`.
  Footprint at h below the camera: x +-0.70 h, y +-0.40 h, so flight is at ~1.0 m (takeoff 1.0 m, drone spacing 0.4 m).
  4 drones: see `src/ekf_fusion/docs/RESULTS.md`.
- Real world: `calibration/` (chessboard intrinsics -> `calibrate_roof.py`/`locate_roof_camera.py` with a ChArUco board lying on the floor
  -> `output/cameras_calibrated.yaml` = exact camera pose in ENU, which makes `/droneK/ekf2/px4/odom` metric ENU). See calibration/SETUP.md.
- Check the detections: `rqt_image_view` on `/camK/debug_image` (real: `/real/camera/debug_image`).
- `aruco_room.world` has no walls/floor markers; the yellow 3x3 m floor outline is a visual-only virtual boundary — keep drones inside.
- Sim ROS domain: domain 0 can have a foreign /clock (use another ROS_DOMAIN_ID); if no /clock, try `DDS_UDP=1`.
- Stop magis-* containers after a scenario finishes.
- Don't commit `build/ install/ log/`.
