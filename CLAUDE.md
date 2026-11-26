# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

# Drona Aviation / ARIITK — MagisV2 drone swarm (ROS 2 Foxy + Gazebo 11)

Camera-based (ArUco) indoor tracking of Pluto/Magis drones. Read the package READMEs in `src/*/README.md` first.

## Layout (colcon packages in `src/`)
- `MagisV2/` — flight firmware + SITL (not a ROS package; built by `make fw` / `make build`).
- `magis_gazebo/` — models (`magis_x2`, `c920_camera`), worlds (`worlds/aruco_room.world` = camera room), render_model.py.
- `aruco_detection/` — ArUco detection + EKF + camera intrinsics/poses (`config/cameras_{sim,real}*.yaml`), `geometry.py`.
- `aruco_detection_msgs/` — messages. `magisros/` — ROS node per drone (MSP bridge) + `drone_odom_publisher`.
- `ekf_fusion/` — C++ PX4-ekf2-style EKF per drone (IMU + camera + ToF + FC attitude) -> `/ekf2/droneK/odom` (also `/ekf2/droneK/{diag,camera_pnp}`), mode `px4` only; every number in `config/*.yaml`; switches in `magis_bringup/config/estimation.yaml`.
- `magis_swarm_control/` — C++ swarm controller (one node: mission FSM, formations, waves, low level; `ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true`, commands on `/swarm/command`; replaces the old Python `magis_control`). `magis_bringup/` — launch (`launch/sim.launch.py`, `real.launch.py`), Docker, **the Makefile**.
- `magis_mocap_udp/` — lab ROS 1 mocap over UDP -> `/real/mocap/<body>/{pose,velocity}` per rigid body (camera, aruco_marker1, drone1; PoseStamped + TwistStamped, both in the inertial frame; sender `lab_pc/ros1_udp_sender_pose_velocity.py`, packet `!I45d`), consumed by `drone_odom_publisher source:=pose_velocity` (packet slots 1/2/3, `MOCAP_NAMES`); `make mocap` / `mocap_extrinsics RUN=...` (camera pose in the mocap frame -> `calibration/output/cameras_mocap.yaml`) / `mocap_probe`. Lab-PC sender in `lab_pc/`, lab launch file `rishabh_inter_iit.launch` (root). Docs: `docs/mocap/`.
- `localization_eval/` — the ACCURACY TEST of the vision positioning (profile `real-vision-test`, no flight): `truth_node` (mocap body of the ArUco plate -> base_link truth `/eval/truth/droneK/odom`), `eval_node` (raw detection `/raw_aruco_detection/droneK/odom` vs EKF `/ekf2/droneK/odom` vs truth: live 3x3 window, `/eval/error/...`, CSV per run), `localization_report`, `localization_runs`, `bag_player_node`; settings `config/eval.yaml`; `make eval|record|runs|report|replay`; runs in `~/.magis/vision_tests`. `raw_pose_node` (package aruco_detection, started by `make aruco`) publishes the raw detection. The old `make mocap_record` / `mocap_compare` are gone.
- `pluto_ros2_package/` — original Pluto ROS package. `calibration/`.

## Commands (run from repo root; everything runs in Docker)
- PROFILES: choose the test once, `make use real-camera | real-mocap | real-vision-test | gazebo-camera` (kept in the git-ignored `.magis_profile`, `make use` shows it; files in `src/magis_bringup/profiles/`), then the same short commands in one terminal each: `make camera`, `make aruco`, `make drones`, `make ekf_fusion`, `make mocap`, `make controller` (every one prints `profile: ...`; a command that is no step of the profile says so). real-camera: camera aruco drones ekf_fusion controller. real-mocap: mocap drones controller. gazebo-camera (simulation, NO ground truth anywhere): camera (Gazebo + room + camera -> `/gazebo/camera/{image_raw,camera_info}`) aruco (-> `/gazebo/camera/markers`) drones (drones + SITL + magisros placed into that Gazebo, `COUNT=N`) ekf_fusion (TOF true, ToF from a Gazebo ray sensor `/droneK/magisros/tof`) controller (use_sim_time true). real-vision-test (accuracy test, no flight, drone connected by magisros only): mocap camera aruco drones ekf_fusion eval record, then `make runs|report|replay` (see localization_eval). Everything of the simulation is named `/gazebo/...` like `/real/...`. The Gazebo ground truth `/droneK/gz/odom` exists only with `truth:=true` of `sim.launch.py` (offline check, nothing reads it).
- `make build` build workspace; `make drones_check` (drones reachable?); `make help`; `make stop`. (The old `make sim`, `make sim_aruco`, `make real [mocap|camera]` are gone: they are the profiles above.)
- Mocap test = `make use real-mocap`, then `make mocap` (UDP receiver -> `/real/mocap/<body>/{pose,velocity}`; up to 6 bodies per packet (`!I90d`): `camera,drone1..drone4,aruco_marker1`, same order as `bodies` of the lab sender), `make drones` (drones + `drone_odom_publisher`, topics in `src/magis_bringup/config/real.yaml`), `make controller`. Each target is its own container, `make dev` = a shell to inspect topics.
- Real drones fly the enabled drones of `src/magis_bringup/config/drones.yaml`, or `FCU=...`; `make drones_check` checks them. CAMERA TEST = `make use real-camera` + 5 terminals, each checked before the next: `make camera` (MODE=usb|browser; package `camera_driver`, settings `src/camera_driver/config/camera_driver.yaml`; usb = `/dev/cam1`, or `CAM_DEVICE=/dev/videoN`) -> `/real/camera/image_raw/compressed` + `camera_info`; `make aruco` -> `/real/camera/markers`; `make drones` (magisros only; IMU rates `camera:` in `real.yaml`); `make ekf_fusion TOF=true|false` (settings `src/ekf_fusion/config/real.yaml`) -> `/droneK/odom`; `make controller`. `make docker_app` = standalone image from the root `Dockerfile`.
- The root `Makefile` only includes `src/magis_bringup/Makefile`, where all the targets live. Image `magis-sim:foxy` (`make docker`, `WITH_ISAAC=0` = sim-only image).
- `make dev` = interactive ROS 2 shell in the container (alias `cb` = colcon build + source); `make run CMD='...'` = one command in the sourced workspace.
- Tests: `src/aruco_detection/test` (pytest), `src/ekf_fusion/test` (gtest `ekf_fusion_tests`, no ROS needed). `make test` runs both (`magis_swarm_control` has no test folder).
  Single test: `make run CMD='cd src/aruco_detection && python3 -m pytest -q test/test_geometry.py -k <name>'` or
  `make run CMD='build/ekf_fusion/ekf_fusion_tests --gtest_filter=<Suite>.<Test>'`.
- CI (`.github/workflows/ci.yml`, PRs/pushes to `main`): `make docker WITH_ISAAC=0 && make build && make test`.
- Odometry for the swarm controller always comes from an estimator: ekf_fusion (PX4-style EKF on the marker corners, real or Gazebo camera) or the lab mocap; never from the simulator's ground truth. There is no first-stage EKF: detector -> `/real/camera/markers` or `/gazebo/camera/markers` -> `ekf_fusion` (mode px4 only).

## Conventions / gotchas
- World frame = ENU, origin at floor centre, z up. Drone K is namespace `/droneK`, and K is the ArUco id of the marker on the drone (`aruco_id` in `drones.yaml`, or `IDS=1,3,4`; make drones/ekf_fusion/controller follow it); the EKF topics are `/ekf2/droneK/{odom,diag,camera_pnp}`; odom `/droneK/odom`, camera chain: `/camK/markers` (real: `/real/camera/markers`) -> `/ekf2/droneK/odom`.
- FINAL setup (competition allows ONE camera): room 3 x 3 x 3 m; one C920x flat on the roof centre (0,0,3.0) looking down (0.5 deg tilt:
  exactly vertical is a Gazebo rpy gimbal lock), 1920x1080, hfov 70.4 (fx 1360.9), `/cam1/image_raw` + `/cam1/camera_info`;
  `config/cameras_sim.yaml` (sim) and `cameras_real.yaml` (nominal real). Detector and EKF take K from camera_info.
  Markers: 6 cm (60 mm) custom 3x3 dictionary (`aruco_detection/marker_dict.py`, `MARKER_DICT=3x3`; `4x4` also works), `MARKER_CM`.
  Footprint at h below the camera: x +-0.70 h, y +-0.40 h, so flight is at ~1.0 m (takeoff 1.0 m, drone spacing 0.4 m).
  4 drones: see `src/ekf_fusion/docs/RESULTS.md`.
- Real world: `calibration/` (chessboard intrinsics -> `calibrate_roof.py`/`locate_roof_camera.py` with a ChArUco board lying on the floor
  -> `output/cameras_calibrated.yaml` = exact camera pose in ENU, which makes `/ekf2/droneK/odom` metric ENU). See calibration/SETUP.md.
- Check the detections: `rqt_image_view` on `/camK/debug_image` (real: `/real/camera/debug_image`).
- `make start` (all four profiles; real-vision-test: one drone, no controller, then `make eval`/`record` by hand): the whole profile in one tmux session `magis` (panes: steps of the profile, live topic checklist, controller). Each step is started only after the gate of the previous one passed (its topics flow; lists in `src/magis_bringup/scripts/start_gates.py`, waiter/monitor `start_ros.py`, tmux `start.py`); a failing gate stops the chain, the status line turns red, logs in `~/.magis/logs/<time>/`. `GATE_TIMEOUT=90` (default 60 s, Gazebo 120 s); `make stop` closes it. Ctrl-b d leaves the session.
- Look at topics with `make topics | hz T=... | echo T=... [SEC=3] | info T=...` or in `make dev`, NOT in a plain terminal: the host (ROS 2 Humble) does not know our custom messages (`aruco_detection_msgs`, `magisros_msgs`) and answers "The message type ... is invalid". `make camera` (real profiles and gazebo) runs the camera driver AND the ArUco detector in one container and finds the USB camera by name (`CAM_MATCH`, default C920; `CAM_DEVICE=/dev/videoN` overrides).
- `aruco_room.world` has no walls/floor markers; the yellow 3x3 m floor outline is a visual-only virtual boundary — keep drones inside.
- Sim ROS domain: domain 0 can have a foreign /clock (use another ROS_DOMAIN_ID); if no /clock, try `DDS_UDP=1`.
- Stop magis-* containers after a scenario finishes.
- Don't commit `build/ install/ log/`.
