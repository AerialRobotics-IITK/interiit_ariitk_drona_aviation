# Drona Aviation / ARIITK — MagisV2 drone swarm (ROS 2 Foxy + Gazebo 11)

Camera-based (ArUco) indoor tracking of Pluto/Magis drones. Read the package READMEs in `src/*/README.md` first.

## Layout (colcon packages in `src/`)
- `MagisV2/` — flight firmware + SITL (not a ROS package; built by `make fw` / `make build`).
- `magis_gazebo/` — models (`magis_x2`, `c920_camera`), worlds (`worlds/aruco_room.world` = camera room), render_model.py.
- `magis_aruco/` — ArUco detection + EKF + camera intrinsics/poses (`config/cameras_{sim,real}*.yaml`), `geometry.py`.
- `magis_aruco_msgs/` — messages. `magisros/` — ROS node per drone (MSP bridge) + `magis_mocap`.
- `magis_fusion/` — C++ PX4-ekf2-style EKF per drone (IMU + camera + ToF + FC attitude) -> `/droneK/ekf2/<mode>/odom`, modes `px4` / `cascade`; every number in `config/*.yaml`; switches in `magis_bringup/config/estimation.yaml`.
- `magis_swarm_control/` — C++ swarm controller (one node: mission FSM, formations, waves, low level; `ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true`, commands on `/swarm/command`; replaces the old Python `magis_control`). `magis_bringup/` — launch (`launch/sim.launch.py`, `real.launch.py`), Docker, **the Makefile**.
- `magis_mocap_udp/` — lab ROS 1 mocap over UDP -> `/mocap/plate/*` (ArUco plate) + `/mocap/camera/*` (camera body); `make mocap` / `mocap_record` / `mocap_extrinsics` (camera pose in the mocap frame -> `calibration/output/cameras_mocap.yaml`) / `mocap_compare` / `mocap_probe`. Lab-PC senders in `lab_pc/`, root `ros1_udp_sender.py` / `ros2_udp_receiver.py`. Docs: `docs/mocap/`.
- `pluto_ros2_package/` — original Pluto ROS package. `calibration/`.

## Commands (run from repo root; everything runs in Docker)
- `make build` build workspace; `make sim 4` plain sim; `make sim_aruco [N]` camera sim (default 4 drones);
  `make real FCU=...`; `make aruco`; `make help`; `make stop`.
- Tests: `src/magis_aruco/test` (pytest), `src/magis_fusion/test` (gtest), `make sim_aruco_check`. `make test` runs both (`magis_swarm_control` has no test folder).
- On the `feature/magis-swarm-control` branch odometry comes from Gazebo (`make sim 4 WORLD=aruco_room`, no ArUco), and `make sim_aruco_check` still starts the old `magis_control` controller path: it is broken until `aruco_sim_check.sh` and `flight_check.py` are moved to `/swarm/command`.

## Conventions / gotchas
- World frame = ENU, origin at floor centre, z up. Drone K is namespace `/droneK`; odom `/droneK/odom`, camera odom `/droneK/odom_in`.
- FINAL setup (competition allows ONE camera): room 3 x 3 x 3 m; one C920x flat on the roof centre (0,0,3.0) looking down (0.5 deg tilt:
  exactly vertical is a Gazebo rpy gimbal lock), 1920x1080, hfov 70.4 (fx 1360.9), `/cam1/image_raw` + `/cam1/camera_info`;
  `config/cameras_sim.yaml` (sim) and `cameras_real.yaml` (nominal real). Detector and EKF take K from camera_info.
  Markers: 5 cm custom 3x3 dictionary (`magis_aruco/marker_dict.py`, `MARKER_DICT=3x3`; `4x4` also works), `MARKER_CM`.
  Footprint at h below the camera: x +-0.70 h, y +-0.40 h, so flight is at ~1.0 m (flight_check defaults: takeoff_z 1.0,
  drone_spacing 0.4, lateral_scale 0.65, z_scale 0.5). 4 drones: 100 % tracked, ~10 mm RMSE, 0.15 deg yaw.
- Real world: `calibration/` (chessboard intrinsics -> `calibrate_roof.py`/`locate_roof_camera.py` with a ChArUco board lying on the floor
  -> `output/cameras_calibrated.yaml` = exact camera pose in ENU, which makes `/droneK/odom_in` metric ENU). See calibration/SETUP.md.
- Check: `RQT=1` in the env of `aruco_sim_check.sh` opens rqt_image_view on `/camK/debug_image`.
- `aruco_room.world` has no walls/floor markers; the yellow 3x3 m floor outline is a visual-only virtual boundary — keep drones inside.
- Sim ROS domain: domain 0 can have a foreign /clock (use another ROS_DOMAIN_ID); if no /clock, try `DDS_UDP=1`.
- Stop magis-* containers after a scenario finishes.
- Don't commit `build/ install/ log/`.
