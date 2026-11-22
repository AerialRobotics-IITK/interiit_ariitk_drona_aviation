# Drona Aviation / ARIITK — MagisV2 drone swarm (ROS 2 Foxy + Gazebo 11)

Camera-based (ArUco) indoor tracking of Pluto/Magis drones. Read the package READMEs in `src/*/README.md` first.

## Layout (colcon packages in `src/`)
- `MagisV2/` — flight firmware + SITL (not a ROS package; built by `make fw` / `make build`).
- `magis_gazebo/` — models (`magis_x2`, `c920_camera`), worlds (`worlds/aruco_room.world` = camera room), render_model.py.
- `magis_aruco/` — ArUco detection + EKF + camera intrinsics/poses (`config/cameras_{sim,real}*.yaml`), `geometry.py`.
- `magis_aruco_msgs/` — messages. `magisros/` — ROS node per drone (MSP bridge) + `magis_mocap`.
- `magis_mocap_udp/` — lab ROS 1 mocap over UDP -> `/mocap/plate/*` (ArUco plate) + `/mocap/camera/*` (camera body); `make mocap_record` / `mocap_extrinsics` (camera pose in the mocap frame -> `calibration/output/cameras_mocap.yaml`) / `mocap_compare` (accuracy). See its README.
- `magis_control/` — controllers. `magis_bringup/` — launch (`launch/sim.launch.py`, `real.launch.py`), Docker, **the Makefile**.
- `pluto_ros2_package/` — original Pluto ROS package. `calibration/`.

## Commands (run from repo root; everything runs in Docker)
- `make build` build workspace; `make sim 4` plain sim; `make sim_aruco [N]` camera sim (default 4 drones);
  `make real FCU=...`; `make aruco`; `make help`; `make stop`.
- Tests: `src/magis_aruco/test` (pytest), `make sim_aruco_check`.

## Conventions / gotchas
- World frame = ENU, origin at floor centre, z up. Drone K is namespace `/droneK`; odom `/droneK/odom`; camera odom: raw per-frame PnP `/droneK/odom_in`, EKF-filtered `/droneK/odom_filtered` (feeds mocap -> `/droneK/odom`).
- FINAL setup (competition allows ONE camera): room 3 x 3 x 3 m; one C920x flat on the roof centre (0,0,3.0) looking down (0.5 deg tilt:
  exactly vertical is a Gazebo rpy gimbal lock), `/cam1/image_raw` + `/cam1/camera_info`; real camera = **Logitech C920 at 1920x1080** MJPG 30 fps, fixed focus, and the sim camera is the same (hfov 70.4, fx 1360.9; the true lens comes from `make aruco_calib`). 5 cm markers pass at 1080p (~10 mm); at 720p (not used) a 5 cm marker is only ~15 px on the floor start and drone 4 is never detected (6 cm needed);
  `cameras_real.yaml` is used by the real run AND by the sim (`make sim_aruco`: pose from it, nominal lens; `CAMERAS_FILE=` overrides; `cameras_sim.yaml` is no longer read). Detector and EKF take K from camera_info.
  Markers: 5 cm custom 3x3 dictionary (`magis_aruco/marker_dict.py`, `MARKER_DICT=3x3`; `4x4` also works), `MARKER_CM`.
  Footprint at h below the camera: x +-0.70 h, y +-0.40 h, so flight is at ~1.0 m (flight_check defaults: takeoff_z 1.0,
  drone_spacing 0.4, lateral_scale 0.65, z_scale 0.5). 4 drones: 100 % tracked, ~10 mm RMSE, 0.15 deg yaw.
- Real world: `calibration/` (`make aruco_calib` = ROS camera_calibration chessboard intrinsics, then `locate_roof_camera.py` with a ChArUco board lying on the floor
  -> `output/cameras_calibrated.yaml` = exact camera pose in ENU, which makes `/droneK/odom_in` metric ENU). `make aruco_plot` = live plot of odom_filtered; real runs use adaptive EKF process noise (`adaptive_q`, r_px_x 1.5; sim off). `make aruco N CAM1=/dev/video0 MARKER_MM=60,50,40` picks that file up automatically (per-drone marker sizes, 3x3 dict, camera node 1080p). See calibration/SETUP.md.
- Check: `RQT=1` in the env of `aruco_sim_check.sh` opens rqt_image_view on `/camK/debug_image`.
- `aruco_room.world` has no walls/floor markers; the yellow 3x3 m floor outline is a visual-only virtual boundary — keep drones inside.
- Sim ROS domain: domain 0 can have a foreign /clock (use another ROS_DOMAIN_ID); if no /clock, try `DDS_UDP=1`.
- Stop magis-* containers after a scenario finishes.
- Don't commit `build/ install/ log/`.
