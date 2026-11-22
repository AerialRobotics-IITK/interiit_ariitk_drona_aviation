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
- Two sim methods, both with the CALIBRATED camera (fitted lens fx 1415.7, calibrated roof pose, `magis_aruco/config/camera_error_c920.yaml`): `make sim_aruco[_check]` = Gazebo's ideal picture;
  `make sim_aruco_real[_check]` = the real C920x's blur / noise / JPEG / dropped frames / latency (`magis_aruco/camera_realism.py`, `camera_degrade_node`), EKF told a calibration's lens
  (`CAM_PROFILE=real_uncalibrated`: the nominal lens `make aruco` uses today). Report: `evaluations/realism/REPORT.md`.

## Conventions / gotchas
- World frame = ENU, origin at floor centre, z up. Drone K is namespace `/droneK`; odom `/droneK/odom`; camera odom: raw per-frame PnP `/droneK/odom_in`, EKF-filtered `/droneK/odom_filtered` (feeds mocap -> `/droneK/odom`).
- FINAL setup (competition allows ONE camera): room 3 x 3 x 3 m; one C920x flat on the roof centre (nominal (0,0,3.0) looking down, 0.5 deg tilt: exactly vertical is a Gazebo rpy gimbal lock; the CALIBRATED pose of the real room
  is 6 deg off vertical at z 3.05), `/cam1/image_raw` + `/cam1/camera_info`; real camera = **Logitech C920 at 1920x1080** MJPG 30 fps, fixed focus, and the sim camera is the same lens: nominal hfov 70.4 / fx 1360.9, but the REAL lens fitted on the mocap recordings is fx 1415.7 (cx 966.6, cy 509.9), which is what both sim methods render (`make aruco_calib` measures it for real). 5 cm markers pass at 1080p (~10 mm); at 720p (not used) a 5 cm marker is only ~15 px on the floor start and drone 4 is never detected (6 cm needed);
  `cameras_real.yaml` is the nominal start file of the real run. The sim (`make sim_aruco[_real]`) puts the camera at the CALIBRATED roof pose (`camera_error_c920.yaml`; `CAMERAS_FILE=` overrides the pose) and writes `~/.magis/sitl/cameras_truth.yaml` (what Gazebo renders) and `cameras_sim.yaml` (what the detector / EKF are told). Detector and EKF take K from camera_info (the camera degrade node publishes the belief lens; the ideal method reads the file).
  Markers: 5 cm custom 3x3 dictionary (`magis_aruco/marker_dict.py`, `MARKER_DICT=3x3`; `4x4` also works), `MARKER_CM`.
  Footprint at h below the camera: x +-0.70 h, y +-0.40 h, so flight is at ~1.0 m (flight_check defaults: takeoff_z 1.0,
  drone_spacing 0.4, lateral_scale 0.65, z_scale 0.5; pattern centred on `SPAWN`). 4 drones, closed loop: ideal camera 100 % tracked, 13-15 mm RMSE; real-camera picture 100 %, 44-50 mm.
- Real world: `calibration/` (`make aruco_calib` = ROS camera_calibration chessboard intrinsics, then `locate_roof_camera.py` with a ChArUco board lying on the floor
  -> `output/cameras_calibrated.yaml` = exact camera pose in ENU, which makes `/droneK/odom_in` metric ENU). `make aruco_plot` = live plot of odom_filtered; real runs use adaptive EKF process noise (`adaptive_q`, r_px_x 1.5), tilt states with an 8 deg level prior and the blur edge-loss correction (sim_aruco_real too; `make sim_aruco` off). `make aruco N CAM1=/dev/video0 MARKER_MM=60,50,40` picks that file up automatically (per-drone marker sizes, 3x3 dict, camera node 1080p). See calibration/SETUP.md.
- Check: `RQT=1` in the env of `aruco_sim_check.sh` opens rqt_image_view on `/camK/debug_image`.
- `aruco_room.world` has no walls/floor markers; the yellow 3x3 m floor outline is a visual-only virtual boundary — keep drones inside.
- Sim ROS domain: domain 0 can have a foreign /clock (use another ROS_DOMAIN_ID); if no /clock, try `DDS_UDP=1`.
- Formation checks (headless): `make sim_aruco[_real]_formation_check [N]` = line -> circle -> circle_45 -> line_y -> line; drones on separate altitude layers; slots assigned for >= 0.18 m horizontal clearance
  (a drone above another hides its marker from the roof camera). 4 drones pass with both cameras; 6 need `ARGS="spacing:=0.6 cam_timeout:=0.8" CONTROL_ARGS="... odom_timeout:=0.8"` on a loaded 12-core machine.
- The real camera blurs a moving marker like a ~27 ms exposure (not the 5 ms set): the marker is lost above ~0.4 m/s, so fly camera odometry slowly (`CONTROL_ARGS`, 0.25 m/s in the real checks).
- The calibrated roof camera looks 6 deg off vertical and its principal point is 30 px high: at 1 m flight height it only sees y > -0.45 (SPAWN default -0.08,0.23 = the middle of its view).
- Foxy rclpy: assigning `bytes` to `Image.data` costs ~120 ms per 1080p frame, assign an `array.array('B')`. Raw 2 MB frames get dropped by the UDP transport: publish JPEG.
- Stop magis-* containers after a scenario finishes.
- Don't commit `build/ install/ log/`.
