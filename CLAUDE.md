# Drona Aviation / ARIITK — MagisV2 drone swarm (ROS 2 Foxy + Gazebo 11)

Camera-based (ArUco) indoor tracking of Pluto/Magis drones. Read the package READMEs in `src/*/README.md` first.

## Layout (colcon packages in `src/`)
- `MagisV2/` — flight firmware + SITL (not a ROS package; built by `make fw` / `make build`).
- `magis_gazebo/` — models (`magis_x2`, `c920_camera`), worlds (`worlds/aruco_room.world` = camera room), render_model.py.
- `magis_aruco/` — ArUco detection + EKF + camera intrinsics/poses (`config/cameras_{sim,real}*.yaml`), `geometry.py`.
- `magis_aruco_msgs/` — messages. `magisros/` — ROS node per drone (MSP bridge) + `magis_mocap`.
- `magis_control/` — controllers. `magis_bringup/` — launch (`launch/sim.launch.py`, `real.launch.py`), Docker, **the Makefile**.
- `pluto_ros2_package/` — original Pluto ROS package. `calibration/`, `external_tracking_ekf/` (report.md = design reference).

## Commands (run from repo root; everything runs in Docker)
- `make build` build workspace; `make sim 4` plain sim; `make sim_aruco [N]` camera sim (default 4 drones);
  `make real FCU=...`; `make aruco`; `make help`; `make stop`.
- Tests: `src/magis_aruco/test` (pytest), `make sim_aruco_check`.

## Conventions / gotchas
- World frame = ENU, origin at floor centre, z up. Drone K is namespace `/droneK`; odom `/droneK/odom`, camera odom `/droneK/odom_in`.
- Sim cameras `cam1`,`cam2` (ceiling, z=2.9, at y=∓1.2) publish `/camN/image_raw` and `/camN/camera_info` at 1920x1080
  (hfov 70.4°, fx≈1360). The detector and EKF take K from camera_info (yaml is the fallback). Keep `cameras_sim*.yaml` in sync with the xacro.
- Markers: `MARKER_DICT=3x3` (default, custom dictionary `magis_aruco/marker_dict.py`) or `4x4`; `MARKER_CM`. Two cameras cannot cover the
  whole room: the layout is tuned for the 4-drone flight area (x ±1.1, y ±0.7, z 1.3-1.7). `CAM_LAYOUT=corner` = roof corners (worse).
- Check: `RQT=1` in the env of `aruco_sim_check.sh` opens rqt_image_view on `/camK/debug_image`.
- `aruco_room.world` has no walls/floor markers; the yellow 4x4 m floor outline is a visual-only virtual boundary — keep drones inside.
- Sim ROS domain: domain 0 can have a foreign /clock (use another ROS_DOMAIN_ID); if no /clock, try `DDS_UDP=1`.
- Stop magis-* containers after a scenario finishes.
- Don't commit `build/ install/ log/`.
