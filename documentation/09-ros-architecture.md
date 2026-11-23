# 9. ROS structure: nodes, topics, services, and what runs when

ROS 2 Foxy + Gazebo 11, everything in Docker (`make ...`). Drone K lives in namespace `/droneK`. The world frame is ENU (`world`). The **same topics** are used in simulation and on real drones, so the controller and the checks do not care which one they run on.

## 1. The packages and what they provide

| package | executables (nodes) | message / service types it defines or uses |
|---|---|---|
| `magisros` | `magisros_node` (one per drone), `magis_mocap` (one for all drones), `plutonode` (drop-in) | `magisros_msgs`: `State`, `Altitude`, `Rpty`, `RCIn`, `OverrideRCIn`; `TakeOff`, `CommandBool`, `CommandTOL`, `SetMode` |
| `magis_control` | `controller` (one per drone), `error_plot`, `vel_steps` | `Twist`, `Odometry`, `Rpty`, `Trigger` |
| `magis_aruco` | `aruco_camera_node`, `aruco_detector_node`, `aruco_ekf_node`, `aruco_eval_node`, `aruco_flight_check`, `aruco_formation_check`, `aruco_plot`, `aruco_fake_cameras`, `aruco_extrinsics` | `magis_aruco_msgs/MarkerDetections`, `Image`, `CompressedImage`, `CameraInfo`, `Odometry`, `DiagnosticArray` |
| `magis_gazebo` | models + worlds, Gazebo plugins `libMagisPlugin.so` (physics bridge to SITL), `libMagisPropVisual.so`, `libgazebo_ros_p3d.so` (truth), `libgazebo_ros_camera.so` | |
| `magis_mocap_udp` | `mocap_udp_receiver`, `aruco_rpy` (+ tools `mocap_extrinsics`, `mocap_compare`, `mocap_probe`) | `PoseStamped`, `TwistStamped`, `Vector3Stamped` |
| `magis_bringup` | launch files `sim.launch.py`, `real.launch.py`; the Makefile; `aruco_sim_check.sh` | |

## 2. Topics, services and who owns them (per drone K, camera 1)

### Flight-controller side (`magisros_node`, namespace `/droneK`)

| name | type | direction | meaning |
|---|---|---|---|
| `magisros/state` | `magisros_msgs/State` | out | connected, armed, mode |
| `magisros/imu/data`, `magisros/imu/mag` | `Imu`, `MagneticField` | out | firmware IMU |
| `magisros/altitude` | `magisros_msgs/Altitude` | out | barometer / altitude |
| `magisros/battery` | | out | |
| `magisros/rc/in`, `magisros/rc/override` | `RCIn`, `OverrideRCIn` | out / in | sticks |
| `rpty` | `magisros_msgs/Rpty` | **in** | roll, pitch, throttle, yaw in us: how the controller flies the drone |
| `arm`, `land` | `std_srvs/SetBool` | service | `arm true/false` (false = kill) |
| `take_off` | `magisros_msgs/TakeOff` | service | lift off (needs armed, fresh `/droneK/odom`); then publishes one `cmd_pos` |

Link to the firmware: MSP over `tcp://127.0.0.1:5761+10(K-1)` in simulation (SITL), `tcp://<drone ip>:23` or a serial port on real drones.

### Position feedback (`magis_mocap`, one node for every drone)

| name | type | meaning |
|---|---|---|
| `/droneK/odom` | `nav_msgs/Odometry` | **what the controller flies on**: world pose, world-frame twist |
| `/droneK/pose` | `PoseStamped` | same pose |
| TF `world -> droneK/base_link` | | same pose |

Its input depends on the parameter `source`:

| `source` | subscribes | used by |
|---|---|---|
| `gazebo` | `/droneK/gz/odom` | `make sim` (truth), `make sim_aruco ODOM=gazebo` |
| `odom` | `/droneK/odom_filtered` | `make sim_aruco` (default), real runs with the camera (`mocap_source:=odom`) |
| `pose` | `/vrpn_mocap/droneK/pose` | real runs with a mocap system |

### Controller (`controller` in `/droneK`)

| name | type | direction |
|---|---|---|
| `odom` (= `/droneK/odom`) | `Odometry` | in, feedback |
| `cmd_pos` | `Twist` | in: position setpoint (x y z in `linear`, yaw in `angular.z`), world ENU |
| `cmd_vel` | `Twist` | in: velocity setpoint |
| `magisros/state` | `State` | in |
| `rpty` | `Rpty` | **out** to `magisros_node` |
| `controller/release` | `std_srvs/Trigger` | service: hand the sticks back to the firmware |
| `controller/error/*`, `controller/tracking` | `Vector3Stamped`, `Float64`, `Float64MultiArray` | out, tracking error (for `error_plot`) |

### Camera and ArUco chain (`magis_aruco`)

| name | type | publisher -> subscriber |
|---|---|---|
| `/cam1/image_raw` (+ `/cam1/camera_info`) | `Image` mono8, `CameraInfo` | **sim:** Gazebo camera plugin -> detector (camera_info is ignored: K comes from the camera file) |
| `/cam1/image_raw/compressed`, `/cam1/camera_info` | `CompressedImage`, `CameraInfo` | **real:** `aruco_camera_node` (V4L2, MJPG, 1080p, 30 fps) -> detector |
| `/cam1/markers` | `magis_aruco_msgs/MarkerDetections` | `aruco_detector_node` -> EKF: id, 8 corner pixels, image stamp |
| `/cam1/debug_image`, `/cam1/debug/compressed` | `Image`, `CompressedImage` | detector -> `rqt_image_view` (detections drawn) |
| **`/droneK/odom_in`** | `Odometry` | EKF node: **detected**, the raw per-frame PnP pose (before filtering) |
| **`/droneK/odom_filtered`** | `Odometry` | EKF node: **EKF output** (predicted to "now", 100 Hz, with velocity) |
| `/droneK/aruco_ekf/diag` | `DiagnosticArray` | EKF node: updates, rejected, re-inits, tracking |
| `/droneK/set_origin` | `std_srvs/Trigger` (service) | EKF node: zero the odometry at the drone's current pose (refused while it moves) |
| `/droneK/odom_in/rpy_deg`, `/droneK/odom_filtered/rpy_deg` | `Vector3Stamped` | `aruco_rpy` (mocap_udp launch) |

### Simulation only

| name | type | source |
|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | gzserver, 200 Hz (`magis_bringup/config/gazebo.yaml`); every sim node uses `use_sim_time:=true` |
| `/droneK/gz/odom` | `Odometry` | Gazebo p3d plugin, 100 Hz: ground truth (used by `aruco_eval_node`, the checks, `record_run.py`) |
| services `/spawn_entity` etc. | | `gazebo_ros` factory, used by the spawners |

### Lab mocap (`magis_mocap_udp`, real world only)

`mocap_udp_receiver` listens on UDP 5555 (sent by a ROS 1 PC in the lab) and publishes `/mocap/plate/pose|velocity|rpy_deg` (the ArUco plate / drone), `/mocap/camera/*` (the body on the camera) and, with `extrinsics_file:=cameras_mocap.yaml`, `/mocap/plate/drone_pose`. Used to record (`make mocap_record`), to compute the camera pose in the mocap frame (`make mocap_extrinsics` -> `calibration/output/cameras_mocap.yaml`) and to measure accuracy (`make mocap_compare`).

## 3. Simulation: what runs, in which order

`make sim_aruco 4` (GUI) or `make sim_aruco_check 4` (headless, scripted). One Docker container `magis-sim`.

```
sim.launch.py
 |- gzserver  (+ gzclient if GUI)  world aruco_room        -> /clock
 |- t = 3 s: for every drone K=1..N
 |     spawn_entity  droneK   (SDF with MagisPlugin, p3d, prop visual, marker texture)
 |     magis_sitl -I K-1      firmware, physics from MagisPlugin over UDP 9002+10(K-1), MSP tcp 5761+10(K-1)
 |     magisros_node          /droneK/magisros/*, /droneK/arm|take_off|land, /droneK/rpty
 |- magis_mocap               source = odom (camera) or gazebo -> /droneK/odom
 |- cameras:=true
 |     spawn_entity  cam1     lens + pose of the camera file (cameras_sim.yaml)
 |     aruco_detect.launch.py aruco_detector_node (detector_cam1) -> aruco_ekf_node
 |     aruco_eval_node        compares odom_filtered with gz/odom (prints the summary at shutdown)
```

The controller is **not** started by `sim.launch.py`. `aruco_sim_check.sh` (the checks) starts it; for `make sim_aruco` with a GUI start it yourself: `ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true`.

### Data flow while flying (camera odometry, `ODOM=aruco`)

```
Gazebo camera -> /cam1/image_raw -> detector -> /cam1/markers -> EKF -> /droneK/odom_in      (detected)
                                                                     -> /droneK/odom_filtered (EKF)
/droneK/odom_filtered -> magis_mocap -> /droneK/odom -> controller -> /droneK/rpty -> magisros_node -> MSP -> SITL
                                                                                                       |
Gazebo <- MagisPlugin (UDP physics) <---------------------------------------------------------------------+
Gazebo -> libgazebo_ros_p3d -> /droneK/gz/odom   (truth, only for evaluation and, with ODOM=gazebo, for flying)
```

With `ODOM=gazebo` `magis_mocap` reads `/droneK/gz/odom` instead, so the drones fly on truth and the camera chain runs only in shadow.

### Timeline of `make sim_aruco_check 4` (`aruco_sim_check.sh`)

| step | what | nodes / calls |
|---|---|---|
| 1 | launch the simulation | `sim.launch.py` as above |
| 2 | wait until every drone is connected | polls `/droneK/magisros/state` for `connected: true` (up to 120 s each) |
| 3 | start one controller per drone | `control.launch.py namespace:=droneK` |
| 4 | start the evaluator, and the recorder if `RECORD=` | `aruco_eval_node`, `ekf_analysis/record_run.py` (gz/odom, odom_in, odom_filtered) |
| 5 | fly | `aruco_flight_check` (or `aruco_formation_check`): services `arm`, `take_off`, then `cmd_pos` setpoints on `/droneK/cmd_pos`, then `land`, `arm false`, `controller/release` |
| 6 | stop recorder and evaluator, print PASS / FAIL | limits: position RMSE <= 60 mm, yaw RMSE <= 5 deg, availability >= 50 % |

Take-off detail: `take_off` lifts the drone to 0.25 m with the firmware altitude hold, reads `/droneK/odom` and publishes one `cmd_pos` (start x, y, yaw; z = start z + altitude); the controller climbs the rest of the way and holds.

## 4. Real system: what runs, and where

Real runs are several processes (each `make` target is one container); time is the wall clock (no `use_sim_time`).

| command | container | starts | publishes |
|---|---|---|---|
| `make real FCU=tcp://ip:23,...` | `magis-real` | `real.launch.py`: one `magisros_node` per drone; `magis_mocap` (`mocap_source` = `pose` for a mocap system, `odom` to fly on the camera); the camera node if `CAMERAS=true` | `/droneK/magisros/*`, `/droneK/odom`, `/droneK/pose`, TF |
| `make aruco 4 CAM1=/dev/video0 MARKER_MM=60,50,40` | `magis-aruco` | `aruco_camera_node` (if `CAMERA=true`), `aruco_detector_node`, `aruco_ekf_node` (`mode:=real`: calibrated pose from `calibration/output/cameras_calibrated.yaml`, adaptive Q, tilt states, blur correction) | `/cam1/image_raw/compressed`, `/cam1/camera_info`, `/cam1/markers`, `/droneK/odom_in`, `/droneK/odom_filtered` |
| `ros2 launch magis_control control.launch.py namespace:=drone1` | (your shell, `make dev`) | `controller` | `/droneK/rpty`, `controller/*` |
| `make aruco_plot` | `magis-plot` | `aruco_plot` | (window) |
| `make mocap` | | `mocap.launch.py`: `mocap_udp_receiver`, `aruco_rpy` | `/mocap/plate/*`, `/mocap/camera/*`, `*/rpy_deg` |
| `make aruco_calib` | | ROS `camera_calibration` (chessboard) then `calibration/locate_roof_camera.py` (ChArUco on the floor) | files: `~/.magis/cameras/cam1_c920.yaml`, `calibration/output/cameras_calibrated.yaml` |
| `make aruco_selftest` | | `aruco_fake_cameras` instead of the camera, then detector, EKF | PASS / FAIL, no hardware |

Flying on the camera on real drones: run `make real ... MOCAP_SOURCE=odom` (so `magis_mocap` reads `/droneK/odom_filtered`), `make aruco`, the controller, then `arm` and `take_off` through the services.

### Real vs simulation, side by side

| | simulation | real |
|---|---|---|
| clock | `/clock` from Gazebo, `use_sim_time:=true` | wall clock |
| flight controller | `magis_sitl` firmware per drone, MSP on tcp 5761+10(K-1) | the drone's firmware, MSP on tcp port 23 or serial |
| image | `/cam1/image_raw` (raw, Gazebo) | `/cam1/image_raw/compressed` (JPEG, C920x) |
| camera intrinsics / pose | camera file (`cameras_sim.yaml`), same file for Gazebo and EKF | `~/.magis/cameras/cam1_c920.yaml` + `cameras_calibrated.yaml` (ChArUco) or `cameras_mocap.yaml` (mocap) |
| EKF mode | `mode:=sim` (simple) | `mode:=real` (adaptive Q, tilt states, blur correction) |
| truth | `/droneK/gz/odom` | lab mocap `/mocap/plate/pose` (only for calibration and accuracy runs) |
| position feedback to the controller | `/droneK/odom` from `magis_mocap` (`odom` or `gazebo`) | same node (`pose`, or `odom` for the camera) |
| who starts the controller | the check script, or you | you |

## 5. Useful commands

```bash
ros2 node list ; ros2 topic list                         # inside `make dev`
ros2 topic hz /drone1/odom_in /drone1/odom_filtered /drone1/gz/odom
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
ros2 topic pub --once /drone1/cmd_pos geometry_msgs/msg/Twist "{linear: {x: 0.0, y: 0.2, z: 1.0}}"
ros2 service call /drone1/set_origin std_srvs/srv/Trigger
RQT=1 make sim_aruco_check 4                             # rqt_image_view on /cam1/debug_image
```

Sim ROS domain: domain 0 can carry a foreign `/clock`; use another `ROS_DOMAIN_ID`. If no `/clock` arrives, try `DDS_UDP=1`.
