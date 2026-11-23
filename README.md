# magis_ws: Pluto / MagisV2 drone swarm simulation and ROS 2 control

Simulate **1 to 10 Pluto drones** in Gazebo, running the real MagisV2 flight firmware
(software in the loop), and fly them from ROS 2 with **roll, pitch, yaw and throttle**
(`drone_command`, the pluto_ros2_package interface). Real Plutos use the same ROS topics,
so the same code, and the Pluto keyboard teleop, fly real drones.

```bash
git clone git@github.com:AerialRobotics-IITK/interiit_ariitk_drona_aviation.git ~/magis_ws
cd ~/magis_ws
make docker && make build     # once (needs only Docker)
make sim 4                    # terminal 1: Gazebo + 4 drones (1..10)
make dev                      # terminal 2: ROS 2 shell: arm, take off, fly with /droneK/rpty, land (below)
make dev                      # terminal 3: the position controller (magis_control), before take off (below)
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23   # real Plutos: same ROS topics
make sim_aruco 2              # the same simulation with the roof camera: /droneK/odom from ArUco markers (below)
```

**Full guide: [src/magis_bringup/README.md](src/magis_bringup/README.md)**: setup, the ROS
interface, real drones with mocap, tests, troubleshooting.

## Documentation map

| I want to ... | Read |
|---|---|
| install, run the sim, fly a drone, troubleshoot | [src/magis_bringup/README.md](src/magis_bringup/README.md) |
| understand the system (data flow, ports, timing) | [src/magis_bringup/docs/DESIGN.md](src/magis_bringup/docs/DESIGN.md) |
| run / set up camera odometry (ArUco) | [src/magis_aruco/README.md](src/magis_aruco/README.md) |
| understand or tune the EKF | [src/magis_aruco/docs/EKF.md](src/magis_aruco/docs/EKF.md) |
| calibrate the real camera and room | [calibration/SETUP.md](calibration/SETUP.md), [calibration/README.md](calibration/README.md) |
| see how well tracking works (sim and a real recording) | [evaluations/](evaluations/README.md), [bag_analysis/README.md](bag_analysis/README.md) |
| simulation runs: Gazebo vs detected vs EKF, stats and plots | [evaluations/sim_runs_2026-11-22/REPORT.md](evaluations/sim_runs_2026-11-22/REPORT.md) |
| tune the position controller | [src/magis_control/README.md](src/magis_control/README.md) |
| the ROS <-> flight-controller bridge, mocap | [src/magisros/README.md](src/magisros/README.md) |
| the drone model, worlds, physics | [src/magis_gazebo/README.md](src/magis_gazebo/README.md), [docs/PHYSICS.md](src/magis_gazebo/docs/PHYSICS.md) |
| the flight firmware | [src/MagisV2/README.md](src/MagisV2/README.md) |

## Contents

- [Documentation map](#documentation-map)
- [Fly a drone: arm, take off, rpty, land](#fly-a-drone-arm-take-off-rpty-land)
- [Odometry from cameras (ArUco)](#odometry-from-cameras-aruco)
- [Where is everything](#where-is-everything)

## Fly a drone: arm, take off, rpty, land

Drone *K* lives in the namespace `/droneK` (simulation and real). Run these in a `make dev`
shell, with `make sim N` (or `make real`) running in another terminal. Check first that
`ros2 topic echo /drone1/magisros/state` shows `connected: true` and `ok_to_arm: true`.

**1. Launch the controller in a new terminal, before taking off.** Open a third terminal
(`make dev` again, with `make sim N` still running) and start the position controller for the
drone. Leave it running. `take_off` lifts the drone off, then hands over to this controller
with a `cmd_pos`; without it the drone only hovers at lift-off height and can drift.

```bash
# new terminal (make dev); simulation: use sim time. Real drone: leave use_sim_time out
ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true
```

**2. Arm.** Nothing takes off unless it is armed first.

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
```

**3. Take off** to a height in metres above the take-off point. The drone lifts off, then the
controller climbs to that height and holds x, y, z and yaw, so it does not drift. It is refused
with `not armed, call /droneK/arm first` if step 2 was skipped, and with `no fresh odom` if
`/droneK/odom` is not being published.

```bash
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
```
**4. Fly with `cmd_pos`& `cmd_vel`.** 
First you need to launch the controller, They are geometry messages where you enter the velocity setpoint and angular_z setpoint and the setpoint position coordinates and the yaw respectively. 
```bash
# go to x=1, y=0.5, z=1.2, yaw 0 (published once: position holds)
ros2 topic pub --once /drone1/cmd_pos geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.5, z: 1.2}, angular: {z: 0.0}}"
# fly +x at 0.3 m/s (stream it, 10+ Hz: it brakes and holds after 0.5 s without messages)
ros2 topic pub -r 20 /drone1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

Release the controller (controller/release) before land, or the sticks may fight the landing. Parameters: config/default.yaml (launch accepts the common ones, e.g. max_tilt_deg:=8.0).

**5. Fly with `/droneK/rpty`.** Send roll, pitch, throttle and yaw as stick values in
microseconds (1000..2000, **1500 = centre**). The values are **held** until the next
message, so there is no need to stream them. `0` releases a channel back to its default
(sticks centred; throttle 0 = hold altitude), and all four `0` release the override.
`rpty` has no switches, so it cannot arm or disarm.

```bash
# pitch forward gently (1500 = centred, > 1500 = forward), hold altitude
ros2 topic pub -r 10 /drone1/rpty magisros_msgs/msg/Rpty "{roll: 1500, pitch: 1560, throttle: 1500, yaw: 1500}"

# stop moving and hand the sticks back
ros2 topic pub --once /drone1/rpty magisros_msgs/msg/Rpty "{roll: 0, pitch: 0, throttle: 0, yaw: 0}"
```

Keep the values small: 1560 is a gentle push, 2000 is full stick. To make `rpty` release
by itself when your node dies, set the `rpty_timeout` parameter (seconds; default 0 = hold).

**6. Land.** Release the controller first so it does not fight the landing.

```bash
ros2 service call /drone1/controller/release std_srvs/srv/Trigger
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
```

**Kill switch.** `ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"` works at
any time, also in the air, and stops the motors.

**Topics used by the controller** (all in the drone's namespace, `/droneK/...`):

| Topic | Type | In brief |
|---|---|---|
| `cmd_pos` | `geometry_msgs/Twist` | position setpoint: `linear` x, y, z in metres (world, ENU), `angular.z` = yaw in rad. Publish once, the drone holds it |
| `cmd_vel` | `geometry_msgs/Twist` | velocity setpoint: `linear` in m/s, `angular.z` = yaw rate in rad/s. Stream it at 10 Hz or more; it brakes and holds after 0.5 s |
| `odom` | `nav_msgs/Odometry` | feedback: world pose and velocity from `magis_mocap` (Gazebo truth in simulation, mocap on a real drone) |
| `magisros/state` | `magisros_msgs/State` | FCU state: connected, armed, ok_to_arm, mode. The controller only acts while armed |

The newest of `cmd_pos` / `cmd_vel` selects the mode. Both are ignored unless the drone is armed
and `odom` is fresh. Details: [src/magis_control/README.md](src/magis_control/README.md).

Notes:
- The arm is cleared again after every disarm, on FCU link loss and at start-up, so call
  `/droneK/arm true` again before the next take-off.
- Several drones: use `/drone2/...`, `/drone3/...` and so on.
- `drone_command` (the Pluto keyboard teleop interface) is in the `pluto_compat` plugin, which
  is **off by default**. Turn it on with `make sim 4 PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat`.
  Its `rc_aux4: 1500` can no longer arm; use the `arm` service.
- Details of every topic, service and parameter: [src/magisros/README.md](src/magisros/README.md).

## Odometry from cameras (ArUco)

Besides Gazebo truth (`make sim`) and a mocap system (`make real`), `/droneK/odom` can come from
one camera on the roof that looks at an ArUco marker on every drone. The simulation (one Gazebo camera in a
3 × 3 × 3 m room) and the real setup (one external Logitech C920) run the same detector and EKF.

| | Simulation | Real drones |
|---|---|---|
| Without cameras | `make sim 4` | `make real FCU=...` with `CAMERAS=false` (mocap) |
| With cameras | `make sim_aruco 2` (cameras, markers, detection and EKF together) | `make aruco 2 CAM1=/dev/video0 MARKER_MM=60,50` starts the camera, detection and EKF; `make real FCU=...` the drones |
| Check against Gazebo | `make sim_aruco_check` prints the error against Gazebo's pose and PASS / FAIL | `make aruco_selftest` (no hardware) |

`make sim_aruco` prints the position and yaw error of the camera odometry against Gazebo's pose every
10 s: with four drones flying on it the position RMSE is about 10-20 mm. Guide, camera setup and details:
**[src/magis_aruco/README.md](src/magis_aruco/README.md)**; evaluation results: [evaluations/](evaluations/README.md).

### The camera

Competition setup: **one** camera, laid flat against the roof in the centre of the 3 x 3 x 3 m room, looking straight down
(0.5° tilt), long image side along x. World frame: ENU, origin at the centre of the floor, x east, y north, z up. Drones fly at
about 1 m (the camera sees x ±0.7 h, y ±0.4 h at h below it). Markers: custom 3x3 dictionary, 40-60 mm (set per drone with `MARKER_MM=60,50,40`; 5 cm default).
Real camera: an external Logitech C920 at 1920 x 1080 (`CAM1=/dev/video0`).

| I want to | Do |
|---|---|
| Move or turn the simulated camera | it uses the real file: edit [`src/magis_aruco/config/cameras_real.yaml`](src/magis_aruco/config/cameras_real.yaml) (or `make sim_aruco CAMERAS_FILE=calibration/output/cameras_calibrated.yaml`) |
| Calibrate the real camera lens | `make aruco_calib CAM1=/dev/video0` (ROS 2 `camera_calibration`, checkerboard; [`calibration/SETUP.md`](calibration/SETUP.md) step 2) |
| See the odometry live | `make aruco_plot` (map, x/y/z, roll/pitch/yaw over time, jitter; [src/magis_aruco/README.md](src/magis_aruco/README.md)) |
| Move the world origin (frame not set up exactly) | `make aruco ... WORLD_OFFSET=x,y,z` or live `ros2 param set /aruco_ekf world_offset "[x, y, z]"`: published = calibrated − offset ([src/magis_aruco/README.md](src/magis_aruco/README.md#4-real-drones)) |
| Zero the roll / pitch / yaw reading | `make aruco ... ATT_OFFSET=roll,pitch,yaw` (deg) or live `ros2 param set /aruco_ekf attitude_offset_deg "[r, p, y]"`: published = estimate − offset |
| Make a drone's current pose the origin (0, 0, 0, roll / pitch / yaw 0) | `make aruco_zero [DRONE=1]` (`RESET=1` clears; [how](src/magis_aruco/README.md#zero-at-the-drones-current-pose-make-aruco_zero)) |
| Change either offset while running | second terminal, same `ROS_DOMAIN_ID`: `make dev`, then `ros2 param set ...` ([how](src/magis_aruco/README.md#changing-the-offsets-while-it-runs)) |
| Room height + camera pose (A1 ChArUco on the floor), then odometry of 40-60 mm markers | `locate_roof_camera.py`, then `make aruco 3 CAM1=/dev/video0 MARKER_MM=60,50,40` ([`calibration/SETUP.md`](calibration/SETUP.md) steps 3-5) |
| Refine the real pose from floor markers | `make aruco_extrinsics REFS=refs.yaml` (details in [src/magis_aruco/README.md](src/magis_aruco/README.md)) |

A camera entry in `cameras_*.yaml` can say where it looks in three ways (the same file drives Gazebo, the EKF and the
real camera): `nadir_tilt_deg` + `tilt_toward`, `yaw_deg` + `pitch_deg`, or `forward` + `up_hint`; `up_hint` ends up on the image's
"up" side. After changing it check in simulation: `make sim_aruco_check 4` must PASS.

### Calibration and depth (z) accuracy

* [`calibration/`](calibration/README.md): boards (chessboard, ChArUco; A4 tiles for the bigger sizes), per-camera intrinsics, the ChArUco
  environment calibration (camera poses, marker size, the detector's corner bias) and a camera connection checker.
* z is the weak axis (depth only through the marker's apparent size); `corner_bias:=true` exists but is best left off.

## Where is everything

```
magis_ws/                               the repo = a colcon workspace (run make from here)
├── Makefile -> src/magis_bringup/Makefile    every command: make help
├── README.md                           this file
├── .github/workflows/ci.yml            CI: make docker, make build, make test
├── calibration/                        real camera + room calibration scripts (SETUP.md)
├── evaluations/                        simulation results: final run graphs, camera placement comparison
├── bag_analysis/                       offline study of a real recording + EKF replay (README.md, REPORT.md)
└── src/
    ├── magis_bringup/                  START HERE: make targets, launch files, Docker, docs
    │   ├── README.md                   the full user guide
    │   ├── Makefile                    sim, sim_aruco, sim_aruco_check, real, aruco, aruco_selftest, test, ...
    │   ├── docker/Dockerfile           ROS 2 Foxy + Gazebo 11 image (+ v4l-utils, camera_calibration)
    │   ├── launch/sim.launch.py        make sim / sim_aruco: Gazebo + drones (+ cameras, markers, detection, eval)
    │   ├── launch/real.launch.py       make real: magisros + mocap (+ the C920 camera)
    │   ├── scripts/aruco_sim_check.sh  make sim_aruco_check: scripted flight, PASS / FAIL against Gazebo
    │   ├── scripts/aruco_selftest.sh   make aruco_selftest: real camera software path, no hardware
    │   └── docs/DESIGN.md              system design, data flow, ports, timing
    ├── magis_aruco/                    ODOMETRY FROM ONE CAMERA (README.md = how to run and set up)
    │   ├── config/cameras_real.yaml    camera pose + nominal lens, used by the real run AND the sim (EDIT for your room; calibration/output/cameras_calibrated.yaml overrides)
    │   ├── config/cameras_*_wall.yaml  the previous wall layout
    │   ├── config/ekf.yaml             EKF parameters (marker size, noise, gating)
    │   ├── docs/EKF.md                 EKF theory, tuning, noise
    │   ├── config/detector.yaml        ArUco detector parameters
    │   ├── config/references_example.yaml   floor reference markers for aruco_extrinsics
    │   ├── launch/aruco_detect.launch.py    detectors + EKF (mode:=sim|real)   <- make aruco
    │   ├── launch/aruco_cameras.launch.py   the real C920x cameras             <- make real
    │   ├── magis_aruco/camera_node.py       real camera: V4L2, MJPEG, UVC controls
    │   ├── magis_aruco/detector_node.py     image -> marker corners
    │   ├── magis_aruco/ekf_node.py          marker corners -> /droneK/odom_in
    │   ├── magis_aruco/eval_node.py         camera odometry vs Gazebo pose: statistics, graphs, PASS / FAIL
    │   ├── magis_aruco/flight_check.py      scripted flight for sim_aruco_check
    │   ├── magis_aruco/extrinsics.py        camera poses from floor markers
    │   ├── magis_aruco/fake_cameras.py      rendered frames for aruco_selftest
    │   ├── magis_aruco/ekf_core.py, detection.py, geometry.py, synthetic.py   ROS-free core (unit tested)
    │   ├── test/                            unit tests (make test)
    │   └── udev/99-c920.rules               stable /dev/cam1
    ├── magis_aruco_msgs/               MarkerDetections message (corner pixels of one camera frame)
    ├── magis_gazebo/                   GAZEBO SIDE
    │   ├── src/, include/              MagisPlugin: motors -> forces, state -> SITL
    │   ├── models/magis_x2/            Pluto model, hardware.yaml (airframe, drift, aruco marker), ArUco textures
    │   ├── models/c920_camera/         Gazebo model of the C920x camera
    │   ├── worlds/                     mocap_arena (make sim), aruco_room (make sim_aruco), magis_empty
    │   └── scripts/                    render_model.py, make_aruco_textures.py, preview_model.sh
    ├── magisros/                       ROS 2 <-> MSP bridge, magis_mocap (odometry from Gazebo / mocap / odom_in)
    ├── magis_control/                  position / velocity controller (Twist in, rpty out)
    ├── pluto_ros2_package/             Pluto teleop and messages
    └── MagisV2/                        flight firmware (builds for the drone and as SITL)

created when you run things (not in git):  build/ install/ log/            colcon output
                                           ~/.magis/sitl/                  per-drone SITL settings, rendered models
                                           ~/.magis/cameras/               camera calibration, refined camera poses
                                           ~/.magis/aruco_eval/            camera-vs-Gazebo summaries, CSV, graphs
```

| Topic | Where |
|---|---|
| Run the simulation without / with cameras | `make sim 4` / `make sim_aruco 2` |
| Camera orientation and position | `src/magis_aruco/config/cameras_{sim,real}.yaml`, section above |
| Real cameras: set up, calibrate, run | [src/magis_aruco/README.md](src/magis_aruco/README.md) |
| How well does the tracking work (numbers, graphs) | `make sim_aruco_check`, `~/.magis/aruco_eval/`, [evaluations/](evaluations/README.md) |
| Unit tests | `make test` (code in `src/*/test/`) |
| Drone model, marker, camera model, worlds | `src/magis_gazebo/` |
| Controller | `src/magis_control/` |
| System design, ports, timing | `src/magis_bringup/docs/DESIGN.md` |

| Folder | What |
|---|---|
| [`src/MagisV2`](src/MagisV2) | MagisV2 flight firmware (branch `feature/sitl`): builds for the Pluto and as SITL for your PC |
| [`src/magis_gazebo`](src/magis_gazebo) | Gazebo plugin, Pluto 1.2 model + hardware profile, worlds, `render_model.py` |
| [`src/magisros`](src/magisros) | ROS 2 ⇄ MSP bridge (pluto_ros2_package `plutonode` compatible), mocap odometry bridge |
| [`src/magis_control`](src/magis_control) | Position / velocity setpoint controller: `Twist` in, `rpty` sticks out |
| [`src/magis_aruco`](src/magis_aruco), [`magis_aruco_msgs`](src/magis_aruco_msgs) | Odometry from one camera (Gazebo or a C920): ArUco detection + EKF |
| [`src/magis_bringup`](src/magis_bringup) | `make sim`, `make real`, Docker image, Makefile, user guide, design docs |
| [`src/pluto_ros2_package`](src/pluto_ros2_package) | Pluto teleop and messages (`custom_msgs`, `plutodrone`, `plutoserver`), from DronaAviation/pluto_ros2_package |
