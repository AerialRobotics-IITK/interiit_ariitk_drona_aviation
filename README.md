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
make sim_aruco 2              # the same simulation with two cameras: /droneK/odom from ArUco markers (below)
```

**Full guide: [src/magis_bringup/README.md](src/magis_bringup/README.md)**: setup, the ROS
interface, real drones with mocap, tests, troubleshooting.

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
two cameras that look at an ArUco marker on every drone. The simulation (two Gazebo cameras in a
5 × 5 × 4 m room) and the real setup (two Logitech C920x) run the same detector and EKF.

| | Simulation | Real drones |
|---|---|---|
| Without cameras | `make sim 4` | `make real FCU=...` with `CAMERAS=false` (mocap) |
| With cameras | `make sim_aruco 2` (cameras, markers, detection and EKF together) | `make real FCU=...` starts the cameras, `make aruco 2` starts the detection |
| Check against Gazebo | `make sim_aruco_check` prints the error against Gazebo's pose and PASS / FAIL | `make aruco_selftest` (no hardware) |

`make sim_aruco` prints the position and yaw error of the camera odometry against Gazebo's pose every
10 s: with four drones flying on it the position RMSE is about 21 mm. Guide, camera setup and details:
**[src/magis_aruco/README.md](src/magis_aruco/README.md)**; the design and its simulation:
[external_tracking_ekf/report.md](external_tracking_ekf/report.md).

### Camera orientation, and how to change it

The cameras hang from the **ceiling**, 0.5 m either side of the room centre, looking **straight down** (tilted 5° outward,
cam1 toward −y, cam2 toward +y), with the long side of the image along the room's x axis. World frame: ENU, origin at the
centre of the floor, x along the 5 m breadth, y from cam1 to cam2, z up. This layout sees every spot of the floor, so every
drone is tracked from where it stands (why: [report section 10](external_tracking_ekf/report.md)). The previous layout
(wall cameras at the top centre of the two facing walls, 65° down) is still there.

| I want to | Do |
|---|---|
| Try the *wide* layout (cameras 2 m apart, 6° inward: best z in Gazebo, 11-12 mm vs 15-28 mm, report section 11) | `make sim_aruco 2 CAM_LAYOUT=wide` (real: `make aruco CAM_LAYOUT=wide`) |
| Use the previous wall layout in the simulation | `make sim_aruco 2 CAM_LAYOUT=wall` (real: `make aruco CAM_LAYOUT=wall`) |
| Change the tilt in the simulation | `make sim_aruco 2 CAM_TILT=10` (ceiling: degrees from straight down; wall: degrees down) |
| Move or turn the simulated cameras | edit [`src/magis_aruco/config/cameras_sim.yaml`](src/magis_aruco/config/cameras_sim.yaml), then `make build` |
| Set where the real cameras are | edit [`src/magis_aruco/config/cameras_real.yaml`](src/magis_aruco/config/cameras_real.yaml) (tape-measured `position`, inclinometer `nadir_tilt_deg`; then [`calibration/`](calibration/README.md) measures them), then `make build` |
| Refine the real poses from floor markers | `make aruco_extrinsics REFS=refs.yaml` (details in [src/magis_aruco/README.md](src/magis_aruco/README.md)) |
| Try an orientation in the model first | `cd external_tracking_ekf && python3 ekf_sim.py --layout ceiling --angle 5` (or `--layout wall --angle 65`; `--orient 1` compares both with graphs) |

A camera entry in `cameras_*.yaml` can say where it looks in three ways (the same file drives Gazebo, the EKF and the
real cameras):

```yaml
cameras:
  - {index: 1, name: cam1, position: [0.0, -1.0, 4.0],                 # metres, world frame
     nadir_tilt_deg: 6.0, tilt_toward: [0.0, 1.0], up_hint: [0.0, 1.0, 0.0]}    # down, leaning toward +y (inward); image right = +x
  # or  {position: [...], yaw_deg: 90.0, pitch_deg: 65.0}                      # wall style: heading (90 = +y) and pitch down
  # or  {position: [...], forward: [0, 0.4, -0.9], up_hint: [0, 0, 1]}         # any optical-axis direction
```

`up_hint` is a vector that ends up on the image's "up" side (the image's right side is `forward × up_hint`): it decides
which way the landscape image is turned. After changing orientation check it in simulation: `make sim_aruco_check 4` must
PASS, and look at `/cam1/debug/compressed`. Keep the drones inside what the cameras cover: with this layout about ±1.7 m
around the centre in the air (the whole floor is covered).

### Calibration and depth (z) accuracy

* [`calibration/`](calibration/README.md): boards (chessboard, ChArUco; A4 tiles for the bigger sizes), per-camera intrinsics, the ChArUco
  environment calibration (camera poses, marker size, the detector's corner bias) and a camera connection checker.
* z is the weak axis (depth only through the marker's apparent size): the study, the options and the Gazebo numbers are in
  [report section 11](external_tracking_ekf/report.md). Option: `CAM_LAYOUT=wide`. (`corner_bias:=true` exists but is best left off.)

## Where is everything

```
magis_ws/                               the repo = a colcon workspace (run make from here)
├── Makefile -> src/magis_bringup/Makefile    every command: make help
├── README.md                           this file
├── .github/workflows/ci.yml            CI: make docker, make build, make test
├── external_tracking_ekf/              DESIGN STUDY of the camera tracking (not a ROS package)
│   ├── report.md                       design report; section 9 = what was built, section 10 = camera orientation
│   ├── ekf_sim.py                      offline simulation: coverage, filters, studies (--study, --orient, --mc)
│   └── results/                        graphs: marker_3/4/5cm, study/, orientation/ (+ orientation/gazebo/)
└── src/
    ├── magis_bringup/                  START HERE: make targets, launch files, Docker, docs
    │   ├── README.md                   the full user guide
    │   ├── Makefile                    sim, sim_aruco, sim_aruco_check, real, aruco, aruco_selftest, test, ...
    │   ├── docker/Dockerfile           ROS 2 Foxy + Gazebo 11 image (+ v4l-utils, camera_calibration)
    │   ├── launch/sim.launch.py        make sim / sim_aruco: Gazebo + drones (+ cameras, markers, detection, eval)
    │   ├── launch/real.launch.py       make real: magisros + mocap (+ the two C920x cameras)
    │   ├── scripts/aruco_sim_check.sh  make sim_aruco_check: scripted flight, PASS / FAIL against Gazebo
    │   ├── scripts/aruco_selftest.sh   make aruco_selftest: real camera software path, no hardware
    │   └── docs/DESIGN.md              system design, data flow, ports, timing
    ├── magis_aruco/                    ODOMETRY FROM TWO CAMERAS (README.md = how to run and set up)
    │   ├── config/cameras_sim.yaml     simulated cameras: position + orientation (ceiling layout)
    │   ├── config/cameras_real.yaml    real cameras: position + orientation (EDIT for your room)
    │   ├── config/cameras_*_wall.yaml  the previous wall layout
    │   ├── config/ekf.yaml             EKF parameters (marker size, noise, gating)
    │   ├── config/detector.yaml        ArUco detector parameters
    │   ├── config/references_example.yaml   floor reference markers for aruco_extrinsics
    │   ├── launch/aruco_detect.launch.py    detectors + EKF (mode:=sim|real)   <- make aruco
    │   ├── launch/aruco_cameras.launch.py   the real C920x cameras             <- make real
    │   ├── magis_aruco/camera_node.py       real camera: V4L2, MJPEG, UVC controls
    │   ├── magis_aruco/detector_node.py     image -> marker corners
    │   ├── magis_aruco/ekf_node.py          corners of both cameras -> /droneK/odom_in
    │   ├── magis_aruco/eval_node.py         camera odometry vs Gazebo pose: statistics, graphs, PASS / FAIL
    │   ├── magis_aruco/flight_check.py      scripted flight for sim_aruco_check
    │   ├── magis_aruco/extrinsics.py        camera poses from floor markers
    │   ├── magis_aruco/fake_cameras.py      rendered frames for aruco_selftest
    │   ├── magis_aruco/ekf_core.py, detection.py, geometry.py, synthetic.py   ROS-free core (unit tested)
    │   ├── test/                            unit tests (make test)
    │   └── udev/99-c920.rules               stable /dev/cam1, /dev/cam2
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
| How well does the tracking work (numbers, graphs) | `make sim_aruco_check`, `~/.magis/aruco_eval/`, [report section 10](external_tracking_ekf/report.md), `external_tracking_ekf/results/orientation/` |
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
| [`src/magis_aruco`](src/magis_aruco), [`magis_aruco_msgs`](src/magis_aruco_msgs) | Odometry from two cameras (Gazebo or two C920x): ArUco detection + EKF |
| [`src/magis_bringup`](src/magis_bringup) | `make sim`, `make real`, Docker image, Makefile, user guide, design docs |
| [`src/pluto_ros2_package`](src/pluto_ros2_package) | Pluto teleop and messages (`custom_msgs`, `plutodrone`, `plutoserver`), from DronaAviation/pluto_ros2_package |
