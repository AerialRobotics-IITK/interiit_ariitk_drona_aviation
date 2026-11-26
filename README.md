# magis_ws: Pluto / MagisV2 drone swarm simulation and ROS 2 control

Simulate **1 to 10 Pluto drones** in Gazebo, running the real MagisV2 flight firmware
(software in the loop), and fly them from ROS 2 with **roll, pitch, yaw and throttle**
(`drone_command`, the pluto_ros2_package interface). Real Plutos use the same ROS topics,
so the same code, and the Pluto keyboard teleop, fly real drones.

```bash
git clone git@github.com:AerialRobotics-IITK/interiit_ariitk_drona_aviation.git ~/magis_ws
cd ~/magis_ws
make docker && make build     # once (needs only Docker)
make use gazebo-camera        # choose the test ONCE: gazebo-camera | real-camera | real-mocap (make use shows it)
make camera                   # terminal 1: Gazebo + room + the simulated camera (/gazebo/camera/...)
make aruco                    # terminal 2: ArUco detector -> /gazebo/camera/markers
make drones COUNT=4           # terminal 3: 4 drones (+ firmware SITL + magisros) placed into that Gazebo
make ekf_fusion COUNT=4       # terminal 4: camera + IMU -> /droneK/odom (no Gazebo ground truth anywhere)
make controller COUNT=4       # terminal 5: the swarm controller (magis_swarm_control): ARM, TAKEOFF, FORMATION, WAVE, LAND (below)
make dev                      # any terminal: ROS 2 shell to inspect topics, arm, fly with /droneK/rpty
make use real-camera          # real Plutos with the roof camera: the same words (camera, aruco, drones, ekf_fusion, controller)
make use real-mocap           # real Plutos with the lab mocap: mocap, drones, controller
```

**Full guide: [src/magis_bringup/README.md](src/magis_bringup/README.md)**: setup, the ROS
interface, real drones with mocap, tests, troubleshooting.

## Fly a drone: arm, take off, rpty, land

Drone *K* lives in the namespace `/droneK` (simulation and real). Run these in a `make dev`
shell, with the steps of your profile (`make camera`, `make drones`, ...) running in other terminals. Check first that
`ros2 topic echo /drone1/magisros/state` shows `connected: true` and `ok_to_arm: true`.

**1. Launch the swarm controller in a new terminal, before taking off.** Open a third terminal
(`make controller`, with the other steps still running). One node
(`swarm_control_node`) controls every drone. Leave it running. `take_off` lifts a drone off, then
hands over to this controller with a `cmd_pos`; without it the drone only hovers at lift-off
height and can drift. Odometry for the controller comes from the camera + ekf_fusion (or the lab mocap), never from Gazebo's ground truth.

```bash
# new terminal: the profile sets use_sim_time (true in gazebo-camera, false on the real drone)
make controller COUNT=4      # = ros2 launch magis_swarm_control swarm_control.launch.py count:=4 use_sim_time:=true
```

`ros2 launch` does not pass the keyboard to the node, so send the commands below on the topic
`/swarm/command` (a `std_msgs/String`). Define a helper once in a `make dev` shell:
`cmd() { ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: '$1'}"; }`.
The answers print in the controller terminal. Full guide: [src/magis_swarm_control/README.md](src/magis_swarm_control/README.md).

**2. Arm.** Nothing takes off unless it is armed first. The swarm controller arms every drone
(it needs all of them `READY_DISARMED`); to arm one drone without the controller, call the service.

```bash
cmd ARM
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"     # one drone, no swarm controller
```

**3. Take off** to a height in metres above the take-off point. The drone lifts off, then the
controller climbs to that height and holds x, y, z and yaw, so it does not drift. It is refused
with `not armed, call /droneK/arm first` if step 2 was skipped, and with `no fresh odom` if
`/droneK/odom` is not being published.

```bash
cmd TAKEOFF                                  # every drone, to takeoff_height (config/mission.yaml); "TAKEOFF 1.2" for 1.2 m
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"     # one drone, no swarm controller
```
**4. Fly formations and waves.** After take-off the swarm is in `HOVER`, holding position. From
`HOVER` you can form a circle or a line and run a wave. There is no `cmd_pos` / `cmd_vel` flying
any more: the controller computes every reference itself.

```bash
cmd "FORMATION 4 line"       # 4 drones form a line along x, then back to HOVER
cmd "FORMATION 4 circle"     # 4 drones form a circle, then back to HOVER
cmd WAVE                     # wave of the existing formation (line -> linear, circle -> circular; none -> refused)
cmd STOP                     # stop a formation or a wave, then HOVER
```

All parameters are in `src/magis_swarm_control/config/*.yaml` (the launch accepts `count`, `use_sim_time`,
`z_mode`, `formation`, `wave`, `h`, `profile` and `bag`).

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

**6. Land.** With the swarm controller, `LAND` (only from `HOVER`) releases the sticks and lands every
drone. Without it, call the service of one drone (nothing else may be sending `rpty`).

```bash
cmd LAND
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"     # one drone, no swarm controller
```

**Kill switch.** `ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"` works at
any time, also in the air, and stops the motors.

**Topics used by the swarm controller** (all in the drone's namespace, `/droneK/...`):

| Topic | Type | In brief |
|---|---|---|
| `odom` | `nav_msgs/Odometry` | in: world pose and velocity from `drone_odom_publisher` (Gazebo truth in simulation, mocap on a real drone) |
| `magisros/state` | `magisros_msgs/State` | in: FCU state: connected, armed, ok_to_arm, mode |
| `cmd_pos` | `geometry_msgs/Twist` | in, read only: the one-off take-off hand-off that magisros publishes after its lift-off |
| `rpty` | `magisros_msgs/Rpty` | out: the sticks (1000..2000 us); all four `0` hands them back to magisros |
| `arm`, `take_off`, `land`, `magisros/set_mode` | services | out: called by the swarm controller |
| `controller/tracking` | `std_msgs/Float64MultiArray` | out, debug: reference vs measured, decimated |

The swarm controller only acts on drones that are armed and have a fresh `odom`. Operator commands
go to `/swarm/command` (`std_msgs/String`). Details: [src/magis_swarm_control/README.md](src/magis_swarm_control/README.md).

Notes:
- The arm is cleared again after every disarm, on FCU link loss and at start-up, so call
  `/droneK/arm true` again before the next take-off.
- Several drones: use `/drone2/...`, `/drone3/...` and so on.
- `drone_command` (the Pluto keyboard teleop interface) is in the `pluto_compat` plugin, which
  is **off by default**. Turn it on with `make drones PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat`.
  Its `rc_aux4: 1500` can no longer arm; use the `arm` service.
- Details of every topic, service and parameter: [src/magisros/README.md](src/magisros/README.md).

## Odometry from cameras (ArUco)

`/droneK/odom` always comes from an estimator, in simulation too: from the camera that looks at an ArUco marker on every drone
(ArUco detection + the EKF `ekf_fusion`), or from a mocap system. The simulation (the Gazebo camera in a 3 × 3 × 3 m room, topics
`/gazebo/camera/...`) and the real setup (one Logitech C920x, topics `/real/camera/...`) run the same detector and EKF. The
simulator's ground truth is not used by anything that flies the drone.

| Profile (`make use ...`) | Steps, one terminal each |
|---|---|
| `gazebo-camera` (simulation) | `make camera`, `make aruco`, `make drones`, `make ekf_fusion`, `make controller` |
| `real-camera` (real drones, roof camera) | `make camera` (usb or browser), `make aruco`, `make drones`, `make ekf_fusion`, `make controller` |
| `real-mocap` (real drones, lab mocap) | `make mocap`, `make drones`, `make controller` |

Every step prints `profile: ...`; a step that is not part of the chosen profile says so. Guide, camera setup and details:
**[src/aruco_detection/README.md](src/aruco_detection/README.md)**.

### The camera

Competition setup: **one** camera, laid flat against the roof in the centre of the 3 x 3 x 3 m room, looking straight down
(0.5° tilt), long image side along x. World frame: ENU, origin at the centre of the floor, x east, y north, z up. Drones fly at
about 1 m (the camera sees x ±0.7 h, y ±0.4 h at h below it). Markers: 6 cm (60 mm), custom 3x3 dictionary.

| I want to | Do |
|---|---|
| Move or turn the simulated camera | edit [`src/aruco_detection/config/cameras_sim.yaml`](src/aruco_detection/config/cameras_sim.yaml), then `make build` |
| Set where the real camera is | calibrate it: [`calibration/SETUP.md`](calibration/SETUP.md) (chessboard intrinsics, ChArUco board on the floor -> exact pose in ENU), or edit [`cameras_real.yaml`](src/aruco_detection/config/cameras_real.yaml) |
| Refine the real pose from floor markers | `make aruco_extrinsics REFS=refs.yaml` (details in [src/aruco_detection/README.md](src/aruco_detection/README.md)) |

A camera entry in `cameras_*.yaml` can say where it looks in three ways (the same file drives Gazebo, the EKF and the
real camera): `nadir_tilt_deg` + `tilt_toward`, `yaw_deg` + `pitch_deg`, or `forward` + `up_hint`; `up_hint` ends up on the image's
"up" side. After changing it, check in simulation that the detections and `/ekf2/droneK/odom` look right.

### Calibration and depth (z) accuracy

* [`calibration/`](calibration/README.md): boards (chessboard, ChArUco; A4 tiles for the bigger sizes), per-camera intrinsics, the ChArUco
  environment calibration (camera poses, marker size, the detector's corner bias) and a camera connection checker.
* z is the weak axis (depth only through the marker's apparent size); `corner_bias:=true` exists but is best left off.

## Accuracy test of the vision positioning (profile `real-vision-test`)

No flight: the drone with its ArUco plate is seen by the camera in the mocap lab, the real drone is connected through `magisros`, and the
**raw detection** (`/raw_aruco_detection/droneK/odom`), the **EKF** (`/ekf2/droneK/odom`) and the **mocap truth** are compared:

```bash
make use real-vision-test
make mocap ; make camera ; make aruco ; make drones ; make ekf_fusion     # one terminal each
make eval NAME=static_01 NOTE="drone on the floor"   # live window: position x y z, velocity x y z, roll pitch yaw; raw vs EKF vs mocap in one graph each
make record NAME=static_01                            # optional bag of the inputs
make runs ; make report RUN=latest ; make replay RUN=static_01 SET="camera.pos_noise_xy=0.003"
```
First time: `make record NAME=calib`, then `make mocap_extrinsics RUN=calib_...` (camera pose in the mocap frame). Details and the report:
**[src/localization_eval/README.md](src/localization_eval/README.md)**, [docs/mocap/07-recording-analysis.md](docs/mocap/07-recording-analysis.md).

## Mocap: odometry bridge and ground truth over UDP

Two mocap paths, fully documented in **[docs/mocap/](docs/mocap/README.md)**: `drone_odom_publisher` (pose source -> `/droneK/odom`, used by
`make drones` in the real-mocap profile) and the lab's ROS 1 mocap over UDP (`make mocap_probe`, `make mocap`, `make mocap_extrinsics`;
the accuracy test of the vision positioning against the mocap is the profile `real-vision-test`, section below; the lab-PC sender in `src/magis_mocap_udp/lab_pc/`, `rishabh_inter_iit.launch`).

## State estimation: IMU + camera + ToF (ekf_fusion)

`src/ekf_fusion` is a PX4-ekf2-style error-state EKF (C++), one per drone. It fuses the IMU telemetry, the overhead
camera, a downward ToF and the flight controller's attitude into position, velocity, roll / pitch / yaw and body
rates at 100 Hz, on `/ekf2/droneK/odom`. In simulation it reaches 3.6 mm 3D position error (raw camera
7.5 mm) and 0.16 / 0.20° roll / pitch. It goes silent when the camera track is lost, so the
controller's odometry timeout lands the drone.

Mode `px4` uses the raw per-frame camera. The IMU rate, the ToF switch, fault injection and recording are set in
`src/ekf_fusion/config/real.yaml`, the profile files (`src/magis_bringup/profiles/`) and the launch arguments:

```bash
make ekf_fusion TOF=false      # the profile's chain; TOF=true also uses the ToF range (the simulated drone has one)
```

Full description, parameters and results: **[src/ekf_fusion/README.md](src/ekf_fusion/README.md)**.

## Where is everything

```
magis_ws/                               the repo = a colcon workspace (run make from here)
├── Makefile -> src/magis_bringup/Makefile    every command: make help
├── Dockerfile                          the image: make docker (dev) / docker build -t magis . (standalone, webcam page :8080)
├── README.md                           this file
├── .github/workflows/ci.yml            CI: make docker, make build, make test
└── src/
    ├── magis_bringup/                  START HERE: make targets, launch files, Docker, docs
    │   ├── README.md                   the full user guide
    │   ├── Makefile                    use, camera, aruco, drones, ekf_fusion, mocap, controller, test, ...
    │   ├── docker/entrypoint.sh        container entrypoint (the Dockerfile is at the repo root)
    │   ├── profiles/                   real-camera, real-mocap, gazebo-camera (make use <name>)
    │   ├── launch/sim.launch.py        part:=world (make camera: Gazebo + room + camera), part:=drones (make drones)
    │   ├── launch/real.launch.py       make drones (real): magisros (+ drone_odom_publisher on the mocap)
    │   ├── scripts/drones.py           make drones_check: the real drones of config/drones.yaml
    │   └── docs/DESIGN.md              system design, data flow, ports, timing
    ├── camera_driver/                  THE CAMERA DRIVER: make camera MODE=usb|browser (config/camera_driver.yaml has every setting)
    ├── aruco_detection/                    ARUCO MARKER DETECTION (README.md = how to run and set up)
    │   ├── config/cameras_sim.yaml     simulated cameras: position + orientation (ceiling layout)
    │   ├── config/cameras_real.yaml    real cameras: position + orientation (EDIT for your room)
    │   ├── config/cameras_*_wall.yaml  the previous wall layout
    │   ├── config/detector.yaml        ArUco detector parameters
    │   ├── config/references_example.yaml   floor reference markers for aruco_extrinsics
    │   ├── launch/aruco_detect.launch.py    detectors (mode:=sim|real)   <- make aruco
    │   ├── aruco_detection/detector_node.py     image -> marker corners
    │   ├── aruco_detection/extrinsics.py        camera poses from floor markers
    │   ├── aruco_detection/detection.py, geometry.py, synthetic.py   ROS-free core (unit tested)
    │   ├── test/                            unit tests (make test)
    ├── aruco_detection_msgs/               MarkerDetections message (corner pixels of one camera frame)
    ├── ekf_fusion/                   STATE ESTIMATION: PX4-ekf2-style EKF, C++ (README.md = what, how, parameters, results)
    │   ├── include/, src/                   core (no ROS) + ros/ nodes: ekf2_node, ekf2_recorder; ekf2_replay
    │   ├── config/                          ekf2.yaml, modes.yaml, node.yaml, faults.yaml, ... (every number)
    │   └── scripts/, test/, docs/           experiment / analysis / tuning / fault tools, 37 gtests, design + results
    ├── magis_gazebo/                   GAZEBO SIDE
    │   ├── src/, include/              MagisPlugin: motors -> forces, state -> SITL
    │   ├── models/magis_x2/            Pluto model, hardware.yaml (airframe, drift, aruco marker), ArUco textures
    │   ├── models/c920_camera/         Gazebo model of the C920x camera
    │   ├── worlds/                     mocap_arena, aruco_room (make camera, gazebo-camera), magis_empty
    │   └── scripts/                    render_model.py, make_aruco_textures.py, preview_model.sh
    ├── magisros/                       ROS 2 <-> MSP bridge, drone_odom_publisher (odometry from ekf_fusion / mocap)
    ├── magis_swarm_control/            C++ swarm controller: one node, mission FSM, formations, waves, low level (rpty out)
    ├── pluto_ros2_package/             Pluto teleop and messages
    └── MagisV2/                        flight firmware (builds for the drone and as SITL)

created when you run things (not in git):  build/ install/ log/            colcon output
                                           ~/.magis/sitl/                  per-drone SITL settings, rendered models
                                           ~/.magis/cameras/               camera calibration, refined camera poses
```

| Topic | Where |
|---|---|
| Run the simulation | `make use gazebo-camera`, then `make camera`, `aruco`, `drones`, `ekf_fusion`, `controller` |
| Camera orientation and position | `src/aruco_detection/config/cameras_{sim,real}.yaml`, section above |
| Real cameras: set up, calibrate, run | [src/aruco_detection/README.md](src/aruco_detection/README.md) |
| How well does the tracking work (numbers, graphs) | [src/ekf_fusion/docs/RESULTS.md](src/ekf_fusion/docs/RESULTS.md) |
| Unit tests | `make test` (code in `src/*/test/`) |
| Drone model, marker, camera model, worlds | `src/magis_gazebo/` |
| Controller | `src/magis_swarm_control/` |
| System design, ports, timing | `src/magis_bringup/docs/DESIGN.md` |

| Folder | What |
|---|---|
| [`src/MagisV2`](src/MagisV2) | MagisV2 flight firmware (branch `feature/sitl`): builds for the Pluto and as SITL for your PC |
| [`src/magis_gazebo`](src/magis_gazebo) | Gazebo plugin, Pluto 1.2 model + hardware profile, worlds, `render_model.py` |
| [`src/magisros`](src/magisros) | ROS 2 ⇄ MSP bridge (pluto_ros2_package `plutonode` compatible), mocap odometry bridge |
| [`src/magis_swarm_control`](src/magis_swarm_control) | C++ swarm controller: operator commands in (`ARM`, `TAKEOFF`, `FORMATION`, `WAVE`, `LAND`), `rpty` sticks out |
| [`src/aruco_detection`](src/aruco_detection), [`aruco_detection_msgs`](src/aruco_detection_msgs) | Odometry from the camera (Gazebo or a C920x): ArUco detection + EKF |
| [`src/localization_eval`](src/localization_eval) | Accuracy test of the vision positioning: raw detection vs EKF vs mocap, live window, runs, reports, replay (profile `real-vision-test`) |
| [`src/magis_mocap_udp`](src/magis_mocap_udp) | Lab ROS 1 mocap over UDP into ROS 2 (`/mocap/plate/*`, `/real/mocap/camera/*`), camera extrinsics in the mocap frame, camera-vs-mocap accuracy. Docs: [docs/mocap](docs/mocap/README.md) |
| [`src/ekf_fusion`](src/ekf_fusion) | State estimation: PX4-ekf2-style EKF (IMU + camera + ToF + FC attitude), mode PX4-only (raw per-frame camera) |
| [`src/magis_bringup`](src/magis_bringup) | profiles (`make use`) and steps, Docker image, Makefile, user guide, design docs |
| [`src/pluto_ros2_package`](src/pluto_ros2_package) | Pluto teleop and messages (`custom_msgs`, `plutodrone`, `plutoserver`), from DronaAviation/pluto_ros2_package |
