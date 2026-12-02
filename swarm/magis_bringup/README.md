# Magis: simulate and fly Pluto / MagisV2 drone swarms with ROS 2

Simulate Pluto drones in Gazebo running the **real MagisV2 flight firmware** (software in
the loop), and fly them from **ROS 2** with roll, pitch, yaw and throttle (`drone_command`).
Real Plutos expose **the same ROS topics** as the simulated ones, so your code keeps working
on hardware. This repo gives you the building blocks for each drone (model, firmware, ROS
bridge, odometry): the profile `gazebo-camera` (`make use gazebo-camera`, section 4) starts 1 to 10 of them in Gazebo, or your own
swarm manager starts them itself.

```
 your ROS 2 node ──► /droneK/magisros/...  ──► magisros ──MSP──► MagisV2 firmware
        ▲                                                         (SITL in Gazebo, or a real Pluto)
        └──────────── /droneK/odom ◄── drone_odom_publisher ◄── ekf_fusion (camera markers + IMU), or your mocap system
```

Everything runs in Docker (ROS 2 Foxy + Gazebo 11), so the only thing you install is Docker.

---

## 1. What you need

| | |
|---|---|
| OS | Ubuntu (tested on 24.04) with a desktop (X11) for the Gazebo window |
| Docker | Docker Engine, with your user in the `docker` group |
| GPU (optional) | NVIDIA + `nvidia-container-toolkit` for fast rendering; without it use `GPU=0` |
| Firmware for real drones (optional) | `gcc-arm-none-eabi`, for `make fw` / `make flash` |

Check Docker: `docker run --rm hello-world`.

## 2. Set up (once)

```bash
git clone git@github.com:AerialRobotics-IITK/interiit_ariitk_drona_aviation.git ~/magis_ws     # or rubikscube05/magis_ws
cd ~/magis_ws
make docker      # build the image magis-sim:foxy (10-15 min the first time)
make build       # build the ROS packages and the SITL firmware inside the image
```

The repo is the whole workspace: `sim/MagisV2` (firmware, SITL), `sim/magis_gazebo`,
`control/magisros`, `swarm/magis_bringup` and `control/pluto_ros2_package`, all in this one repo.

All commands below are run from `~/magis_ws`. `make help` lists them all.

## 3. Repository structure

```
repo root                          the repo = a colcon workspace (colcon build --base-paths swarm control localization safety sim/magis_gazebo sim/magis_sim config)
├── Makefile                        one line: includes docker/Makefile
├── docker/                         Makefile (all targets), mk/ (debug.mk, analysis.mk), entrypoint.sh,
│                                   scripts/ (swarm_up.sh, swarm_controller.sh, swarm_commands.sh, vision_compare.sh, analyze.sh, start_ros.py, real_config.py; airlink/ empty)
├── Dockerfile                      the image magis-sim:foxy
├── config/                         ROS package magis_config: EVERY YAML (swarm/ control/ safety/ localization/ sim/ monitoring/ profiles/,
│                                   drones.yaml, markers.yaml, real.yaml); installed to share/magis_config with the same layout
├── swarm/
│   ├── magis_bringup/              launch/real.launch.py (N × magisros on real Plutos), docs/DESIGN.md, this guide
│   ├── magis_swarm_control/        C++ swarm controller: one node, mission FSM, formations, waves (rpty out)
│   └── magis_swarm_common/         shared structs, mission types, math (static library)
├── control/
│   ├── magis_low_level/            the low level cascade (static library)
│   ├── magisros/                   ROS 2 ⇄ MSP bridge (magisros, magisros_msgs, drone_odom_publisher)
│   └── pluto_ros2_package/         Pluto teleop and messages (custom_msgs, plutodrone, plutoserver)
├── safety/
│   ├── magis_safety/               camera view geofence, retreat, separation, take-off stagger, safety monitor (static library)
│   └── preflight/                  drones.py (reads drones.yaml, reachability check), start_gates.py (the gates of swarm_up.sh)
├── localization/
│   ├── aruco_detection/ + aruco_detection_msgs/   marker detection, raw pose; MarkerDetections message
│   ├── camera_driver/              USB / Jetson UDP / browser camera
│   ├── ekf_fusion/                 C++ PX4-style EKF per drone
│   ├── magis_mocap_udp/            lab ROS 1 mocap over UDP (lab_pc/ = the lab side)
│   ├── localization_eval/          accuracy test of the vision positioning
│   ├── calibration/                intrinsics and extrinsics scripts (results in config/localization/calibration/)
│   └── experiments/, tools/        Jetson camera test, small tools (mocap_yaw.py ...)
├── sim/
│   ├── magis_sim/                  launch/sim.launch.py: part:=world (Gazebo + room + camera), part:=drones (N × SITL + magisros)
│   ├── magis_gazebo/               Gazebo side
│   │   ├── src/MagisPlugin.cc      the plugin: motors → forces, state → SITL
│   │   ├── models/                 magis_x2 (Pluto 1.2: model.sdf.xacro, meshes/, hardware.yaml), c920_camera, README.md (how to make a model)
│   │   ├── worlds/                 mocap_arena, magis_empty, aruco_room
│   │   ├── scripts/render_model.py one drone's SDF from a model + hardware profile
│   │   └── docs/PHYSICS.md         the physics and sensor maths
│   ├── MagisV2/                    the flight firmware (branch feature/sitl); not a ROS package
│   │   ├── src/main/               firmware source (same code for the drone and SITL)
│   │   ├── tools/                  sim_magis.py, json_physics.py, msp_rc.py, sitl_flight_test.py
│   │   └── Makefile                make TARGET=PRIMUS_X2_v1 (drone) / TARGET=SITL (PC)
│   └── tests/                      empty for now
├── monitoring/                     analysis/ (recording, graphs: analyze.py), debug/ (make cam_check ...)
├── logs/                           everything a run writes (not in git, see logs/README.md)
├── docs/                           SCRIPTS_USAGE.md (the scripts), MOCAP_README.md, TAKEOFF_INVESTIGATION.md, manual/, ...
└── report/
```

Created when you run things (not in git):

| Path | What |
|---|---|
| `build/`, `install/`, `log/` | colcon build output (`make build`; `make clean-ws` removes them) |
| `logs/` | tests, flight CSVs, start-up logs, bags, ROS node logs (`logs/README.md`) |
| `sim/MagisV2/Build/foxy/SITL/magis_sitl` | the SITL firmware built for the container |
| `sim/MagisV2/Build/PRIMUS_X2_v1/*.hex` | firmware for the real drone (`make fw`) |
| `~/.magis/sitl/I<n>/` | per-drone SITL settings (`eeprom.bin`) and rendered model (`make drones` in the gazebo profile) |
| `~/.magis/sitl/swarm.yaml` | gazebo profile `make drones`: each drone's spawn position, ports, airframe and drift values |
| `~/.magis/cameras/` | camera intrinsics (`camK_c920.yaml`) and refined camera poses (`cameras_refined.yaml`) |

## 4. Run a simulation (profile `gazebo-camera`)

The simulation is built like the real setup: **everything the drone senses comes from a simulated sensor** (camera image,
IMU, attitude, barometer, ToF). Nothing reads the Gazebo ground truth, so the position of every drone comes from the camera,
exactly as on the real drone. Everything of the simulation is named `/gazebo/...` the way the hardware is `/real/...`.

Choose the profile once, then use the same short commands as on the real drone, one terminal each, in this order and each one
checked before the next:

```bash
make use gazebo-camera     # remembered in .magis_profile (git-ignored); `make use` shows it, `make use real-camera` switches back
make camera                # 1  Gazebo + the room (aruco_room) + the simulated camera -> /gazebo/camera/image_raw, camera_info
make aruco                 # 2  the ArUco detector on the Gazebo image                -> /gazebo/camera/markers
make drones                # 3  the drones (+ firmware SITL + magisros) placed into that Gazebo -> /droneK/magisros/...
make ekf_fusion            # 4  the EKF fusion + drone_odom_publisher                  -> /ekf2/droneK/odom, /droneK/odom
make controller            # 5  the controller (use_sim_time true), commands on /swarm/command
```

Every command prints `profile: gazebo-camera   step: ...`, and one that is no step of the profile says so. The values of the
profile are in `config/profiles/gazebo-camera.yaml`: `count` (number of drones, 1..10), `gui`, `world`, `tof`,
`use_sim_time`. For one run type them on the command line instead:

```bash
make drones COUNT=4                  # 4 drones (make controller and make ekf_fusion take COUNT=4 too)
make drones IDS=4                    # or choose the numbers (IDS=1,3): drone K = /droneK with marker K (same IDS for the other steps)
make camera GUI=false                # headless Gazebo (faster, works over SSH)
make drones DRIFT=0                  # ideal drones that hover exactly in place (default: they drift, see below)
make drones HW=config/sim/my_pluto.yaml MODEL=my_quad
make ekf_fusion TOF=true             # the filter also uses the simulated ToF range
```

`make camera` must be running first: `make drones` places the drones into that Gazebo (it waits for the spawn service).
The drones spawn on a grid around the centre of the 3 × 3 × 3 m `aruco_room` (0.4 m apart, a 6 cm marker on every drone, id =
drone number), drone *K* in `/droneK`; `~/.magis/sitl/swarm.yaml` lists every drone's spawn position, ports and drift values.
The roof camera (C920x, 1920 × 1080, 70.4° HFOV, flat on the roof centre) is in
[`config/localization/aruco_detection/cameras_sim.yaml`](../../config/localization/aruco_detection/cameras_sim.yaml). Stop with Ctrl-C or `make stop`.

**The simulated ToF** is a downward ray sensor on the drone (VL53L1X-like: 4 m, 5 mm noise, 30 Hz) that publishes
`/droneK/magisros/tof`, the topic a ToF plugin of `magisros` will publish on the real drone. `tof: false` in the profile (the
default) means `ekf_fusion` does not use it; `make ekf_fusion TOF=true` does. On the floor, closer than 3 cm, it reads "out of range".

**Ground truth.** The Gazebo pose `/droneK/gz/odom` is **not published** by default. Only for an offline accuracy check start the
drones with `make drones ARGS="truth:=true"`; the recorder of ekf_fusion can then log it as the `truth` stream. Nothing that flies
the drone reads it.

The pieces behind the commands: `make camera` = `ros2 launch magis_sim sim.launch.py part:=world`, `make drones` =
`... part:=drones`, `make aruco` = `ros2 launch aruco_detection aruco_detect.launch.py mode:=sim`, `make ekf_fusion` =
`ros2 launch ekf_fusion ekf_fusion.launch.py env:=gazebo`. The old `make sim`, `make sim_aruco` and `estimation.yaml`
(drones flying on Gazebo truth) are gone.

### The pieces (for your own swarm manager)

`make drones` starts these processes; your own swarm manager can start them itself instead.
A simulated drone is four processes plus one shared Gazebo. Drone *K* uses instance
`i = K − 1`, and every port follows from `i`:

| Piece | Command (in a `make dev` shell) | Talks on |
|---|---|---|
| Gazebo server (once) | `ros2 launch gazebo_ros gzserver.launch.py world:=<world file>` | |
| Gazebo window (optional) | `ros2 launch gazebo_ros gzclient.launch.py` | |
| the drone's model | `ros2 run magis_gazebo render_model.py --instance i --namespace droneK -o droneK.sdf` | |
| spawn it | `ros2 run gazebo_ros spawn_entity.py -entity droneK -file droneK.sdf -x X -y Y -z 0.02` | physics UDP `9002 + 10 i` |
| its firmware (SITL) | `$MAGIS_SITL_BIN -I i --sim json --eeprom <dir>/eeprom.bin` | MSP TCP `5761 + 10 i` |
| its ROS bridge | `ros2 run magisros magisros_node --ros-args -r __ns:=/droneK -p fcu_url:=tcp://127.0.0.1:<5761 + 10 i> -p use_sim_time:=true` | `/droneK/...` |
| camera + odometry (once) | `make aruco` and `make ekf_fusion` (the real chain; there is no ground-truth odometry) | `/droneK/odom`, TF |

Worlds are in `$(ros2 pkg prefix magis_gazebo)/share/magis_gazebo/worlds/`: `mocap_arena.world`
(8 × 8 m, origin at the centre, red = +X, green = +Y, 1 m grid) and `magis_empty.world`.
`$MAGIS_SITL_BIN` is set in every container (the SITL that `make build` built).

The same thing without `make drones`, for N drones, tested with 2 (`make dev`, then save as a
script and run it):

```bash
source install/setup.bash
N=2
ros2 launch gazebo_ros gzserver.launch.py \
  world:=$(ros2 pkg prefix magis_gazebo)/share/magis_gazebo/worlds/mocap_arena.world &
ros2 launch gazebo_ros gzclient.launch.py &          # the window; leave out for headless
sleep 6
for i in $(seq 0 $((N - 1))); do
  K=$((i + 1)); D=$HOME/.magis/sitl/I$i; mkdir -p $D
  ros2 run magis_gazebo render_model.py --instance $i --namespace drone$K -o $D/drone$K.sdf
  ros2 run gazebo_ros spawn_entity.py -entity drone$K -file $D/drone$K.sdf -x $i -y 0 -z 0.02
  (cd $D && $MAGIS_SITL_BIN -I $i --sim json --eeprom $D/eeprom.bin &)
  ros2 run magisros magisros_node --ros-args -r __ns:=/drone$K \
    -p fcu_url:=tcp://127.0.0.1:$((5761 + 10 * i)) -p use_sim_time:=true &
done
# the odometry: make aruco + make ekf_fusion (profile gazebo-camera), the same as on the real drone
wait
```

Then, in another `make dev` shell:

```bash
ros2 topic echo /drone1/magisros/state            # wait for connected: true, ok_to_arm: true
ros2 topic echo /drone1/odom                      # position in the world frame

# arm first: take_off is refused unless the drone is armed
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"   # kill switch, works at any time

ros2 launch plutoserver drone_comb.launch.py      # Pluto keyboard teleop for drone1 (section 5)
```

Rules for a swarm manager:
- **Unique instance per drone:** `i` sets the physics and MSP ports.
- **Spawn spacing:** at least about 0.3 m apart; the guards are 16 cm across.
- **Spawn one model at a time:** Gazebo handles spawns one after another and pauses physics
  for each. Starting many `spawn_entity.py` at once can make the last ones time out (30 s
  default). Stagger them, or pass `-timeout 120`.
- **One SITL settings file per drone:** keep one `eeprom.bin` per drone. Deleting it resets
  that drone's firmware settings.
- **Stopping:** `make stop` stops every magis container and everything in it.

### With or without the Gazebo window

`make camera` opens the window; `make camera GUI=false` (or `gui: false` in the profile) runs headless (faster, works over SSH).
The physics, firmware and ROS topics are identical either way. The window only *shows* the
world (`gzclient`); the simulation itself is `gzserver`. You can open the window on a running
headless simulation at any time: `make run CMD="gzclient"`.

In the window:
- drag with the left mouse button to rotate, right to pan, and scroll to zoom;
- double-click a drone to zoom to it, or right-click → **Follow** to keep it in view;
- the bottom bar shows the **real-time factor** (1.00 = real speed).

Front props are red and rear props blue, and they spin with the motor commands. Closing
the window doesn't stop the simulation. No NVIDIA GPU, or a black window: start `make dev`
with `GPU=0`.

### Drift and hardware profiles

Like a real Pluto in altitude hold, the simulated drones **drift**: nothing holds their
position. Each drone gets its own accelerometer and gyro bias and noise, motor thrust
mismatch, and wind with gusts, so each wanders in its own direction while holding altitude.
Your controller has to correct this, closing the loop on `/droneK/odom` (the camera + ekf_fusion in
sim, the camera or the mocap on the real drone). magisros never feeds `/droneK/odom` into the firmware.

With `make drones`: `DRIFT=0` (ideal drones), `HW=my_pluto.yaml` (your hardware profile), `MODEL=my_quad`.
For your own swarm manager, `render_model.py` decides each drone's errors:

```bash
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 -o drone1.sdf              # drift on (default profile)
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 --no-drift -o drone1.sdf   # ideal: hovers in place
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 --hardware config/sim/my_pluto.yaml -o drone1.sdf
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 --model my_quad -o drone1.sdf
```

It prints the values each drone got (`drone2 drift: accel bias [...]`; `--json` for all of
them, so your swarm manager can log them). Values are random per drone, but the same every
run, because they're seeded by the drone's UDP port.

The profile is `magis_gazebo/models/magis_x2/hardware.yaml`; copy it inside the workspace
to make your own. It holds:
- **airframe:** mass, inertia, motor thrust, drag, motor lag;
- **IMU:** accelerometer and gyro bias (a measured `[x, y, z]`, or `null` for a random value
  within `*_max`), and noise;
- **motors:** the thrust scale of each motor;
- **wind:** steady and gusts;
- **per-drone overrides:** `drones: {drone2: {...}}`.

Defaults: accelerometer bias up to 0.05 m/s² (≈ 0.3° tilt), steady wind up to 0.05 m/s,
gusts 0.05 m/s, which gives about 0.03–0.1 m/s of drift. A measured accelerometer bias of
`[0.08, 0, 0]` m/s² alone drifts a drone along +X at about 0.12 m/s. Details and equations:
`magis_gazebo/docs/PHYSICS.md` §12. How to make your own model:
`magis_gazebo/models/README.md`.

## 5. Fly with roll, pitch, yaw, throttle (`drone_command`)

MagisV2 is flown with **sticks**: roll, pitch, yaw and throttle, plus four AUX switches for
arming and modes. magisros takes them the same way as `pluto_ros2_package`'s `plutonode`, as
`custom_msgs/PlutoMsg` on `drone_command`. Your existing Pluto teleop and code work unchanged,
in simulation and on real drones.

### The message

```
custom_msgs/msg/PlutoMsg
  rc_roll, rc_pitch, rc_yaw, rc_throttle    µs, 1000..2000, 1500 = centre
  rc_aux1, rc_aux2, rc_aux3, rc_aux4        mode / arm switches (table below)
  command_type                              0 none, 1 take off, 2 land (both gated, see below)
  pluto_index                               which drone, on the global /drone_command (drone1 = 0)
  trim_roll, trim_pitch, is_auto_pilot_on   as in pluto_ros2_package
```

| Channel | Value | Effect |
|---|---|---|
| `rc_aux4` | 1500 / **1000** | **cannot arm** (ignored, throttled warning "call /droneK/arm") / **disarm** while armed (same as `arm false`) |
| `rc_aux3` | **1500** / 1000 | **altitude hold** (throttle = climb rate) / manual throttle |
| `rc_aux2` | 1000 / 1500 | developer mode off / on (runs the PlutoPilot user code) |
| `rc_aux1` | **1800** / 1500 / 1000 | normal (sticks relative to the nose) / **headfree** (relative to the heading at arming) / MAG |

The Pluto keyboard teleop sends `aux1 1500` (headfree) and `aux2 1500` (developer mode). For
your own code, `aux1 1800, aux2 1000, aux3 1500` is the plain setup.

### Where to send it

| Topic | Reaches |
|---|---|
| `/droneK/drone_command` | drone K |
| `/drone_command` with `pluto_index: K−1` | drone K (plutonode's global topic: index 0 = drone1) |
| `/droneK/drone_ap_command`, `/drone_ap_command` | autopilot offsets (`custom_msgs/PlutoMsgAP`), as in plutonode |

Like plutonode, **the last command is held** until the next one: send a message whenever
something changes, or keep streaming at 20–50 Hz from your controller. Publish from a node
that stays running. The first messages of a brand-new publisher (e.g. a one-off
`ros2 topic pub`) can be lost before ROS discovery finishes.

> **`drone_command` is off by default.** The `pluto_compat` plugin (the `plutonode` interface) is no
> longer in the default plugin set: fly with the `arm`, `take_off` and `land` services and the
> `rpty` topic. To use `drone_command` or the keyboard teleop below, start with
> `make drones PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat` (in either profile).
> `ros2 run magisros plutonode` always includes it.

### Arm, take off, move, land

**Arming is a safety switch.** The drone cannot take off unless it was armed through the arm
service first. Each command below is complete: copy any single line into a `make dev`
terminal. The `drone_command` lines keep publishing (`-r 10`); press Ctrl-C before sending
the next one. The drone keeps the last values it received.

```bash
# 1. arm: motors armed, idle spin. Refused unless the FCU is connected and ok_to_arm.
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"

# 2. take off: climb to 1 m above the take-off point and hold. Refused unless armed.
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
# (command_type: 1 in a drone_command does the same, with altitude = parameter
#  default_takeoff_altitude, 1.0 m, and the same arm check)

# move (the drone keeps the last values; send "centre" to stop leaning)
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1560, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # pitch forward
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1440, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # pitch back
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1560, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # roll right
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1440, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # roll left
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1600, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # yaw right (clockwise)
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1400, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # yaw left
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1600, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # climb
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1400, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # descend
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500}"   # centre: hold

# land: the firmware descends, touches down and disarms
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
# (command_type: 2 in a drone_command does the same)

# kill switch: disarm at any time, also in the air (the motors stop)
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"
```

Every response has `success` and `message`; the message says why a request was refused
(`not armed, call /drone1/arm first`, `already flying`, ...). In `plutonode` mode (no
namespace) the services are `/arm`, `/take_off` and `/land`.

Other drones: change `/drone1/` to `/drone2/` ... `/drone10/`. Or use the global topic with
`pluto_index` (0 = drone1, 1 = drone2, ...):

```bash
ros2 topic pub -r 10 /drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500, pluto_index: 1, command_type: 1}"   # drone2 take off (needs /drone2/arm first)
```

Notes:
- **`command_type` is gated.** `1` is the same as `/droneK/take_off` and is refused (with a
  throttled warning) unless the drone is armed; `2` is the same as `/droneK/land`. The
  firmware's own take-off command, which could arm by itself, is never sent.
- **`rc_aux4: 1500` cannot arm.** With the arm latch open it is ignored and logs
  "drone_command cannot arm; call /droneK/arm" (at most every 5 s). `rc_aux4: 1000` while armed
  disarms, like `arm false`: if you stream `rc_aux4: 1000` and then call `/droneK/arm true`,
  your next message disarms again, so stream `rc_aux4: 1500` once armed. The parameter
  `allow_msg_arming:=true` brings the old behaviour back (an escape hatch, off by default).
- The arm latch is cleared (aux4 forced to 1000) by `arm false`, when the firmware disarms by
  itself (after LAND, failsafe, crash), when the FCU link is lost and at node start. Call
  `/droneK/arm true` again before the next flight; a held `drone_command` cannot re-arm.
- A `drone_command` held from before take-off (for example throttle 1600, pitch 1560) resumes
  after the take-off climb releases the sticks. Send a centred command first if you do not
  want that.
- The old services `/droneK/magisros/cmd/arming`, `cmd/takeoff` and `cmd/land` still exist as
  deprecated aliases of the same functions: `cmd/takeoff` no longer arms by itself.
  `set_mode` (ALTHOLD, ANGLE: disarmed only, DEV_ON/DEV_OFF) is unchanged and cannot arm.
- Services come from the `command` plugin (`plugin_allowlist`). Without it there are no
  services and the drone can only be armed with `allow_msg_arming`.
- Raw sticks without the AUX channels: `/droneK/magisros/rc/override` (`magisros_msgs/OverrideRCIn`,
  `channels: [roll, pitch, throttle, yaw]`, `0` = default). This expires after 0.5 s; a newer
  `rc/override` takes the sticks from a held `drone_command` and keeps its AUX switches.

### Sticks with `rpty` (roll, pitch, throttle, yaw)

`/droneK/rpty` (`magisros_msgs/msg/Rpty`) is the simple way to fly after arming and taking off
with the services. It carries only the four sticks:

```
uint16 roll        # µs, 1000..2000, 1500 = centre (clamped)
uint16 pitch
uint16 throttle    # in alt hold: (throttle − 1500)/4 cm/s climb rate, 1500 = hold altitude
uint16 yaw
```

- The values are **stored and held** until the next message, like a `drone_command`. They
  override the sticks of any held `drone_command` (its AUX switches stay) and of
  `rc/override`, while the newest source wins.
- `0` releases that channel to the default (centre; throttle 0 = hold in alt hold). All four
  `0` releases the override completely.
- It has no AUX channels, so it **cannot arm**: arm with `/droneK/arm` first.
- Parameter `rpty_timeout` (s, default `0.5`; `0` = hold until the next message) releases the
  override when no message arrives for that long (sticks centre, altitude hold keeps the drone level):
  a failsafe against a publisher that dies while the last values are still applied.
- In alt hold the motors stay at idle after arming until the throttle goes above 1500 once;
  `take_off` does that for you.

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
ros2 topic pub -r 10 /drone1/rpty magisros_msgs/msg/Rpty "{roll: 1500, pitch: 1560, throttle: 1500, yaw: 1500}"   # lean forward
ros2 topic pub --once /drone1/rpty magisros_msgs/msg/Rpty "{roll: 0, pitch: 0, throttle: 0, yaw: 0}"            # release
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
```

### The pluto_ros2_package workflow (keyboard teleop)

Exactly as in the pluto_ros2_package README, with magisros in place of `plutonode`:

With a simulation running (section 4), or for one real Pluto (laptop on its WiFi):

```bash
ros2 run magisros plutonode                     # real Pluto only: drop-in for plutodrone plutonode
ros2 run plutoserver plutoserver                # telemetry printout (/pluto_service, drone1)
ros2 launch plutoserver drone_comb.launch.py    # keyboard teleop: flies drone1 (pluto_index 0)
```

Keys:

| Key | Action | Key | Action |
|---|---|---|---|
| Space | disarm (kill switch; it cannot arm) | q | take off (only after `/droneK/arm`) |
| e | land | w / s | up / down |
| ↑ / ↓ | forward / back | ← / → | left / right |
| a / d | yaw left / right | r | centre all sticks |

Arm first with `ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"`; the
teleop's Space key no longer arms, and while armed its `aux4 1000` disarms.

Movement keys are held until another key (press `r` to stop). The teleop reads your keyboard
through the desktop (X11), so keys typed in any window reach it while it runs. Outside Docker,
`ros2 run magisros plutonode` is the drop-in for `ros2 run plutodrone plutonode`
(connects to `tcp://192.168.4.1:23`; `--ros-args -p fcu_url:=...` to change).

### Status and telemetry

```bash
ros2 topic echo /drone1/magisros/state       # connected, armed, ok_to_arm, mode
ros2 topic echo /drone1/odom                 # position, velocity, attitude (world frame)
ros2 topic echo /drone1/magisros/altitude    # the flight controller's altitude estimate
ros2 topic echo /drone1/magisros/imu/data    # the flight controller's attitude and rates
```

## 6. Write your own controller

The firmware has no position or velocity input. Your controller closes those loops in ROS:
it reads `/droneK/odom` and sends sticks on `/droneK/drone_command`.

```
 your setpoint ─► [ your controller ] ── /droneK/drone_command (roll, pitch, yaw, throttle, aux) ──► magisros ──MSP──► MagisV2
                        ▲                                                                      (angle + alt-hold loops)
                        └──────── /droneK/odom (position, velocity, attitude) ◄── Gazebo / mocap
```

### What each stick does (altitude hold, `aux1 1800`)

Measured in the simulation (true values from Gazebo) with the real firmware:

| Stick (µs from 1500) | Firmware does | Measured |
|---|---|---|
| **roll** | tilt angle, + = right side down (flies right) | ±20 → 1.3°, ±60 → 4.2°, ±100 → 7.2°, ±150 → 12.4°, ±200 → 17.6°, ≥ ±300 → 22° (limit) |
| **pitch** | tilt angle, + = nose down (flies forward) | same as roll |
| **yaw** | turn rate, + = **clockwise** seen from above | linear: ±100 → 0.27 rad/s, ±200 → 0.53, ±400 → 1.07 rad/s |
| **throttle** | climb rate, + = up; 1500 = hold altitude | ±40 µs deadband; ±100 → 0.22 m/s, ±200 → 0.45 m/s |

Rules of thumb:
- **tilt** ≈ 14 µs per degree (linear up to about 12°);
- **yaw rate** ≈ 375 µs per rad/s;
- **climb** ≈ 430 µs per m/s, beyond the deadband.

With `aux1 1800` roll and pitch are relative to the **nose**. With `aux1 1500` (headfree)
they're relative to the heading at arming. ENU yaw rate is counter-clockwise positive, so
`yaw = 1500 − 375 · ω_z`. Check the map on your real Pluto before trusting the gains (issue #4).

### Feedback

| Topic | Use |
|---|---|
| `/droneK/odom` (`nav_msgs/Odometry`) | position, velocity (world ENU), attitude: what a position/velocity loop needs |
| `/droneK/magisros/imu/data` | the flight controller's own attitude estimate and rates |
| `/droneK/magisros/altitude` | the flight controller's altitude estimate |
| `/droneK/magisros/state` | `armed`, `connected` |

### A typical cascade

```
position error ──P──► velocity setpoint ──PI──► acceleration (world) ──rotate by yaw──► (forward, left)
   ─► tilt = atan(a / g) ──► pitch = 1500 + 14·pitch°   roll = 1500 + 14·roll°   (roll° = −atan(a_left / g))
yaw error ──P──► turn rate ──► yaw = 1500 − 375·ω
height error ──P──► climb rate ──► throttle = 1500 ± max(50, 430·|v_z|)   (1500 when |v_z| is tiny)
```

Clamp tilt to about 12° to stay in the linear part. Send at 20–50 Hz from a timer.

### Skeleton

```python
import math
import rclpy
from custom_msgs.msg import PlutoMsg
from nav_msgs.msg import Odometry

from magisros_msgs.srv import TakeOff
from std_srvs.srv import SetBool

rclpy.init()
node = rclpy.create_node("my_controller")
cmd = node.create_publisher(PlutoMsg, "/drone1/drone_command", 10)
arm = node.create_client(SetBool, "/drone1/arm")
take_off = node.create_client(TakeOff, "/drone1/take_off")
odom = {}
node.create_subscription(Odometry, "/drone1/odom", lambda m: odom.update(msg=m), 10)

def sticks(roll_deg=0.0, pitch_deg=0.0, yaw_rate=0.0, climb=0.0, command_type=0):
    m = PlutoMsg()
    m.rc_roll = int(1500 + 14 * roll_deg)
    m.rc_pitch = int(1500 + 14 * pitch_deg)
    m.rc_yaw = int(1500 - 375 * yaw_rate)                      # rad/s, counter-clockwise +
    m.rc_throttle = 1500 if abs(climb) < 0.03 else int(1500 + math.copysign(max(50, 430 * abs(climb)), climb))
    m.rc_aux1, m.rc_aux2, m.rc_aux3, m.rc_aux4 = 1800, 1000, 1500, 1500   # aux4 1500 does not arm: the arm service does
    m.command_type = command_type
    return m

def step():                                    # your control law here, 50 Hz
    if "msg" in odom:
        cmd.publish(sticks(pitch_deg=2.0))     # e.g. lean forward 2 degrees

node.create_timer(0.02, step)

def call(client, request):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    return future.result()

arm.wait_for_service()
res = call(arm, SetBool.Request(data=True))                    # arm first: take_off is refused otherwise
node.get_logger().info("arm: %s (%s)" % (res.success, res.message))
if res.success:
    res = call(take_off, TakeOff.Request(altitude=1.0))        # climbs, then holds
    node.get_logger().info("take_off: %s (%s)" % (res.success, res.message))
rclpy.spin(node)
```

One controller per drone: drone K reads `/droneK/odom` and writes `/droneK/drone_command`.

## 7. The ROS interface (the same for sim and real drones)

Drone *K* lives in the namespace `/droneK`.

| What | Topic / service | Type |
|---|---|---|
| Position, velocity (world frame) | `/droneK/odom` | `nav_msgs/Odometry` |
| Pose only | `/droneK/pose` | `geometry_msgs/PoseStamped` |
| TF | `world` → `droneK/base_link` | |
| Status (connected, armed, mode, battery) | `/droneK/magisros/state` | `magisros_msgs/State` |
| **Arm** / disarm (`true` / `false`, the kill switch) | `/droneK/arm` | `std_srvs/srv/SetBool` |
| **Take off** (altitude in m; refused unless armed) | `/droneK/take_off` | `magisros_msgs/srv/TakeOff` |
| **Land** (`true`) | `/droneK/land` | `std_srvs/srv/SetBool` |
| Deprecated aliases of the three above | `/droneK/magisros/cmd/arming`, `cmd/takeoff`, `cmd/land` | `magisros_msgs/srv/CommandBool`, `CommandTOL` |
| Flight mode | `/droneK/magisros/set_mode` | `magisros_msgs/srv/SetMode` |
| **Sticks** (roll, pitch, throttle, yaw; held) | `/droneK/rpty` | `magisros_msgs/msg/Rpty` |
| Sticks + switches (needs `pluto_compat`, off by default) | `/droneK/drone_command`, or `/drone_command` with `pluto_index` K−1 | `custom_msgs/PlutoMsg` |
| Pluto autopilot offsets | `/droneK/drone_ap_command`, `/drone_ap_command` | `custom_msgs/PlutoMsgAP` |
| Pluto telemetry (drone1) | calls `/pluto_service` | `custom_msgs/srv/PlutoPilot` |
| IMU, magnetometer | `/droneK/magisros/imu/data`, `imu/mag` | `sensor_msgs/Imu`, `MagneticField` |
| Altitude, battery | `/droneK/magisros/altitude`, `battery` | |
| Raw sticks | `/droneK/magisros/rc/override` (in), `rc/in` (out) | |

**Frames and units**:
- `world` is ENU: x and y on the floor, z up, in metres. Its origin is the centre of the arena
  in sim, and your mocap origin on real drones.
- `base_link` is FLU: x forward, y left, z up.
- `/droneK/odom` velocities are in the **world** frame.
- Sticks are in µs (1000..2000, 1500 = centre). Roll and pitch are relative to the nose
  (`aux1 1800`) or to the heading at arming (headfree, `aux1 1500`).
- A `drone_command` is held until the next one. `rc/override` expires after 0.5 s.


## 8. Fly real drones

Real Plutos speak MSP over WiFi (TCP port 23) or USB. `magisros` is the same node in sim and
on hardware, and `drone_odom_publisher` turns your motion-capture data into the same `/droneK/odom`.

```bash
make use real-camera                       # or real-mocap: the test is chosen once (see below)
make drones                                # one Pluto, joined to its own WiFi (192.168.4.1) or the enabled drones of drones.yaml
make drones FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23   # several Plutos on one router
make drones FCU=serial:///dev/ttyUSB0:115200 MOCAP=false        # USB cable, no mocap
make drones_check                          # are the drones of drones.yaml reachable?
```

**Drones on the router (`config/drones.yaml`).** Without `FCU=`, `make drones` flies every drone with `enabled: true`
in `config/drones.yaml` (`tcp://<ip>:<port>`; **the drone number is the ArUco id of the marker mounted on it**: `aruco_id: 3` makes it `/drone3`, with odometry `/ekf2/drone3/odom`, and the detections of marker 3 go to it; without `aruco_id` the entry's position in the file is used; ids must be unique); with neither, it
uses the one Pluto on its own WiFi (`tcp://192.168.4.1:23`). The file also holds the router (`ssid`, `subnet`) and the
steps to put a Pluto on the router (laptop on the Pluto's own WiFi, `telnet 192.168.4.1 23`, then `+++AT MODE 3` and
`+++AT STA <router ssid> <password>`; reserve each IP for the drone's MAC in the router). Keep the router password out
of the repo. `make drones_check` checks every entry: is the MSP port reachable, and, by MAC, did the IP move?

**The two real tests are profiles** (`make use <name>`, then one terminal per step, the same words as in the simulation):

| Profile | Steps (one terminal each, in this order) |
|---|---|
| `real-mocap` | `make mocap` (UDP receiver of the lab PC), `make drones` (drones + `drone_odom_publisher` on the mocap), `make controller` |
| `real-camera` | `make camera` (usb or browser), `make aruco`, `make drones` (magisros only), `make ekf_fusion`, `make controller` |

**Lab mocap test (`config/real.yaml`).** All topic names and options of the mocap test live in
`config/real.yaml`. `make mocap` runs the UDP receiver, which publishes `/real/mocap/<body>/pose` and
`/real/mocap/<body>/velocity` (both in the inertial frame). `make drones` starts the drones from `drones.yaml` and
`drone_odom_publisher` (source `pose_velocity`), which turns the pose + velocity of each drone body into `/droneK/odom`; only the
drone bodies are read, `camera` and `charuco` stay for analysis. Then `make controller` (use_sim_time false).

**Standalone image.** `make docker_app` builds `./Dockerfile` as a self-contained image (workspace built in):
`docker run --rm -p 8080:8080 magis:latest`, open `http://localhost:8080`, press Start. `make docker` builds the
`dev` target of the same Dockerfile (the Makefile mounts the workspace).

With `FCU=...` on the command line the drones are 1, 2, ... in that order, or set the ArUco ids yourself: `IDS=1,3,4`. Drone *K* is `/droneK`. `make drones` starts one
magisros per drone (and, in the real-mocap profile, `drone_odom_publisher` reading the mocap topics of `config/real.yaml`).

The same by hand, e.g. from your own swarm manager, in a `make dev` shell (host networking;
USB serial devices are passed in):

```bash
# one magisros per drone (drone K = your K-th Pluto)
ros2 run magisros magisros_node --ros-args -r __ns:=/drone1 -p fcu_url:=tcp://192.168.4.1:23      # Pluto in AP mode
ros2 run magisros magisros_node --ros-args -r __ns:=/drone2 -p fcu_url:=tcp://192.168.1.102:23    # station mode
ros2 run magisros magisros_node --ros-args -r __ns:=/drone3 -p fcu_url:=serial:///dev/ttyUSB0:115200

# odometry from mocap, for all of them
ros2 run magisros drone_odom_publisher --ros-args -p count:=3 -p source:=pose -p input_topic:="/vrpn_mocap/{name}/pose"
```

- For more than one Pluto, put them in WiFi **station mode** on one router so each gets its own IP.
- **Mocap:** publish each drone's pose as `geometry_msgs/PoseStamped` on
  `/vrpn_mocap/droneK/pose` (the `vrpn_mocap` default; change `input_topic`). Define each
  rigid body with x forward, y left, z up, its origin at the drone's centre, and a z-up mocap world.
- Without mocap, everything works except what needs `/droneK/odom` (your position or velocity loops).
- For one Pluto with the Pluto teleop, `ros2 run magisros plutonode` is the drop-in for
  pluto_ros2_package's `plutonode`.

Then run your node or the Pluto teleop exactly as in simulation.

**Odometry from the camera instead of mocap** (profile `real-camera`: five terminals, each one is checked before the next is started). A Logitech C920x on the roof and an ArUco marker on every drone:

```bash
make use real-camera
make camera                  # 1  the camera driver  -> /real/camera/image_raw/compressed + camera_info   (MODE=usb|browser)
make aruco                   # 2  the ArUco detector  -> /real/camera/markers   (3x3 markers; check /real/camera/debug_image)
make drones                  # 3  the drones (magisros only) -> /droneK/magisros/{imu/data,attitude,state,...}
make ekf_fusion              # 4  the filter + drone_odom_publisher -> /ekf2/droneK/odom and /droneK/odom   (TOF=true: also the ToF)
make controller              # 5  the controller (use_sim_time false)
```

Check each phase before starting the next: after 1 `ros2 topic hz /real/camera/image_raw/compressed`; after 2 `/real/camera/markers` and `/real/camera/debug_image`; after 3 `ros2 topic list | grep magisros` (the IMU and attitude topics must be there, and `tof` if the drone has a ToF publisher: that decides TOF=true or false); after 4 `ros2 topic hz /drone1/odom`.
Settings: the camera `config/localization/camera_driver/camera_driver.yaml`, the drone IMU rates `camera:` of `config/real.yaml`, the filter run `config/localization/ekf_fusion/real.yaml`.

`make drones` does not start the camera: `make camera` is the camera driver ([../camera_driver/README.md](../../localization/camera_driver/README.md): modes usb and
browser, every setting in its `config/camera_driver.yaml`) and `make aruco` the detector. Camera setup (stable device name,
calibration, positions, marker size): [../camera_driver/README.md](../../localization/camera_driver/README.md), [../aruco_detection/README.md](../../localization/aruco_detection/README.md).

**Accuracy test of the vision positioning** (profile `real-vision-test`, no flight): `make use real-vision-test`, then `make mocap`, `make camera`,
`make aruco`, `make drones`, `make ekf_fusion`, `make eval NAME=...` (live window: raw detection vs EKF vs mocap), optionally `make record NAME=...`; afterwards
`make runs`, `make report RUN=latest`, `make replay RUN=... SET="key=value"`. Full description: [../localization_eval/README.md](../../localization/localization_eval/README.md).

**Safety**: test in sim first. Fly in a netted area with props guarded. Keep a way to
land (`/droneK/land`) or disarm ready. The kill switch is `/droneK/arm false`: it works at any
time, also in the air, and stops the motors. Arming is an explicit step: nothing takes off
unless `/droneK/arm true` came first, and the arm latch is cleared again after every disarm,
on FCU link loss and at start-up. A drone armed on the ground does not disarm by itself in
Rx_ESP mode (see section 12).

## 9. Tests

```bash
make sitl-test             # firmware + built-in physics: arm, climb, alt hold; no Docker or Gazebo
make test                  # unit tests (aruco_detection), in the container
```

Before the swarm layer was taken out, the same pieces were validated with 1 to 10 drones per
simulation: real-time factor 0.99–1.00, and every drone took off, held 1 m and landed (see
the issue tracker, issue #1).

## 10. All commands

| Command | Does |
|---|---|
| `make use <profile>` | choose the test once: `real-camera`, `real-mocap`, `real-vision-test`, `gazebo-camera` (`make use` shows the current one) |
| `make eval`, `make record`, `make runs`, `make report RUN=...`, `make replay RUN=...` | the accuracy test (profile real-vision-test; `eval` / `record` also work in gazebo-camera with `TRUTH=true`) |
| `make camera`, `make aruco`, `make drones`, `make ekf_fusion`, `make mocap`, `make controller` | the steps of the profile (real or Gazebo, same words); `make drones COUNT=N DRIFT=0 HW=... MODEL=...` in the gazebo profile |
| `make drones_check` | are the drones of `drones.yaml` reachable (laptop on their router) |
| `make drones FCU=url1,url2,... [MOCAP=false]` | the real Plutos: magisros per drone (+ the mocap odometry in the real-mocap profile) |
| `make aruco_extrinsics REFS=...`, `make calibrate [MODE=usb]` | camera poses, intrinsics |
| `make test` | unit tests in the container |
| `make dev` | ROS 2 shell (open as many as you like); `cb` rebuilds your workspace |
| `make run CMD="..."` | run one command in the container |
| `make stop` | stop all magis containers |
| `make docker`, `make build`, `make clean-ws` | image, build, clean build |
| `make fw [BOARD=PRIMUS_X2_v1]`, `make flash`, `make st-flash` | build and flash the real firmware |
| `make sitl-test` | firmware simulation on the host, no Docker (`make sitl`, `sim-lite` and `preview` are removed) |

Variables: `ROS_DOMAIN_ID` (default 0), `GPU=0|1`, `GUI=true|false`, `WORLD`, `MAX_DRONES` (10),
`DRIFT=0|1` (default 1), `HW` (hardware profile YAML), `MODEL` (model folder, default magis_x2),
`FCU` (tcp://192.168.4.1:23), `MOCAP` (true), `MODE` (usb | browser, `make camera`), `CAM_DEVICE` / `CAM_PORT` / `CAM_RAW` / `CAM_STRICT` (`make camera`, one run), `TOF` (true | false, `make ekf_fusion`), `MARKER_CM` (5), `CAM_FPS` (30), `COUNT` (drones of the gazebo profile), `PROFILE` (one run with another profile), `SPAWN` (0,0), `PLUGINS` (magisros plugins, comma separated; empty = the default set, which has no `pluto_compat`, so `drone_command` is off: use `PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat` for it).

## 11. Your own ROS packages

Put them in a folder of `~/magis_ws` (for example `sim/` or `control/`), then build them in a `make dev` shell with `cb`, or add
their folder to `COLCON_PATHS` in `docker/Makefile` so `make build` includes them. Code
written against the interface in section 7 runs unchanged on real drones.

## 12. Troubleshooting

| Problem | Fix |
|---|---|
| `image magis-sim:foxy missing` | `make docker` |
| `The message type 'aruco_detection_msgs/msg/MarkerDetections' is invalid`, or `Unknown package 'magisros_msgs'` (the same for `/droneK/magisros/state`, `/altitude`, `/battery`) | you looked in a **normal terminal**: your laptop (ROS 2 Humble) has not loaded this workspace and cannot decode our custom messages (standard ones like Odometry or Image read fine anywhere). Use the container: `make echo T=/real/camera/markers`, `make hz T=...`, `make topics`, `make info T=...`, or a `make dev` shell. A `make dev` shell opened **before** a `make build` does not know packages built since (open a new one, or `source install/setup.bash`); a `make dev` on an unbuilt workspace says so |
| `ros2 topic hz` shows nothing on a camera / marker topic | Foxy's `ros2 topic hz` subscribes reliable and never connects to the best-effort camera and detector topics: use `make hz T=...` |
| `drone count must be 1..10` | use a number from 1 to 10: `make drones COUNT=4` |
| `ros2 topic pub ...` fails with `ValueError: Empty module name` | the message type is empty: a shell variable like `$P` isn't set in this terminal. Write the type out: `custom_msgs/msg/PlutoMsg` |
| No Gazebo window / `cannot open display` | run from the desktop session; `xhost +local:` |
| Slow or black window, GL errors | `GPU=0 make camera` (or `GPU=0 make dev`), or install `nvidia-container-toolkit` |
| `port ... already in use` | an old SITL or Gazebo is still running: `make stop` |
| `spawn_entity.py`: "Service /spawn_entity unavailable" | Gazebo isn't up yet, or is busy spawning others: wait for `gzserver`, spawn one at a time or pass `-timeout 120` |
| Drones behave strangely, or move without commands | another ROS 2 system on the same network and domain is publishing to `/droneK/...`. Isolate yours: `ROS_DOMAIN_ID=21` in front of every make command (`ROS_DOMAIN_ID=21 make camera`, `ROS_DOMAIN_ID=21 make drones`, ...) |
| `ros2 topic list` in `make dev` shows no drones | same `ROS_DOMAIN_ID` in every terminal? sim fully started? |
| A drone won't arm | `ros2 topic echo /droneK/magisros/state`; delete `~/.magis/sitl/I<K-1>/` to reset its saved settings. The `/droneK/arm` message says why (`FCU not ready to arm: ...`) |
| `take_off` refused: `not armed, call /droneK/arm first` | arm first: `ros2 service call /droneK/arm std_srvs/srv/SetBool "{data: true}"`. This also applies to `command_type: 1` and to the old `cmd/takeoff` |
| `drone_command cannot arm; call /droneK/arm` in the log | `rc_aux4: 1500` no longer arms. Call the arm service (or set `allow_msg_arming:=true`) |
| Drone is disarmed after landing / reconnecting, and `take_off` is refused again | by design: the arm latch is cleared on disarm, FCU self-disarm and link loss. Call `/droneK/arm true` again |
| Drone disarmed by itself while waiting on the ground | firmware auto-disarm (`auto_disarm_delay`, 5 s with throttle low) only applies when arming by sticks. In Rx_ESP mode (AUX4 arm, throttle held at 1500 after arming) it should not trigger; if it does, the latch is cleared and `/droneK/arm true` is needed again |
| Velocity commands only move up/down | no `/droneK/odom` (on real drones: check the mocap topic; with cameras: is `make aruco` running and tracking?) |
| `take_off` refused, `no fresh odom` (gazebo profile) | the camera does not see the drone. Check `/gazebo/camera/debug_image` and `ros2 topic echo /ekf2/drone1/diag`; the roof camera sees x ±0.70 h, y ±0.40 h below it (h = height below the camera), so a drone outside that footprint is not seen |
| Black camera images, `gzserver` GL errors | the simulated camera needs an OpenGL display like the window does: run from the desktop session, `xhost +local:`, or `GPU=0` |
| `aruco_camera_node`: `UVC controls not accepted` / `gave 640x480 YUYV` | the camera or driver did not take the setting; see `v4l2-ctl -d /dev/video0 --list-formats-ext`, and `ARGS="cam_strict:=false"` to run anyway (not for flying) |
| `ros2 topic echo /gazebo/camera/markers` shows nothing | the detections are best-effort: `ros2 topic echo --qos-reliability best_effort /gazebo/camera/markers` (or `ros2 topic hz`) |

## 13. How it fits together

In-depth docs:
- **[docs/DESIGN.md](docs/DESIGN.md)**: components, processes and ports, data flow (commands,
  sensors, odometry), lockstep timing, SITL / plugin / magisros internals, how to extend.
- **[../magis_gazebo/docs/PHYSICS.md](../../sim/magis_gazebo/docs/PHYSICS.md)**: the plugin's physics:
  rotor thrust and yaw torque, motor lag, drag, frames, accelerometer and sensor maths,
  parameters, fitting to a real drone.

| Repo | Like (ArduPilot) | Role |
|---|---|---|
| `MagisV2` (`TARGET=SITL`) | ArduPilot SITL | the flight firmware, built for your PC as well as the drone |
| `magis_gazebo` | `ardupilot_gazebo` | Gazebo plugin (motors, sensors, lockstep), Pluto model, worlds |
| `magisros` | MAVROS | ROS 2 ⇄ MSP bridge (`magisros`) and the odometry bridge (`drone_odom_publisher`) |
| `magis_bringup` (this repo) | `ardupilot_gz` | profiles + `make` steps (launch files), Docker image, Makefile, user guide, design docs |
| `pluto_ros2_package` | | existing Pluto teleop, works through magisros |

Per drone *K* (instance *K−1*): firmware MSP on `tcp://127.0.0.1:5761+10(K−1)`, physics on
UDP `9002+10(K−1)`, saved settings in `~/.magis/sitl/I<K−1>/`.

Notes:
- The containers use host networking and run as your user. ROS discovery works between all the make steps, all `make dev` shells and the host.
- The simulated drone hovers at mid-stick (about 1500 µs) on purpose. MagisV2's altitude hold
  assumes it, so a real Pluto that hovers well above mid-stick (heavy payload, weak battery) will sag
  after each stick release.
- Model values (mass, inertia, thrust, drag, sensor errors, wind) live in
  `magis_gazebo/models/magis_x2/hardware.yaml`. Measure your drone and update them (section 4).
