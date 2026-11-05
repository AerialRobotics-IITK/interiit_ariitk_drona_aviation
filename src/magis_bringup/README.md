# Magis: simulate and fly Pluto / MagisV2 drone swarms with ROS 2

Fly **1 to 10 Pluto drones** in Gazebo, running the **real MagisV2 flight firmware**
(software in the loop), and control them from **ROS 2**. When you move to real drones,
your code keeps working: real Plutos expose **the same ROS topics** as the simulated ones.

```
 your ROS 2 node ──► /droneK/magisros/...  ──► magisros ──MSP──► MagisV2 firmware
        ▲                                                         (SITL in Gazebo, or a real Pluto)
        └──────────── /droneK/odom ◄── magis_mocap ◄── Gazebo ground truth, or your mocap system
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
git clone --recursive git@github.com:rubikscube05/magis_ws.git ~/magis_ws
cd ~/magis_ws
make docker      # build the image magis-sim:foxy (10-15 min the first time)
make build       # build the ROS packages and the SITL firmware inside the image
```

The repo is the whole workspace: `src/MagisV2` (firmware, SITL), `src/magis_gazebo`,
`src/magisros`, `src/magis_bringup` and `src/pluto_ros2_package` (a submodule; if you cloned
without `--recursive`, run `git submodule update --init`).

All commands below are run from `~/magis_ws`. `make help` lists them all.

## 3. Fly in simulation

**Terminal 1: start the simulation**

```bash
make sim 4                 # Gazebo window + 4 drones   (any number 1..10, default 1)
make sim 10 GUI=false      # 10 drones, no window (faster)
```

Each drone runs its own copy of the firmware. They spawn on a grid around the
centre of an 8 × 8 m "mocap arena" (red axis = +X, green = +Y, 1 m grid).

**Terminal 2: a ROS 2 shell**

```bash
make dev
```

This opens a shell inside the container with everything sourced. Try:

```bash
ros2 topic list                                   # all drones' topics
ros2 topic echo /drone1/magisros/state            # connected / armed / mode / battery
ros2 topic echo /drone1/odom                      # position in the world frame

ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"
ros2 topic pub -r 20 /drone1/magisros/setpoint_velocity/cmd_vel_unstamped geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
#   (Ctrl-C stops it: the drone holds its height and levels off, coasting to a stop;
#    publish "{linear: {x: 0.0}}" to brake actively)
ros2 service call /drone1/magisros/cmd/land magisros_msgs/srv/CommandTOL "{}"
```

**Run the example**: all drones fly a 1 m square, then land.

```bash
ros2 run magis_bringup example_square.py --count 4
```

Its source, [`scripts/example_square.py`](scripts/example_square.py), is short and
commented: copy it to start your own controller.

**Stop**: Ctrl-C in terminal 1, or `make stop` (stops every magis container).

## 4. The ROS interface (the same for sim and real drones)

Drone *K* (1..N) lives in the namespace `/droneK`.

| What | Topic / service | Type |
|---|---|---|
| Position, velocity (world frame) | `/droneK/odom` | `nav_msgs/Odometry` |
| Pose only | `/droneK/pose` | `geometry_msgs/PoseStamped` |
| TF | `world` → `droneK/base_link` | |
| Status (connected, armed, mode, battery) | `/droneK/magisros/state` | `magisros_msgs/State` |
| Take off / land | `/droneK/magisros/cmd/takeoff`, `cmd/land` | `magisros_msgs/srv/CommandTOL` |
| Arm / disarm | `/droneK/magisros/cmd/arming` | `magisros_msgs/srv/CommandBool` |
| Flight mode | `/droneK/magisros/set_mode` | `magisros_msgs/srv/SetMode` |
| **Velocity command** | `/droneK/magisros/setpoint_velocity/cmd_vel_unstamped` | `geometry_msgs/Twist` |
| Velocity command with frame | `/droneK/magisros/setpoint_velocity/cmd_vel` | `geometry_msgs/TwistStamped` |
| IMU, magnetometer | `/droneK/magisros/imu/data`, `imu/mag` | `sensor_msgs/Imu`, `MagneticField` |
| Altitude, battery | `/droneK/magisros/altitude`, `battery` | |
| Raw sticks | `/droneK/magisros/rc/override` (in), `rc/in` (out) | |
| Old Pluto teleop messages | `/droneK/drone_command` | `custom_msgs/PlutoMsg` |

**Frames and units**:
- `world` is ENU: x and y on the floor, z up, in metres. Its origin is the centre of the arena
  in sim, and your mocap origin on real drones.
- `base_link` is FLU: x forward, y left, z up.
- `/droneK/odom` velocities are in the **world** frame.
- Velocity commands are in m/s. They're in the world frame, or the body frame if
  `TwistStamped` has `frame_id: base_link`. `linear.z` = climb rate, `angular.z` = yaw rate (rad/s).
- Send velocity commands at 10 Hz or faster. If nothing arrives for 0.5 s, the sticks go
  neutral: the drone holds its height and levels off but **coasts** (no position hold).
  To stop at a point, keep sending velocity toward it, as `example_square.py` does.

`~/.magis/sitl/swarm.yaml` lists every simulated drone's spawn position and ports.

## 5. Fly real drones

Real Plutos speak MSP over WiFi (TCP port 23) or USB. `magisros` is the same node in
sim and on hardware, and `magis_mocap` turns your motion-capture data into the same
`/droneK/odom`.

```bash
make real                                                   # one Pluto, joined to its own WiFi (192.168.4.1)
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 # several Plutos on one router
make real FCU=serial:///dev/ttyUSB0:115200 MOCAP=false      # USB cable, no mocap
```

- Drone *K* is the *K*-th address in `FCU` (up to 10).
- For more than one Pluto, put them in WiFi **station mode** on one router so each gets
  its own IP.
- **Mocap**: publish each drone's pose as `geometry_msgs/PoseStamped` on
  `/vrpn_mocap/droneK/pose` (the default for `vrpn_mocap`; other topics:
  `ARGS="mocap_topic:=/your/{name}/pose"`). Define each rigid body with x forward, y left,
  z up, its origin at the drone's centre, and a z-up mocap world.
- Without mocap, everything works except horizontal velocity commands (they need `/droneK/odom`).

Then run your node, or `example_square.py`, exactly as in simulation.

**Safety**: test in sim first. Fly in a netted area with props guarded. Keep a way to
land (`cmd/land`) or disarm (`cmd/arming` false) ready.

## 6. Tests

With a simulation running (`make sim N` in another terminal):

```bash
make swarm-test 4          # all drones take off to 1 m, hover, land; prints SWARM PASS/FAIL
make odom-check 4 ARGS=--fly
                           # checks /droneK/odom (frames, rate, TF, spawn positions), then flies
                           # one drone 0.9 m along +X while the others must hold; ODOM PASS/FAIL
make preview               # render the drone model to ~/.magis/sitl/preview/{iso,top,side}.jpg
make sitl-test             # firmware-only flight test, no Docker or Gazebo
```

Measured on an RTX 3050 laptop, headless, a fresh simulation per count:

<!-- SWEEP_TABLE -->

## 7. All commands

| Command | Does |
|---|---|
| `make sim [N] [GUI=false] [WORLD=mocap_arena\|magis_empty]` | simulation with N = 1..10 drones |
| `make dev` | ROS 2 shell (open as many as you like); `cb` rebuilds your workspace |
| `make run CMD="..."` | run one command in the container |
| `make real [FCU=...] [MOCAP=false]` | real drones |
| `make swarm-test [N]`, `make odom-check [N] [ARGS=--fly]`, `make preview` | tests |
| `make stop` | stop all magis containers |
| `make docker`, `make build`, `make clean-ws` | image, build, clean build |
| `make fw [BOARD=PRIMUS_X2_v1]`, `make flash`, `make st-flash` | build and flash the real firmware |
| `make sitl`, `make sitl-test`, `make sim-lite [N]` | firmware simulation on the host, no Docker |

Variables: `ROS_DOMAIN_ID` (default 0), `GPU=0|1`, `GUI=true|false`, `WORLD`, `MAX_DRONES` (10).

## 8. Your own ROS packages

Put them in `~/magis_ws/src/`, then build them in a `make dev` shell with `cb`, or add
their folder to `COLCON_PATHS` in the Makefile so `make build` includes them. Code
written against the interface in section 4 runs unchanged on real drones.

## 9. Troubleshooting

| Problem | Fix |
|---|---|
| `image magis-sim:foxy missing` | `make docker` |
| `drone count must be 1..10` | use a number from 1 to 10: `make sim 4` |
| No Gazebo window / `cannot open display` | run from the desktop session; `xhost +local:` |
| Slow or black window, GL errors | `GPU=0 make sim 4`, or install `nvidia-container-toolkit` |
| `port ... already in use` | an old sim is still running: `make stop` |
| Drones behave strangely, or move without commands | another ROS 2 system on the same network and domain is publishing to `/droneK/...`. Isolate yours: `ROS_DOMAIN_ID=21 make sim 4` and `ROS_DOMAIN_ID=21 make dev` |
| `ros2 topic list` in `make dev` shows no drones | same `ROS_DOMAIN_ID` in both terminals? sim fully started? |
| A drone won't arm | `ros2 topic echo /droneK/magisros/state`; delete `~/.magis/sitl/I<K-1>/` to reset its saved settings |
| Velocity commands only move up/down | no `/droneK/odom` (on real drones: check the mocap topic) |

## 10. How it fits together

In-depth docs:
- **[docs/DESIGN.md](docs/DESIGN.md)**: components, processes and ports, data flow (commands,
  sensors, odometry), lockstep timing, SITL / plugin / magisros internals, how to extend.
- **[../magis_gazebo/docs/PHYSICS.md](../magis_gazebo/docs/PHYSICS.md)**: the plugin's physics:
  rotor thrust and yaw torque, motor lag, drag, frames, accelerometer and sensor maths,
  parameters, fitting to a real drone.

| Repo | Like (ArduPilot) | Role |
|---|---|---|
| `MagisV2` (`TARGET=SITL`) | ArduPilot SITL | the flight firmware, built for your PC as well as the drone |
| `magis_gazebo` | `ardupilot_gazebo` | Gazebo plugin (motors, sensors, lockstep), Pluto model, worlds |
| `magisros` | MAVROS | ROS 2 ⇄ MSP bridge (`magisros`) and the odometry bridge (`magis_mocap`) |
| `magis_bringup` (this repo) | `ardupilot_gz` | launch files, Docker image, Makefile, tests, example |
| `pluto_ros2_package` | | existing Pluto teleop, works through magisros |

Per drone *K* (instance *K−1*): firmware MSP on `tcp://127.0.0.1:5761+10(K−1)`, physics on
UDP `9002+10(K−1)`, saved settings in `~/.magis/sitl/I<K−1>/`.

Notes:
- The containers use host networking and run as your user. ROS discovery works between `make sim`, `make dev` and `make real`.
- The simulated drone hovers at mid-stick (about 1500 µs) on purpose. MagisV2's altitude hold
  assumes it, so a real Pluto that hovers well above mid-stick (heavy payload, weak battery) will sag
  after each stick release.
- Model values (60 g, 130 mm wheelbase, thrust, inertia) live in `config/airframe_x2.yaml`
  and `magis_gazebo/models/magis_x2/model.sdf.xacro`. Measure your drone and update them.
