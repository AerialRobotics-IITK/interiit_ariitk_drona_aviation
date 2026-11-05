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

## 3. Repository structure

```
magis_ws/                          the repo = a colcon workspace
├── Makefile -> src/magis_bringup/Makefile     every command: make sim, make dev, make real, ...
├── README.md                      short overview
└── src/
    ├── magis_bringup/             launch, Docker, Makefile, tests, examples   ← start here
    │   ├── README.md              this guide
    │   ├── docs/DESIGN.md         system design and data flow
    │   ├── launch/
    │   │   ├── sim.launch.py      Gazebo + N × (SITL + magisros) + magis_mocap
    │   │   └── real.launch.py     N × magisros on real drones + magis_mocap
    │   ├── scripts/
    │   │   ├── example_square.py  example controller: fly a square
    │   │   ├── swarm_takeoff.py   test: take off, hover, land   (make swarm-test)
    │   │   └── odom_check.py      test: odometry and frames     (make odom-check)
    │   ├── config/airframe_x2.yaml    mass, thrust used by sim.launch.py
    │   ├── docker/                Dockerfile (ROS 2 Foxy + Gazebo 11), entrypoint
    │   └── Makefile
    ├── magis_gazebo/              Gazebo side
    │   ├── src/MagisPlugin.cc     the plugin: motors → forces, state → SITL
    │   ├── include/magis_gazebo/MagisPlugin.hh
    │   ├── models/magis_x2/       Pluto 1.2 model (model.sdf.xacro, meshes/)
    │   ├── worlds/                mocap_arena, magis_empty, model_preview
    │   ├── scripts/preview_model.sh   make preview
    │   └── docs/PHYSICS.md        the physics and sensor maths
    ├── magisros/
    │   ├── magisros/              ROS 2 ⇄ MSP bridge (Python package)
    │   │   ├── magisros/node.py, fcu.py, msp.py, rc.py, mocap.py
    │   │   ├── magisros/plugins/  sys_status, imu, altitude, battery, rc_io, command,
    │   │   │                      setpoint_velocity, pluto_compat
    │   │   └── launch/magisros.launch.py   one drone
    │   └── magisros_msgs/         State, RCIn, OverrideRCIn, Altitude; CommandBool, CommandTOL, SetMode
    ├── MagisV2/                   the flight firmware (branch feature/sitl)
    │   ├── src/main/              firmware source (same code for the drone and SITL)
    │   │   ├── sitl/              SITL main loop, JSON physics link, config seeding
    │   │   └── drivers/sitl/      emulated MCU memory, clock, sensors, serial, flash, motors
    │   ├── tools/                 sim_magis.py, json_physics.py, msp_rc.py, sitl_flight_test.py
    │   ├── docs/development/SITL-Plan.md   SITL design notes and findings
    │   └── Makefile               make TARGET=PRIMUS_X2_v1 (drone) / TARGET=SITL (PC)
    └── pluto_ros2_package/        existing Pluto teleop (git submodule)
```

Created when you run things (not in git):

| Path | What |
|---|---|
| `build/`, `install/`, `log/` | colcon build output (`make build`; `make clean-ws` removes them) |
| `src/MagisV2/Build/foxy/SITL/magis_sitl` | the SITL firmware built for the container |
| `src/MagisV2/Build/PRIMUS_X2_v1/*.hex` | firmware for the real drone (`make fw`) |
| `~/.magis/sitl/I<n>/` | per-drone saved settings (`eeprom.bin`) and the rendered model |
| `~/.magis/sitl/swarm.yaml` | spawn positions and ports of the running simulation |

## 4. Fly in simulation

**Terminal 1: start the simulation**

```bash
make sim 4                 # Gazebo window + 4 drones   (any number 1..10, default 1)
make sim 10 GUI=false      # 10 drones, no window (faster)
```

Each drone runs its own copy of the firmware. They spawn on a grid around the
centre of an 8 × 8 m "mocap arena" (red axis = +X, green = +Y, 1 m grid).

### With or without the Gazebo window

| | With the window (GUI) | Without (headless) |
|---|---|---|
| Command | `make sim 4` (same as `GUI=true`) | `make sim 4 GUI=false` |
| You get | the 3D view: watch, follow and inspect drones | no window, same simulation and ROS topics |
| Needs | a desktop session (X11); a GPU helps a lot | nothing extra, works over SSH too |
| Use it for | watching flights, demos, debugging behaviour | tests, many drones, CI, remote machines |

The physics, firmware and ROS topics are identical either way. The window only *shows*
the world (`gzclient`); the simulation itself is `gzserver`.

**With the window.** In the Gazebo window:
- drag with the left mouse button to rotate, right to pan, and scroll to zoom;
- double-click a drone to zoom to it;
- right-click a drone → **Follow** to keep it in view;
- the bottom bar shows sim time and the **real-time factor** (1.00 = running at real speed).

Front props are red, rear props blue, and the red axis on the floor is +X (world).
The props spin with the motor commands: still when disarmed, slow at idle, faster with
throttle (the spin is slowed down for the screen). Closing
the window does **not** stop the simulation; Ctrl-C in the terminal (or `make stop`) does.

**Headless.** Watch and check the drones through ROS instead:
```bash
ros2 topic echo /drone1/odom            # in make dev: position and velocity
make swarm-test 4                                             # PASS/FAIL report
```
You can open the window on a running headless simulation from another terminal:
```bash
make run CMD="gzclient"
```

**No NVIDIA GPU, or a black or very slow window**: `make sim 4 GPU=0` uses software or
integrated graphics. For more than about 6 drones on a slow machine, use `GUI=false`.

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

## 5. Command a drone from the terminal

Run these in a `make dev` shell while `make sim N` runs (or `make real`). Replace
`drone1` with the drone you want. Every command below was tested against the simulation.

### Status

```bash
ros2 topic echo /drone1/magisros/state       # connected, armed, ok_to_arm, mode, ... (Ctrl-C to stop)
ros2 topic echo /drone1/odom                 # position and velocity in the world frame
ros2 topic echo /drone1/magisros/altitude    # the flight controller's own altitude estimate
```

Wait for `connected: true` and `ok_to_arm: true` before arming.

### Arm, take off, land, disarm

```bash
# take off: arms the drone, climbs to 1.0 m above the ground, then holds altitude
ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"

# land: descends, touches down and disarms by itself
ros2 service call /drone1/magisros/cmd/land magisros_msgs/srv/CommandTOL "{}"

# arm / disarm only (motors idle; takeoff above already arms)
ros2 service call /drone1/magisros/cmd/arming magisros_msgs/srv/CommandBool "{value: true}"
ros2 service call /drone1/magisros/cmd/arming magisros_msgs/srv/CommandBool "{value: false}"
```

Disarming stops the motors immediately: in the air the drone falls. Use `cmd/land` to come down.

### Move: velocity commands (recommended)

Publish continuously (`-r 20` = 20 times a second). When you press Ctrl-C the drone keeps its
height and coasts to a stop; publish `"{}"` (all zeros) to brake. Units: m/s and rad/s.

```bash
T=/drone1/magisros/setpoint_velocity/cmd_vel_unstamped
M=geometry_msgs/msg/Twist

ros2 topic pub -r 20 $T $M "{linear: {x: 0.3}}"     # +X (world): towards the red arena axis
ros2 topic pub -r 20 $T $M "{linear: {x: -0.3}}"    # -X
ros2 topic pub -r 20 $T $M "{linear: {y: 0.3}}"     # +Y (world, left of +X): green axis
ros2 topic pub -r 20 $T $M "{linear: {y: -0.3}}"    # -Y
ros2 topic pub -r 20 $T $M "{linear: {z: 0.3}}"     # climb 0.3 m/s
ros2 topic pub -r 20 $T $M "{linear: {z: -0.3}}"    # descend
ros2 topic pub -r 20 $T $M "{angular: {z: 0.5}}"    # yaw left (counter-clockwise seen from above)
ros2 topic pub -r 20 $T $M "{angular: {z: -0.5}}"   # yaw right (clockwise)
ros2 topic pub -r 20 $T $M "{linear: {x: 0.3, y: 0.2}, angular: {z: 0.3}}"   # combined
ros2 topic pub -r 20 $T $M "{}"                     # stop / brake
```

Relative to the drone's nose instead of the world (body frame `base_link`: x forward, y left):

```bash
ros2 topic pub -r 20 /drone1/magisros/setpoint_velocity/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.3}}}"      # fly forward, wherever the nose points
```

Measured in simulation: 0.3 m/s for 4 s moves about 1.0 m; 0.5 rad/s for 4 s turns about 112°.
Horizontal velocity needs `/drone1/odom` (Gazebo in sim, mocap on real drones). Without it,
only climb/descend and yaw work.

### Move: raw sticks (roll, pitch, yaw, throttle)

This is what a radio transmitter does. Channels are `[roll, pitch, throttle, yaw]` in
microseconds: 1500 = centre, range 1000–2000, and `0` = leave that channel at its default.
Publish continuously; after 0.5 s without messages the sticks centre again.

```bash
R=/drone1/magisros/rc/override
O=magisros_msgs/msg/OverrideRCIn

ros2 topic pub -r 20 $R $O "{channels: [1500, 1560, 0, 1500]}"   # pitch forward  (nose down)
ros2 topic pub -r 20 $R $O "{channels: [1500, 1440, 0, 1500]}"   # pitch back
ros2 topic pub -r 20 $R $O "{channels: [1560, 1500, 0, 1500]}"   # roll right
ros2 topic pub -r 20 $R $O "{channels: [1440, 1500, 0, 1500]}"   # roll left
ros2 topic pub -r 20 $R $O "{channels: [1500, 1500, 0, 1600]}"   # yaw right (clockwise)
ros2 topic pub -r 20 $R $O "{channels: [1500, 1500, 0, 1400]}"   # yaw left
ros2 topic pub -r 20 $R $O "{channels: [0, 0, 1600, 0]}"         # climb (alt-hold mode)
ros2 topic pub -r 20 $R $O "{channels: [0, 0, 1400, 0]}"         # descend
```

Roll, pitch and yaw are **relative to the drone's nose**, like a transmitter. Roll and pitch
command a tilt angle: about 14 µs per degree, so 1560 is about 4°. Yaw commands a turn rate.
In ALTHOLD (the default mode) the throttle stick is a climb rate:
`(throttle − 1500) / 4` cm/s, so 1600 climbs at 25 cm/s and 1500 holds altitude.

### Flight modes

```bash
ros2 service call /drone1/magisros/set_mode magisros_msgs/srv/SetMode "{mode: ALTHOLD}"   # default: altitude hold
ros2 service call /drone1/magisros/set_mode magisros_msgs/srv/SetMode "{mode: ANGLE}"     # manual throttle, disarmed only
ros2 service call /drone1/magisros/set_mode magisros_msgs/srv/SetMode "{mode: DEV_ON}"    # developer mode on (DEV_OFF: off)
```

In ANGLE mode the throttle comes only from `rc/override`. magisros refuses to switch to it
while armed, because cutting to manual throttle in flight drops the drone.

### Old Pluto teleop messages

`pluto_ros2_package` teleop (`/drone1/drone_command`, `custom_msgs/PlutoMsg`) still works. It
sends all 8 channels, with `rc_aux4: 1500` = armed, `rc_aux3: 1500` = alt hold, and
`command_type: 1` take off / `2` land. It has to be streamed continuously, as the teleop
does. If the stream stops for 0.5 s, magisros keeps its arm and mode switches and centres the
sticks, so the drone holds altitude instead of disarming. For typing commands by hand, use
the services and topics above.

## 6. Write your own controller (roll, pitch, yaw, throttle)

MagisV2 only takes **sticks**: roll, pitch, yaw and throttle, plus switches for arming and
modes. It has no position or velocity input. A position, velocity or trajectory controller
therefore runs in ROS: it reads where the drone is, decides on sticks, and publishes them.

```
 your setpoint ─► [ your controller ] ── /droneK/magisros/rc/override ──► magisros ──MSP──► MagisV2
                        ▲                 [roll, pitch, throttle, yaw] µs          (angle + alt-hold loops)
                        └──────── /droneK/odom (position, velocity, attitude) ◄── Gazebo / mocap
```

### What each stick does (alt-hold mode, the default)

Measured in the simulation (true values from Gazebo) with the real firmware:

| Stick (µs from 1500) | Firmware does | Measured |
|---|---|---|
| **roll** | tilt angle, + = right side down | ±20 → 1.3°, ±60 → 4.2°, ±100 → 7.2°, ±150 → 12.4°, ±200 → 17.6°, ≥ ±300 → 22° (limit) |
| **pitch** | tilt angle, + = nose down (flies forward) | same as roll |
| **yaw** | turn rate, + = **clockwise** seen from above | linear: ±100 → 0.27 rad/s, ±200 → 0.53, ±400 → 1.07 rad/s |
| **throttle** | climb rate (alt hold), + = up; 1500 = hold altitude | ±40 µs deadband; ±100 → 0.22 m/s, ±200 → 0.45 m/s |

Rules of thumb for a controller:
- **tilt** ≈ 14 µs per degree (linear up to about 12°);
- **yaw rate** ≈ 375 µs per rad/s;
- **climb** ≈ 430 µs per m/s, beyond the ±40 µs deadband.

Roll and pitch are **relative to the drone's nose**. ENU yaw rate is counter-clockwise
positive, so `yaw_stick = 1500 − 375 · ω_z`.

The map comes from the simulation. Check it on your real Pluto before trusting the gains
(issue #4); `make sim 1` plus a short script like
`magis_bringup/scripts/example_stick_controller.py` is a good starting point.

### Topics to use

| | Topic | Notes |
|---|---|---|
| **output** | `/droneK/magisros/rc/override` (`magisros_msgs/OverrideRCIn`) | `channels: [roll, pitch, throttle, yaw]`, µs, 1000–2000. Publish at **20–50 Hz**: after 0.5 s without a message the sticks centre (hold altitude, level). `0` in a channel = leave it at its default. |
| feedback | `/droneK/odom` (`nav_msgs/Odometry`) | position, velocity (world ENU) and attitude: everything a position/velocity loop needs |
| feedback | `/droneK/magisros/imu/data` (`sensor_msgs/Imu`) | the flight controller's own attitude estimate and rates |
| feedback | `/droneK/magisros/altitude` | the flight controller's altitude estimate (barometer + accelerometer) |
| status | `/droneK/magisros/state` | `armed`, `connected`: stop sending when not armed |
| arm, take off, land | `/droneK/magisros/cmd/takeoff`, `cmd/land`, `cmd/arming` | use these rather than sticks for arming and landing |

### How a controller fits in

1. **Take off with magisros** (`cmd/takeoff`), then start sending sticks. The takeoff climb
   is itself a stick source, and while both send, the newest wins every cycle and they fight.
2. **Stream sticks** while you're in control. Stop sending, and the drone holds its
   altitude and levels off, but drifts with any speed it still has.
3. **Land with `cmd/land`.** The firmware's LAND works even while your sticks are still
   arriving. Stop or reset your controller when `state.armed` turns false.

magisros picks the **newest** stick source among `rc/override`, its own
`setpoint_velocity` (only active while something publishes to its `cmd_vel`) and the
takeoff climb. To run with no built-in velocity controller at all:

```bash
make sim 4 PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat     # sim
make real FCU=... PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat  # real drones
```

### The usual cascade

```
position error ──P──► velocity setpoint ──PI──► acceleration (world) ──rotate by yaw──► (forward, left)
   ─► tilt = atan(a / g) ──► pitch = 1500 + 14·pitch°   roll = 1500 + 14·roll°   (roll° = −atan(a_left / g))
yaw error ──P──► turn rate ──► yaw = 1500 − 375·ω
height error ──P──► climb rate ──► throttle = 1500 ± max(50, 430·|v_z|)   (1500 when |v_z| is tiny)
```

Clamp tilt to about 12° so you stay in the linear part of the map. Keep yaw rate at or
below 1 rad/s.

### Ready-made example

`example_stick_controller.py` implements exactly this. It accepts a **position setpoint**
or a **velocity command** and outputs only sticks:

```bash
# terminal 1
make sim 1 PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat
# terminal 2 (make dev)
ros2 run magis_bringup example_stick_controller.py --drone drone1 &
ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"

# go to x 1.0, y 0.5, z 1.3 m facing +Y (yaw 90°: orientation z = sin(45°), w = cos(45°))
ros2 topic pub -t 3 -r 2 /drone1/ctrl/setpoint geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 1.0, y: 0.5, z: 1.3}, orientation: {z: 0.7071, w: 0.7071}}}"

# fly a velocity (world frame); when it stops, the controller holds the drone where it is
ros2 topic pub -r 20 /drone1/ctrl/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"

ros2 service call /drone1/magisros/cmd/land magisros_msgs/srv/CommandTOL "{}"
```

Tested in simulation with magisros's own velocity controller switched off:
- the setpoint was reached in about 5 s, within 2 cm and 0.1° (6 cm overshoot);
- the velocity command moved the drone 0.6 m and then held it;
- the drone returned home to (0.00, 0.00, 1.00);
- landing worked with the controller still running.

The core of it, to start your own:

```python
from magisros_msgs.msg import OverrideRCIn
from nav_msgs.msg import Odometry

rc = node.create_publisher(OverrideRCIn, "/drone1/magisros/rc/override", 10)

def send(roll_deg, pitch_deg, yaw_rate, climb):      # degrees, degrees, rad/s (CCW +), m/s
    thr = 1500 if abs(climb) < 0.03 else 1500 + math.copysign(max(50, 430 * abs(climb)), climb)
    msg = OverrideRCIn()
    msg.channels = [int(1500 + 14 * roll_deg), int(1500 + 14 * pitch_deg), int(thr), int(1500 - 375 * yaw_rate)]
    rc.publish(msg)                                   # call at 20-50 Hz from a timer
```

For a swarm, run one controller per drone (`--drone drone2`, ...). Each one reads its own
`/droneK/odom` and writes its own `/droneK/magisros/rc/override`.

## 7. The ROS interface (the same for sim and real drones)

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

## 8. Fly real drones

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

## 9. Tests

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

| Drones | Real-time factor | `odom-check --fly` | `swarm-test` (1 m hover) |
|---|---|---|---|
| 1 | 1.00 | PASS (0 failed checks) | PASS, within ±0.12 m |
| 2 | 1.00 | PASS | PASS, ±0.14 m |
| 3 | 1.00 | PASS | PASS, ±0.16 m |
| 4 | 1.00 | PASS | PASS, ±0.14 m |
| 5 | 1.00 | PASS | PASS, ±0.16 m |
| 6 | 1.00 | PASS | PASS, ±0.14 m |
| 7 | 0.99 | PASS | PASS, ±0.14 m |
| 8 | 1.00 | PASS | PASS, ±0.15 m |
| 9 | 0.99 | PASS | PASS, ±0.16 m |
| 10 | 1.00 | PASS | PASS, ±0.18 m |

All rows use the staggered drone spawning (issue #1, fixed): every drone spawned in every run.

**With the window (GUI)**, 4 drones, `example_square.py`: real-time factor 1.00, 56–63 FPS,
all 4 drones flew the square and landed.

## 10. All commands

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

Variables: `ROS_DOMAIN_ID` (default 0), `GPU=0|1`, `GUI=true|false`, `WORLD`, `MAX_DRONES` (10),
`PLUGINS` (magisros plugins, comma separated; empty = all).

## 11. Your own ROS packages

Put them in `~/magis_ws/src/`, then build them in a `make dev` shell with `cb`, or add
their folder to `COLCON_PATHS` in the Makefile so `make build` includes them. Code
written against the interface in section 7 runs unchanged on real drones.

## 12. Troubleshooting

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

## 13. How it fits together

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
