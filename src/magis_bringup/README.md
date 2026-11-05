# Magis: simulate and fly Pluto / MagisV2 drone swarms with ROS 2

Simulate Pluto drones in Gazebo running the **real MagisV2 flight firmware** (software in
the loop), and fly them from **ROS 2** with roll, pitch, yaw and throttle (`drone_command`).
Real Plutos expose **the same ROS topics** as the simulated ones, so your code keeps working
on hardware. This repo gives you the building blocks for each drone (model, firmware, ROS
bridge, odometry): `make sim N` starts 1 to 10 of them, or your own swarm manager starts
them itself (section 4).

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
git clone git@github.com:AerialRobotics-IITK/interiit_ariitk_drona_aviation.git ~/magis_ws     # or rubikscube05/magis_ws
cd ~/magis_ws
make docker      # build the image magis-sim:foxy (10-15 min the first time)
make build       # build the ROS packages and the SITL firmware inside the image
```

The repo is the whole workspace: `src/MagisV2` (firmware, SITL), `src/magis_gazebo`,
`src/magisros`, `src/magis_bringup` and `src/pluto_ros2_package`, all in this one repo.

All commands below are run from `~/magis_ws`. `make help` lists them all.

## 3. Repository structure

```
magis_ws/                          the repo = a colcon workspace
├── Makefile -> src/magis_bringup/Makefile     make sim, make real, make dev, make docker, make fw, ...
├── README.md                      short overview
└── src/
    ├── magis_bringup/             make sim, Docker image, Makefile, docs   ← start here
    │   ├── README.md              this guide
    │   ├── docs/DESIGN.md         system design and data flow
    │   ├── launch/sim.launch.py   make sim: Gazebo + N × (SITL + magisros) + magis_mocap
    │   ├── launch/real.launch.py  make real: N × magisros on real Plutos + magis_mocap
    │   ├── docker/                Dockerfile (ROS 2 Foxy + Gazebo 11), entrypoint
    │   └── Makefile
    ├── magis_gazebo/              Gazebo side
    │   ├── src/MagisPlugin.cc     the plugin: motors → forces, state → SITL
    │   ├── include/magis_gazebo/MagisPlugin.hh
    │   ├── models/README.md       how to make or change a model
    │   ├── models/magis_x2/       Pluto 1.2 model (model.sdf.xacro, meshes/,
    │   │                          hardware.yaml = airframe + drift profile to edit)
    │   ├── worlds/                mocap_arena, magis_empty, model_preview
    │   ├── scripts/render_model.py    one drone's SDF from a model + hardware profile
    │   ├── scripts/preview_model.sh   make preview
    │   └── docs/PHYSICS.md        the physics and sensor maths
    ├── magisros/
    │   ├── magisros/              ROS 2 ⇄ MSP bridge (Python package)
    │   │   ├── magisros/node.py, fcu.py, msp.py, rc.py, mocap.py
    │   │   ├── magisros/plugins/  sys_status, imu, altitude, battery, rc_io, command,
    │   │   │                      pluto_compat (drone_command, plutonode style)
    │   │   └── launch/magisros.launch.py   one drone
    │   └── magisros_msgs/         State, RCIn, OverrideRCIn, Altitude; CommandBool, CommandTOL, SetMode
    ├── MagisV2/                   the flight firmware (branch feature/sitl)
    │   ├── src/main/              firmware source (same code for the drone and SITL)
    │   │   ├── sitl/              SITL main loop, JSON physics link, config seeding
    │   │   └── drivers/sitl/      emulated MCU memory, clock, sensors, serial, flash, motors
    │   ├── tools/                 sim_magis.py, json_physics.py, msp_rc.py, sitl_flight_test.py
    │   ├── docs/development/SITL-Plan.md   SITL design notes and findings
    │   └── Makefile               make TARGET=PRIMUS_X2_v1 (drone) / TARGET=SITL (PC)
    └── pluto_ros2_package/        Pluto teleop and messages (custom_msgs, plutodrone, plutoserver)
```

Created when you run things (not in git):

| Path | What |
|---|---|
| `build/`, `install/`, `log/` | colcon build output (`make build`; `make clean-ws` removes them) |
| `src/MagisV2/Build/foxy/SITL/magis_sitl` | the SITL firmware built for the container |
| `src/MagisV2/Build/PRIMUS_X2_v1/*.hex` | firmware for the real drone (`make fw`) |
| `~/.magis/sitl/I<n>/` | per-drone SITL settings (`eeprom.bin`) and rendered model (`make sim`) |
| `~/.magis/sitl/swarm.yaml` | `make sim`: each drone's spawn position, ports, airframe and drift values |

## 4. Run a simulation

### `make sim`

```bash
make sim 4                 # Gazebo window + 4 drones   (any number 1..10, default 1)
make sim 10 GUI=false      # 10 drones, no window
make sim 4 DRIFT=0         # ideal drones that hover exactly in place (default: they drift, see below)
make sim 4 HW=src/my_pluto.yaml   MODEL=my_quad   WORLD=magis_empty
```

Each drone runs its own copy of the firmware. They spawn on a grid around the centre of the
8 × 8 m "mocap arena" (red axis = +X, green = +Y, 1 m grid), drone *K* in `/droneK`.
`~/.magis/sitl/swarm.yaml` lists every drone's spawn position, ports and drift values.
Stop with Ctrl-C or `make stop`. Then, in another terminal, `make dev` and fly (sections 5–6).

### The pieces (for your own swarm manager)

`make sim` starts these processes; your own swarm manager can start them itself instead.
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
| odometry (once, all drones) | `ros2 run magisros magis_mocap --ros-args -p count:=N -p source:=gazebo -p use_sim_time:=true` | `/droneK/odom`, TF |

Worlds are in `$(ros2 pkg prefix magis_gazebo)/share/magis_gazebo/worlds/`: `mocap_arena.world`
(8 × 8 m, origin at the centre, red = +X, green = +Y, 1 m grid) and `magis_empty.world`.
`$MAGIS_SITL_BIN` is set in every container (the SITL that `make build` built).

The same thing without `make sim`, for N drones, tested with 2 (`make dev`, then save as a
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
ros2 run magisros magis_mocap --ros-args -p count:=$N -p source:=gazebo -p use_sim_time:=true &
wait
```

Then, in another `make dev` shell:

```bash
ros2 topic echo /drone1/magisros/state            # wait for connected: true, ok_to_arm: true
ros2 topic echo /drone1/odom                      # position in the world frame
ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"
ros2 service call /drone1/magisros/cmd/land magisros_msgs/srv/CommandTOL "{}"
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

`make sim 4` opens the window; `make sim 4 GUI=false` runs headless (faster, works over SSH).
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
Your controller has to correct this, closing the loop on `/droneK/odom` (Gazebo truth in
sim, mocap on the real drone). magisros never feeds `/droneK/odom` into the firmware.

With `make sim`: `DRIFT=0` (ideal drones), `HW=my_pluto.yaml` (your profile), `MODEL=my_quad`.
For your own swarm manager, `render_model.py` decides each drone's errors:

```bash
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 -o drone1.sdf              # drift on (default profile)
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 --no-drift -o drone1.sdf   # ideal: hovers in place
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 --hardware src/my_pluto.yaml -o drone1.sdf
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
  command_type                              0 none, 1 take off, 2 land
  pluto_index                               which drone, on the global /drone_command (drone1 = 0)
  trim_roll, trim_pitch, is_auto_pilot_on   as in pluto_ros2_package
```

| Channel | Value | Effect |
|---|---|---|
| `rc_aux4` | **1500** / 1000 | **armed** / disarmed |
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

### Take off, move, land

Each command is complete: copy any single line into a `make dev` terminal. They keep
publishing (`-r 10`); press Ctrl-C before sending the next one. The drone keeps the last
values it received.

```bash
# take off: send while DISARMED (rc_aux4 1500). The firmware arms itself and climbs to ~1.2 m.
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500, command_type: 1}"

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
ros2 topic pub -r 10 /drone1/drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500, command_type: 2}"
```

Other drones: change `/drone1/` to `/drone2/` ... `/drone10/`. Or use the global topic with
`pluto_index` (0 = drone1, 1 = drone2, ...):

```bash
ros2 topic pub -r 10 /drone_command custom_msgs/msg/PlutoMsg "{rc_roll: 1500, rc_pitch: 1500, rc_yaw: 1500, rc_throttle: 1500, rc_aux1: 1800, rc_aux2: 1000, rc_aux3: 1500, rc_aux4: 1500, pluto_index: 1, command_type: 1}"   # drone2 take off
```

Notes:
- `command_type: 1` only works from **disarmed**. If the drone is already armed, the firmware
  ignores it.
- When the firmware disarms by itself (after LAND, failsafe, crash), magisros drops the held
  `rc_aux4` to 1000 so the drone can't re-arm. Send `aux4 1500` again to fly.
- The same works with magisros services instead of messages:
  `ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"`,
  `cmd/land`, `cmd/arming`, `set_mode` (ALTHOLD, ANGLE: disarmed only, DEV_ON/DEV_OFF).
- Raw sticks without the AUX channels: `/droneK/magisros/rc/override` (`magisros_msgs/OverrideRCIn`,
  `channels: [roll, pitch, throttle, yaw]`, `0` = default). This expires after 0.5 s; a newer
  `rc/override` takes the sticks from a held `drone_command` and keeps its AUX switches.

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
| Space | arm / disarm | q | take off |
| e | land | w / s | up / down |
| ↑ / ↓ | forward / back | ← / → | left / right |
| a / d | yaw left / right | r | centre all sticks |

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

rclpy.init()
node = rclpy.create_node("my_controller")
cmd = node.create_publisher(PlutoMsg, "/drone1/drone_command", 10)
odom = {}
node.create_subscription(Odometry, "/drone1/odom", lambda m: odom.update(msg=m), 10)

def sticks(roll_deg=0.0, pitch_deg=0.0, yaw_rate=0.0, climb=0.0, command_type=0):
    m = PlutoMsg()
    m.rc_roll = int(1500 + 14 * roll_deg)
    m.rc_pitch = int(1500 + 14 * pitch_deg)
    m.rc_yaw = int(1500 - 375 * yaw_rate)                      # rad/s, counter-clockwise +
    m.rc_throttle = 1500 if abs(climb) < 0.03 else int(1500 + math.copysign(max(50, 430 * abs(climb)), climb))
    m.rc_aux1, m.rc_aux2, m.rc_aux3, m.rc_aux4 = 1800, 1000, 1500, 1500
    m.command_type = command_type
    return m

def step():                                    # your control law here, 50 Hz
    if "msg" in odom:
        cmd.publish(sticks(pitch_deg=2.0))     # e.g. lean forward 2 degrees

node.create_timer(0.02, step)
cmd.publish(sticks(command_type=1))            # take off (from disarmed)
rclpy.spin(node)
```

One controller per drone: drone K reads `/droneK/odom` and writes `/droneK/drone_command`.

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
| **Sticks + switches** | `/droneK/drone_command`, or `/drone_command` with `pluto_index` K−1 | `custom_msgs/PlutoMsg` |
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
on hardware, and `magis_mocap` turns your motion-capture data into the same `/droneK/odom`.

```bash
make real                                                   # one Pluto, joined to its own WiFi (192.168.4.1)
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 # several Plutos on one router
make real FCU=serial:///dev/ttyUSB0:115200 MOCAP=false      # USB cable, no mocap
```

Drone *K* is the *K*-th address in `FCU` (up to 10), in `/droneK`. `make real` starts one
magisros per drone plus `magis_mocap` reading `/vrpn_mocap/droneK/pose`
(`ARGS="mocap_topic:=/your/{name}/pose"` for another topic).

The same by hand, e.g. from your own swarm manager, in a `make dev` shell (host networking;
USB serial devices are passed in):

```bash
# one magisros per drone (drone K = your K-th Pluto)
ros2 run magisros magisros_node --ros-args -r __ns:=/drone1 -p fcu_url:=tcp://192.168.4.1:23      # Pluto in AP mode
ros2 run magisros magisros_node --ros-args -r __ns:=/drone2 -p fcu_url:=tcp://192.168.1.102:23    # station mode
ros2 run magisros magisros_node --ros-args -r __ns:=/drone3 -p fcu_url:=serial:///dev/ttyUSB0:115200

# odometry from mocap, for all of them
ros2 run magisros magis_mocap --ros-args -p count:=3 -p source:=pose -p input_topic:="/vrpn_mocap/{name}/pose"
```

- For more than one Pluto, put them in WiFi **station mode** on one router so each gets its own IP.
- **Mocap:** publish each drone's pose as `geometry_msgs/PoseStamped` on
  `/vrpn_mocap/droneK/pose` (the `vrpn_mocap` default; change `input_topic`). Define each
  rigid body with x forward, y left, z up, its origin at the drone's centre, and a z-up mocap world.
- Without mocap, everything works except what needs `/droneK/odom` (your position or velocity loops).
- For one Pluto with the Pluto teleop, `ros2 run magisros plutonode` is the drop-in for
  pluto_ros2_package's `plutonode`.

Then run your node or the Pluto teleop exactly as in simulation.

**Safety**: test in sim first. Fly in a netted area with props guarded. Keep a way to
land (`cmd/land`) or disarm (`cmd/arming` false) ready.

## 9. Tests

```bash
make sitl-test             # firmware + built-in physics: arm, climb, alt hold; no Docker or Gazebo
make preview [MODEL=...]   # render a drone model to ~/.magis/sitl/preview/{iso,top,side}.jpg
```

Before the swarm layer was taken out, the same pieces were validated with 1 to 10 drones per
simulation: real-time factor 0.99–1.00, and every drone took off, held 1 m and landed (see
the issue tracker, issue #1).

## 10. All commands

| Command | Does |
|---|---|
| `make sim [N] [GUI=false] [WORLD=...] [DRIFT=0] [HW=...] [MODEL=...]` | Gazebo + N = 1..10 drones |
| `make real [FCU=url1,url2,...] [MOCAP=false]` | real Plutos: magisros per drone + mocap odometry |
| `make dev` | ROS 2 shell (open as many as you like); `cb` rebuilds your workspace |
| `make run CMD="..."` | run one command in the container |
| `make stop` | stop all magis containers |
| `make docker`, `make build`, `make clean-ws` | image, build, clean build |
| `make preview [MODEL=magis_x2]` | render a model (visual check) |
| `make fw [BOARD=PRIMUS_X2_v1]`, `make flash`, `make st-flash` | build and flash the real firmware |
| `make sitl`, `make sitl-test`, `make sim-lite [N]` | firmware simulation on the host, no Docker |

Variables: `ROS_DOMAIN_ID` (default 0), `GPU=0|1`, `GUI=true|false`, `WORLD` (mocap_arena),
`DRIFT=0|1` (1), `HW` (hardware profile YAML), `MODEL` (magis_x2), `PLUGINS` (magisros plugins),
`FCU` (tcp://192.168.4.1:23), `MOCAP` (true), `MAX_DRONES` (10).

## 11. Your own ROS packages

Put them in `~/magis_ws/src/`, then build them in a `make dev` shell with `cb`, or add
their folder to `COLCON_PATHS` in the Makefile so `make build` includes them. Code
written against the interface in section 7 runs unchanged on real drones.

## 12. Troubleshooting

| Problem | Fix |
|---|---|
| `image magis-sim:foxy missing` | `make docker` |
| `drone count must be 1..10` | use a number from 1 to 10: `make sim 4` |
| `ros2 topic pub ...` fails with `ValueError: Empty module name` | the message type is empty: a shell variable like `$P` isn't set in this terminal. Write the type out: `custom_msgs/msg/PlutoMsg` |
| No Gazebo window / `cannot open display` | run from the desktop session; `xhost +local:` |
| Slow or black window, GL errors | `GPU=0 make sim 4` (or `GPU=0 make dev`), or install `nvidia-container-toolkit` |
| `port ... already in use` | an old SITL or Gazebo is still running: `make stop` |
| `spawn_entity.py`: "Service /spawn_entity unavailable" | Gazebo isn't up yet, or is busy spawning others: wait for `gzserver`, spawn one at a time or pass `-timeout 120` |
| Drones behave strangely, or move without commands | another ROS 2 system on the same network and domain is publishing to `/droneK/...`. Isolate yours: `ROS_DOMAIN_ID=21 make sim 4` and `ROS_DOMAIN_ID=21 make dev` |
| `ros2 topic list` in `make dev` shows no drones | same `ROS_DOMAIN_ID` in every terminal? sim fully started? |
| A drone won't arm | `ros2 topic echo /droneK/magisros/state`; delete `~/.magis/sitl/I<K-1>/` to reset its saved settings |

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
| `magis_bringup` (this repo) | `ardupilot_gz` | `make sim`, `make real` (launch files), Docker image, Makefile, user guide, design docs |
| `pluto_ros2_package` | | existing Pluto teleop, works through magisros |

Per drone *K* (instance *K−1*): firmware MSP on `tcp://127.0.0.1:5761+10(K−1)`, physics on
UDP `9002+10(K−1)`, saved settings in `~/.magis/sitl/I<K−1>/`.

Notes:
- The containers use host networking and run as your user. ROS discovery works between `make sim`, `make real`, all `make dev` shells and the host.
- The simulated drone hovers at mid-stick (about 1500 µs) on purpose. MagisV2's altitude hold
  assumes it, so a real Pluto that hovers well above mid-stick (heavy payload, weak battery) will sag
  after each stick release.
- Model values (mass, inertia, thrust, drag, sensor errors, wind) live in
  `magis_gazebo/models/magis_x2/hardware.yaml`. Measure your drone and update them (section 4).
