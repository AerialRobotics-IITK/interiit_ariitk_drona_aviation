# magis_bringup

Workspace tooling for simulating and flying MagisV2 / Pluto drones with ROS 2 Foxy
and Gazebo Classic 11, structured like the ArduPilot ecosystem:

| Repo | Like | Role |
|---|---|---|
| `MagisV2` (`TARGET=SITL`, `tools/`) | ArduPilot SITL, `sim_vehicle.py` | firmware, host SITL, test physics |
| `magis_gazebo` | `ardupilot_gazebo` | Gazebo plugin (ArduPilot JSON protocol), `magis_x2` model, worlds |
| `magisros` | MAVROS | ROS 2 ⇄ MSP: same node for the real Pluto and SITL |
| `magis_bringup` (this) | `ardupilot_gz` | launch files, Docker image, Makefile, swarm test |
| `pluto_ros2_package` | | existing Pluto teleop; works through magisros `pluto_compat` |

## Layout

```
~/magis_ws/
├── Makefile -> src/magis_bringup/Makefile
└── src/
    ├── MagisV2 -> ~/MagisV2          (firmware repo, branch feature/sitl)
    ├── magis_gazebo/
    ├── magisros/                     (magisros, magisros_msgs)
    ├── magis_bringup/
    └── pluto_ros2_package/
```

Fresh checkout (once the repos are published):

```bash
mkdir -p ~/magis_ws/src && cd ~/magis_ws
git clone <magis_bringup url> src/magis_bringup
vcs import src < src/magis_bringup/magis.repos
ln -s src/magis_bringup/Makefile Makefile
make docker && make build
```

## Commands

```bash
cd ~/magis_ws
make docker          # once: build image magis-sim:foxy (ROS 2 Foxy + Gazebo 11)
make build           # colcon build + SITL build for the container

make sim 4           # Gazebo + 4 drones (SITL + magisros each), mocap arena, GUI on
make sim 10 GUI=false WORLD=magis_empty
make dev             # in another terminal: Foxy shell, workspace sourced (cb = colcon build + source)
make swarm-test 4    # take off / hover / land all drones of a running sim (PASS/FAIL)
make odom-check 4 ARGS=--fly   # odom frames, rate, TF, spawn positions; fly one drone +X (PASS/FAIL)
make preview         # render the drone model to ~/.magis/sitl/preview/{iso,top,side}.jpg

make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23   # real Plutos: same ROS topics, mocap odom
make stop            # stop all magis containers

make fw              # hardware firmware .hex (host ARM toolchain), BOARD=PRIMUS_X2_v1
make flash           # flash over serial
make sitl-test       # host-only closed-loop SITL test (no Docker, no Gazebo)
make sim-lite 3      # host-only: 3 SITL + built-in physics, no Gazebo
make help
```

## Per-drone interface (drone *i* = 1..N)

| What | Where |
|---|---|
| state | `/droneI/magisros/state` (`magisros_msgs/State`) |
| IMU, mag | `/droneI/magisros/imu/data`, `/droneI/magisros/imu/mag` |
| altitude, battery | `/droneI/magisros/altitude`, `/droneI/magisros/battery` |
| RC in / override | `/droneI/magisros/rc/in`, `/droneI/magisros/rc/override` |
| velocity setpoint | `/droneI/magisros/setpoint_velocity/cmd_vel` (`TwistStamped`, ENU or `base_link`) |
| arm, takeoff, land, mode | `/droneI/magisros/cmd/arming`, `cmd/takeoff`, `cmd/land`, `set_mode` |
| Pluto teleop compatibility | `/droneI/drone_command` (`custom_msgs/PlutoMsg`) |
| **world-frame odometry (mocap style)** | `/droneI/odom` (`frame_id world`, `child droneI/base_link`, world-frame twist), `/droneI/pose`, TF `world -> droneI/base_link` |
| raw Gazebo ground truth | `/droneI/gz/odom` (sim only) |
| MSP (tools, Pluto app style) | `tcp://127.0.0.1:5761 + 10·(I−1)` |
| physics link | UDP `9002 + 10·(I−1)` |

Example, from `make dev`:

```bash
ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"
ros2 topic pub -r 20 /drone1/magisros/setpoint_velocity/cmd_vel_unstamped geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
ros2 service call /drone1/magisros/cmd/land magisros_msgs/srv/CommandTOL "{}"
```

## Sim and real drones: one interface

| | `make sim N` | `make real FCU=url1,url2,...` |
|---|---|---|
| flight controller | MagisV2 SITL, MSP on `tcp://127.0.0.1:5761+10(I-1)` | Pluto over WiFi (`tcp://<ip>:23`) or USB (`serial:///dev/ttyUSB0:115200`) |
| `/droneI/magisros/*` | magisros | magisros (same node) |
| `/droneI/odom`, `/droneI/pose`, TF | `magis_mocap source:=gazebo` | `magis_mocap source:=pose` from `/vrpn_mocap/droneI/pose` (`MOCAP=false` to skip) |

Drone *I* on hardware is the *I*-th URL in `FCU`. One Pluto in its own AP mode is
`tcp://192.168.4.1:23` (the default); for a swarm put the Plutos in station mode on one
router. Name the mocap rigid bodies `drone1`, `drone2`, ... (x forward, y left, z up).
`<run_dir>/swarm.yaml` (sim) lists each drone's spawn position (world frame) and ports.

## Measured

On an RTX 3050 laptop, headless:

| Drones | Real-time factor | Swarm test (takeoff 1 m, 15 s hover, land) |
|---|---|---|
| 4 | 1.00 | 4/4 PASS, held within ±0.15 m, all disarmed; odom-check --fly PASS |
| 10 | ~1.0 | 10/10 PASS, held within ±0.15 m, all disarmed; odom-check --fly PASS (0 failed checks) |

## Notes

- **ROS domain**: every `make` target uses `ROS_DOMAIN_ID` (default 0). Any other ROS 2
  system on the same domain and network sees and can command these drones: e.g. a node
  publishing `custom_msgs/PlutoMsg` on `/droneN/drone_command` takes full RC control
  through magisros `pluto_compat`. Run with `ROS_DOMAIN_ID=21 make sim 4` (and the same
  for `make dev` etc.) to isolate a session.

- Containers run with host networking and your UID; GUI via X11 and the NVIDIA GPU
  (`GPU=0` to disable). ROS discovery works across `make sim` and `make dev` containers.
- SITL state (eeprom) per instance: `~/.magis/sitl/I<n>/`. Delete it to reset a drone's config.
- The `magis_x2` model hovers at ~1500 µs on purpose: MagisV2 alt hold starts from
  `initialThrottleHold = 1500` and resets its velocity integrator when the stick is
  centred, so a vehicle that hovers far from mid-throttle sags after each stick release.
