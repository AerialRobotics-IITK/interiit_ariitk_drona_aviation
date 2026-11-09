# Magis: simulate and fly Pluto / MagisV2 drone swarms with ROS 2

Simulate Pluto drones in Gazebo running the **real MagisV2 flight firmware** (software in
the loop), and fly them from **ROS 2** with roll, pitch, yaw and throttle (`drone_command`).
Real Plutos expose **the same ROS topics** as the simulated ones, so your code keeps working
on hardware. This repo gives you the building blocks for each drone (model, firmware, ROS
bridge, odometry): `make sim_without_cam N` / `make sim_with_camera N` start 1 to 10 of them, or your own swarm manager starts
them itself (section 4).

```
 your ROS 2 node ──► /droneK/magisros/...  ──► magisros ──MSP──► MagisV2 firmware
        ▲                                                         (SITL in Gazebo, or a real Pluto)
        └──────────── /droneK/odom ◄── magis_mocap ◄── Gazebo ground truth,
                                                       or an overhead RealSense D435i + AprilTag + Isaac ROS (magis_apriltag),
                                                       or your mocap system
```

Everything runs in ONE Docker image (ROS 2 Humble + Gazebo 11 + Isaac ROS 3.2), so the only thing you
install is Docker (and, for the camera / Isaac ROS part only, `nvidia-container-toolkit`).

---

## 1. What you need

| | |
|---|---|
| OS | Ubuntu (tested on 24.04) with a desktop (X11) for the Gazebo window |
| Docker | Docker Engine, with your user in the `docker` group |
| GPU (optional) | NVIDIA + `nvidia-container-toolkit` for fast rendering; without it use `GPU=0` |
| Firmware for real drones (optional) | `gcc-arm-none-eabi`, for `make fw` / `make flash` |

Check Docker: `docker run --rm hello-world`.

### Software versions (inside the image)

One image, everything pinned to what Isaac ROS 3.2 requires (it is built for Ubuntu 22.04, ROS 2 Humble and CUDA 12.6):

| | Version |
|---|---|
| OS | Ubuntu 22.04.5 LTS (`nvidia/cuda:12.6.3-devel-ubuntu22.04`; `ubuntu:22.04` with `WITH_ISAAC=0`) |
| ROS 2 | **Humble** (desktop, `ros-humble-*` from packages.ros.org), RMW `rmw_fastrtps_cpp`, Python 3.10, GCC 11, CMake 3.22 |
| Gazebo | **Gazebo Classic 11.10.2** with `gazebo_ros_pkgs` 3.9.0 (the Gazebo that ships with Humble; the `MagisPlugin` is a Classic plugin) |
| Isaac ROS | **3.2.5** (`isaac_ros_apriltag` 3.2.5, `isaac_ros_image_proc` 3.2.10, NITROS 3.2.5), VPI 3.2.4 (`libnvvpi3`), CUDA 12.6 |
| Camera driver | `realsense2_camera` 4.58.4 on librealsense 2.58.4 (colour only, IMU off) |
| Detector fallback | OpenCV 4.5.4 (`DETECTOR=cpu`) |
| Host | Docker Engine 27.2 or newer; for Isaac ROS an NVIDIA driver with CUDA 12.6 support (560 or newer) and `nvidia-container-toolkit` |

Gazebo Classic reached end of life in January 2025; it is still the Gazebo packaged for Humble, and moving to Gazebo Sim
would mean porting the plugins, so it was kept on purpose.

## 2. Set up (once)

```bash
git clone git@github.com:AerialRobotics-IITK/interiit_ariitk_drona_aviation.git ~/magis_ws     # or rubikscube05/magis_ws
cd ~/magis_ws
make docker      # build the image magis-sim:humble (ROS 2 Humble, Gazebo, Isaac ROS 3.2, RealSense: 20-40 min and ~15 GB the first time)
                 # make docker WITH_ISAAC=0  builds a ~3 GB image without CUDA / Isaac / RealSense (sim_without_cam only)
make build       # build the ROS packages and the SITL firmware inside the image
```

### Things you need to do yourself (checklist)

`make docker && make build` is all you need for `make sim_without_cam`. The camera features (`make sim_with_camera`,
`make apriltag`, `make real ODOM=apriltag`) need more, and a few of these steps need `sudo` on the host, which no script
here does for you. Tick them in order:

**A. On the PC (once)**

- [ ] **Docker Engine 27.2 or newer**, your user in the `docker` group (`docker run --rm hello-world` works without `sudo`).
- [ ] **NVIDIA driver 560 or newer** (CUDA 12.6): `nvidia-smi` prints your GPU. *Only for Isaac ROS.*
- [ ] **GPU inside Docker**: install `nvidia-container-toolkit`, then
  ```bash
  sudo apt install nvidia-container-toolkit
  sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
  docker run --rm --gpus all magis-sim:humble nvidia-smi        # after make docker: must show your GPU
  ```
  Without this, `make sim_with_camera` and `make apriltag` stop with this very instruction. Not ready yet?
  `DETECTOR=cpu` (e.g. `make sim_with_camera 4 DETECTOR=cpu`) runs the same chain with an OpenCV detector instead of
  Isaac ROS: slower and less precise, but it works on any PC.
- [ ] `make docker` (the full image, ~17 GB, 20-40 min), then `make build`. No GPU or camera at all? `make docker WITH_ISAAC=0`
  builds the small simulation-only image.
- [ ] **A private ROS domain on a shared network.** If other people on your network run this project (the lab LAN),
  their `/drone1/...` topics mix with yours and you will see odometry of drones that are not yours. Isolate yourself:
  `make sim_with_camera 4 ROS_DOMAIN_ID=41` and `make dev ROS_DOMAIN_ID=41` (use the same number in every terminal).

**B. The real camera (Intel RealSense D435i)**

- [ ] **udev rules on the host**, so the container can open the camera (librealsense repo, `config/99-realsense-libusb.rules`):
  ```bash
  sudo curl -fsSL https://raw.githubusercontent.com/IntelRealSense/librealsense/master/config/99-realsense-libusb.rules \
       -o /etc/udev/rules.d/99-realsense-libusb.rules
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
- [ ] **USB 3 port and a USB 3 cable.** Plug it in and check `lsusb | grep 8086` (the D435i shows as `8086:0b3a`).
- [ ] **Mount it overhead**, looking straight down, about 4 m above the arena (the default; any height with `CAM_HEIGHT=...`),
  where it sees every drone for the whole flight (coverage: [the camera README](../magis_apriltag/README.md#2-the-simulation-make-sim_with_camera)).
- [ ] `make apriltag` with a tag in view: it must print where the tag is. This is the bench test, no drones needed.
- [ ] *Optional:* `make camera-dump` (with `make apriltag` running) copies your camera's factory intrinsics into the simulation.

**C. The drones**

- [ ] **Print tag36h11 tags, ids 1..N** (tag *k* = drone *k*): black square exactly **12 cm** (from a camera 4 m up it is
  28 px wide; the Isaac detector finds nothing at 8 cm), matte white paper with a **white margin of at least 1 cell, 2 cells (`size / 4` = 3 cm) better** (with too little, bright floor lines merge with it). Tape each **flat on the shell, top edge towards the nose**.
  If you use another size set `TAG_SIZE=...` (and `apriltag.size` in `hardware.yaml` for the simulation).
- [ ] *Optional, for real positions:* your **camera calibration file** (`xyz`, `rpy` of the camera in the world) at
  `~/.magis/sitl/camera_calibration.yaml`, or `CALIB=path/to/file.yaml`. Without it the camera is assumed
  `CAM_HEIGHT` above the world origin, looking straight down ([format](../magis_apriltag/README.md#4-camera-pose-your-calibration-file)).

**D. Check that it all works**

- [ ] `make test` (unit tests) and `make sim_without_cam 2` (Gazebo, odometry from Gazebo for testing).
- [ ] `make sim_with_camera 2` (add `DETECTOR=cpu` if the GPU is not ready): the log prints `error_monitor` lines, the
  camera odometry against Gazebo's truth.
- [ ] Real drones: `make real FCU=tcp://192.168.1.101:23 ODOM=apriltag`, then fly with the sequence in the main README.

The repo is the whole workspace: `src/MagisV2` (firmware, SITL), `src/magis_gazebo`,
`src/magisros`, `src/magis_control`, `src/magis_apriltag`, `src/magis_bringup` and `src/pluto_ros2_package`, all in this one repo.

All commands below are run from `~/magis_ws`. `make help` lists them all.

## 3. Repository structure

```
magis_ws/                          the repo = a colcon workspace
├── Makefile -> src/magis_bringup/Makefile     make sim_without_cam, make sim_with_camera, make real, make apriltag, make dev, make docker, make fw, ...
├── README.md                      short overview
└── src/
    ├── magis_bringup/             make sim_*, Docker image, Makefile, docs   ← start here
    │   ├── README.md              this guide
    │   ├── docs/DESIGN.md         system design and data flow
    │   ├── launch/sim.launch.py   make sim_*: Gazebo + N × (SITL + magisros) + odometry (Gazebo truth, or overhead camera + AprilTag)
    │   ├── launch/real.launch.py  make real: N × magisros on real Plutos + odometry (mocap, or overhead D435i + AprilTag)
    │   ├── docker/                Dockerfile (ROS 2 Humble + Gazebo 11 + Isaac ROS 3.2 + RealSense), entrypoint
    │   └── Makefile
    ├── magis_gazebo/              Gazebo side
    │   ├── src/MagisPlugin.cc     the plugin: motors → forces, state → SITL
    │   ├── include/magis_gazebo/MagisPlugin.hh
    │   ├── models/README.md       how to make or change a model
    │   ├── models/magis_x2/       Pluto 1.2 model (model.sdf.xacro, meshes/, materials/ = AprilTag textures,
    │   │                          hardware.yaml = airframe + drift + AprilTag profile to edit)
    │   ├── models/overhead_camera/  the simulated RealSense D435i, fixed overhead (make sim_with_camera)
    │   ├── worlds/                mocap_arena, magis_empty, model_preview
    │   ├── scripts/render_model.py    one drone's SDF from a model + hardware profile
    │   ├── scripts/preview_model.sh   make preview
    │   ├── scripts/make_tag_textures.py   the AprilTag textures and materials of the drone model
    │   └── docs/PHYSICS.md        the physics and sensor maths
    ├── magisros/
    │   ├── magisros/              ROS 2 ⇄ MSP bridge (Python package)
    │   │   ├── magisros/node.py, fcu.py, msp.py, rc.py, mocap.py
    │   │   ├── magisros/plugins/  sys_status, imu, altitude, battery, rc_io, command,
    │   │   │                      pluto_compat (drone_command, plutonode style)
    │   │   └── launch/magisros.launch.py   one drone
    │   └── magisros_msgs/         State, RCIn, OverrideRCIn, Altitude; CommandBool, CommandTOL, SetMode
    ├── magis_control/             position / velocity controller: cmd_pos, cmd_vel -> rpty sticks; unit tests, docs/ (example test report)
    ├── magis_apriltag/            overhead D435i + Isaac ROS AprilTag -> /droneK/odom, evaluation and tests
    │   ├── launch/apriltag.launch.py   camera (real or Gazebo) + Isaac pipeline + tag_bridge + magis_mocap
    │   ├── magis_apriltag/        tag_bridge, cpu_detector + tag_detect (OpenCV fallback), core (pose math), camera_config,
    │   │                          evaluation + eval_run / eval_record / eval_flight / eval_controller (make eval, make test-controller)
    │   ├── config/                camera.yaml (camera pose), d435i.yaml (intrinsics, datasheet), tags.yaml
    │   └── docs/eval_example/     an example evaluation report (tables and graphs)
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
| `src/MagisV2/Build/humble/SITL/magis_sitl` | the SITL firmware built for the container |
| `src/MagisV2/Build/PRIMUS_X2_v1/*.hex` | firmware for the real drone (`make fw`) |
| `~/.magis/sitl/I<n>/` | per-drone SITL settings (`eeprom.bin`) and rendered model (`make sim_*`) |
| `~/.magis/sitl/swarm.yaml` | `make sim_*`: each drone's spawn position, ports, airframe and drift values |
| `~/.magis/sitl/camera_calibration.yaml` | optional, yours: the calibrated pose of the overhead camera (`xyz`, `rpy`), used by `make apriltag` and `make real ODOM=apriltag` when it exists ([format](../magis_apriltag/README.md#4-camera-pose-your-calibration-file)) |
| `~/.magis/sitl/ceiling_cam.sdf` | `make sim_with_camera`: the rendered overhead camera model |

## 4. Run a simulation

### `make sim_without_cam` and `make sim_with_camera`

Two ways to start the same simulation. They differ only in where `/droneK/odom` comes from:

| | `make sim_without_cam N` (`make sim N` is the same) | `make sim_with_camera N` (or `sim_with_cam`) |
|---|---|---|
| Odometry | **Gazebo ground truth only**, published as `/droneK/odom`, `/droneK/pose` and TF `world -> droneK/base_link` (100 Hz, exact: no noise, no delay). For testing: a real drone never has this | an overhead simulated **RealSense D435i** watches an **AprilTag on every drone**; the **Isaac ROS** AprilTag detector and `magis_apriltag` turn that into `/droneK/odom` |
| Isaac ROS / camera / GPU | **not used at all**: no camera, no tags, no AprilTag nodes are even started; no GPU needed | used, needs the NVIDIA GPU in Docker |
| Gazebo ground truth | `/droneK/odom` | still on `/droneK/gz/odom`; `error_monitor` logs the camera's error against it |
| Use it for | controller work, fast and exact | testing what the real overhead-camera setup will do: latency, noise, tags lost out of view |

```bash
make sim_without_cam 4                 # Gazebo window + 4 drones   (any number 1..10, default 1)
make sim_without_cam 10 GUI=false      # 10 drones, no window
make sim_without_cam 4 DRIFT=0         # ideal drones that hover exactly in place (default: they drift, see below)
make sim_without_cam 4 HW=src/my_pluto.yaml   MODEL=my_quad   WORLD=magis_empty

make sim_with_camera 4                 # 4 drones + overhead D435i 4 m above the arena centre (default)
make sim_with_camera 4 CAM_HEIGHT=3.0  # camera height in metres, your choice
make sim_with_camera 4 CAM_RES=640x480x30   # D435i colour mode (default 1280x720x30)
make sim_with_camera 2 CAM_XY="1.0 0.5"     # camera over (x, y) instead of the world origin
make sim_with_camera 10 CAM_YAW=1.5708  # turn the camera: long image side along world x (10 drones fit)
```

With the camera, every drone model carries a tag36h11 tag on top (`hardware.yaml`, `apriltag:`: id = drone
number, black square 12 cm). **The camera must see every drone.** The D435i colour camera sees 69° x 42°
(16:9), so at a drone flying `d` metres below the camera the view is `1.39 d` wide and `0.78 d` high: with the
default camera at 4 m and the drones at 1 m (`d` = 3 m) that is **4.2 x 2.3 m**, wide side along world **y**
(`CAM_YAW=1.5708` turns it along x). The spawn grid is 1 m apart and spreads along x first, so the default
covers 4 drones comfortably; with `CAM_YAW=1.5708` even 10 fit (the outer tags near the edge of the view).
Higher also sees more, but each tag then has fewer pixels. The camera
never sees past the net or the room: the 640x480 mode has a narrower view (about 55°). A drone that leaves the
view loses its odometry, and `magis_control` then releases the sticks (`odom_timeout`). The simulated camera
uses the D435i's nominal intrinsics (`src/magis_apriltag/config/d435i.yaml`); `make camera-dump` (real camera
running) puts YOUR unit's factory calibration there. Details: [`magis_apriltag`](../magis_apriltag/README.md).

Each drone runs its own copy of the firmware. They spawn on a grid around the centre of the
8 × 8 m "mocap arena" (red axis = +X, green = +Y, 1 m grid), drone *K* in `/droneK`.
`~/.magis/sitl/swarm.yaml` lists every drone's spawn position, ports and drift values.
Stop with Ctrl-C or `make stop`. Then, in another terminal, `make dev` and fly (sections 5–6).

### The pieces (for your own swarm manager)

`make sim_without_cam` starts these processes; your own swarm manager can start them itself instead.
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

The same thing without `make sim_without_cam`, for N drones, tested with 2 (`make dev`, then save as a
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

# arm first: take_off is refused unless the drone is armed
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: false}"   # kill switch, works at any time

ros2 launch plutoserver drone_comb.launch.py      # Pluto keyboard teleop for drone1 (section 5)
```

#### With the overhead camera (odometry from AprilTags)

For `make sim_with_camera` the same pieces are started, with two differences: the drone models carry their tag (`render_model.py` does that by
default, `--no-tag` leaves it off) and the odometry node is not the Gazebo one. Instead, once for all drones:

| Piece | Command (in a `make dev` shell) | Talks on |
|---|---|---|
| the overhead camera's SDF | `xacro $(ros2 pkg prefix magis_gazebo)/share/magis_gazebo/models/overhead_camera/model.sdf.xacro > ceiling_cam.sdf` (defaults: 1280x720, 30 fps, D435i intrinsics) | |
| spawn it, 4 m up, looking down | `ros2 run gazebo_ros spawn_entity.py -entity ceiling_cam -file ceiling_cam.sdf -x 0 -y 0 -z 4 -P 1.5707963` | `/ceiling_cam/color/{image_raw,camera_info}` |
| detector, bridge and odometry | `ros2 launch magis_apriltag apriltag.launch.py source:=sim use_sim_time:=true count:=N cam_pose:="0 0 4 0 1.5707963 0" tag_size:=0.12` (`detector:=cpu` without the GPU) | `/tag_detections`, `/droneK/tag_pose`, `/droneK/odom`, `/droneK/pose`, TF |

Do not start the `magis_mocap` of the table above in this case: `apriltag.launch.py` starts its own (`source:=pose`, fed by the tags).
Ground truth stays on `/droneK/gz/odom`; `ros2 run magis_apriltag error_monitor --ros-args -p count:=N -p use_sim_time:=true` prints the
camera's error against it, and section 9 and `make eval` / `make check` do the same with tables and graphs.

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

`make sim_without_cam 4` opens the window; `make sim_without_cam 4 GUI=false` runs headless (faster, works over SSH).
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

With `make sim_*`: `DRIFT=0` (ideal drones), `HW=my_pluto.yaml` (your profile), `MODEL=my_quad`.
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
> `make sim_without_cam 1 PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat` (or `make real PLUGINS=...`).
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
- Parameter `rpty_timeout` (s, default `0` = hold until the next message) releases the
  override when no message arrives for that long. Set it (for example `1.0`) as a failsafe
  against a publisher that dies while the last values are still applied.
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

This keeps the firmware altitude hold (a climb-rate request). `magis_control` can also fly the height
itself in manual throttle, which removes the 3-level limit: see `src/magis_control` (`z_mode: direct`).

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

Drone *K* (1..N) lives in the namespace `/droneK`.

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

### Odometry from the overhead camera instead of mocap

```bash
make apriltag TAGS=2                     # bench test first, no drones: the real D435i + Isaac ROS; prints where tag 1 and tag 2 are
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 ODOM=apriltag CAM_HEIGHT=4.0
```

`ODOM=apriltag` replaces the mocap bridge by the camera pipeline of [`magis_apriltag`](../magis_apriltag/README.md): the RealSense driver (colour
stream only), the Isaac ROS AprilTag detector, `tag_bridge` (tag pose to drone pose) and `magis_mocap` (`/droneK/odom`, `/droneK/pose`, TF). Drone
*K* is the *K*-th address of `FCU` and must carry tag36h11 tag *K* (12 cm black square, flat on the shell, nose up). Prerequisites: the D435i on a
USB 3 port with the udev rules installed on the host, mounted overhead looking down where it sees all drones, NVIDIA GPU in Docker (or `DETECTOR=cpu`);
the checklist is in section 2. Options: `CAM_HEIGHT`, `CAM_XY`, `CAM_YAW`, `CALIB` (your camera calibration file: `xyz`, `rpy`), `CAM_RES`, `CAM_SERIAL`,
`TAG_SIZE`, `DETECTOR`, `ISAAC_BACKENDS`; the same by hand is `ros2 launch magis_apriltag apriltag.launch.py source:=realsense count:=N ...`.
Then, in a `make dev` shell, start `magis_control` (without `use_sim_time`), arm and fly as in simulation. The controller releases the sticks
when the camera has not seen a drone's tag for 0.3 s: keep the drones inside the camera's view.

**Safety**: test in sim first. Fly in a netted area with props guarded. Keep a way to
land (`/droneK/land`) or disarm ready. The kill switch is `/droneK/arm false`: it works at any
time, also in the air, and stops the motors. Arming is an explicit step: nothing takes off
unless `/droneK/arm true` came first, and the arm latch is cleared again after every disarm,
on FCU link loss and at start-up. A drone armed on the ground does not disarm by itself in
Rx_ESP mode (see section 12).

## 9. Tests

```bash
make check                 # EVERYTHING, headless, one verdict: unit tests + controller test + camera pose test (below)
make test                  # unit tests of magis_apriltag and magis_control, in the container (seconds)
make test-controller       # closed-loop test of cmd_pos / cmd_vel on the real firmware in Gazebo, headless
make eval 2 DETECTOR=cpu   # the camera pose estimation against Gazebo's truth, headless (section "Evaluation" of magis_apriltag)
make sitl-test             # firmware + built-in physics: arm, climb, alt hold; no Docker or Gazebo
make preview [MODEL=...]   # render a drone model to ~/.magis/sitl/preview/{iso,top,side}.jpg
```

**`make check`** runs, one after the other and even if one fails, (1) the unit tests, (2) `make test-controller`: one drone, odometry
from Gazebo, flown through position steps (x, y, diagonal, z, yaw, yaw across ±π), velocity commands (speed, sideways drift, altitude,
braking when the command stops) and the safety behaviours (setpoints ignored while disarmed, stick limit, release, land), judged on Gazebo's
truth with limits for rise time, overshoot, settling and steady-state error, (3) `make eval` with acceptance limits: two drones fly
laps on the CAMERA odometry (Isaac ROS with the GPU, else `DETECTOR=cpu`), and the camera's horizontal / z / yaw error, update rate
and gaps must stay inside limits. Everything runs with `GUI=false`. The exit code is the verdict; the reports (tables, graphs) are in
`~/.magis/sitl/eval/check-<time>-controller/` and `...-camera/`. `make test-controller CAMERA=1` flies the controller test on the
camera odometry instead, `CONTROL_ARGS="max_tilt_deg:=8.0 vel_ki_xy:=1.0"` tries other gains, `DRIFT=0` removes the simulated drift.

`colcon test` (all packages) has 6 failures, all lint of the vendored upstream `pluto_ros2_package` (missing copyright headers,
flake8 style, `package.xml` formatting); none in our packages, and none concern behaviour. They are left as upstream wrote them.

Before the swarm layer was taken out, the same pieces were validated with 1 to 10 drones per
simulation: real-time factor 0.99–1.00, and every drone took off, held 1 m and landed (see
the issue tracker, issue #1).

## 10. All commands

| Command | Does |
|---|---|
| `make sim_without_cam [N] [GUI=false] [WORLD=...] [DRIFT=0] [HW=...] [MODEL=...]` | Gazebo + N = 1..10 drones, Gazebo ground truth as odometry (no camera, no Isaac, no GPU). `make sim` is the same |
| `make sim_with_camera [N] [CAM_HEIGHT=4.0] [CAM_RES=1280x720x30] [CAM_XY="x y"]` | the same + overhead D435i + AprilTags + Isaac ROS (GPU). Also `make sim_with_cam` |
| `make real [FCU=url1,url2,...] [MOCAP=false] [ODOM=apriltag CAM_HEIGHT=4.0]` | real Plutos: magisros per drone + odometry from mocap (default) or the overhead D435i + AprilTag |
| `make apriltag [TAGS=1] [CAM_HEIGHT=4.0] [CAM_RES=...] [CAM_SERIAL=...]` | the REAL D435i + Isaac AprilTag, no drones: prints each tag's world position, `/droneK/odom`, TF |
| `make camera-dump` | with `make apriltag` running: save the D435i factory calibration for the simulated camera |
| `make eval [N] [DETECTOR=cpu] [CAM_HEIGHT=4.0] [EVAL_LAPS=2] [EVAL_AMPL=0.35] [EVAL_ALT=1.0]` | **evaluation**: N drones fly laps on the camera odometry in Gazebo, recorded against Gazebo's ground truth; metrics and graphs in `~/.magis/sitl/eval/<time>/` ([details](../magis_apriltag/README.md#9-evaluation-camera-odometry-against-gazebo-ground-truth)) |
| `make eval-record [N] [DURATION=60]` | record the camera odometry and Gazebo's truth of a RUNNING `make sim_with_camera` (you fly it) |
| `make eval-report [EVAL_RUN=dir]` | (re)make the metrics and graphs of a recorded run (default: the newest) |
| `make test` | unit tests (`magis_apriltag`, `magis_control`) in the container |
| `make test-controller [CAMERA=1] [CONTROL_ARGS="..."] [DRIFT=0]` | closed-loop test of the cmd_pos / cmd_vel controller on the real firmware, headless: PASS/FAIL table + graph in `~/.magis/sitl/eval/controller-<time>/` |
| `make check [CHECK_DRONES=2] [CHECK_DETECTOR=cpu]` | everything headless: unit tests + controller test + camera pose test, one verdict (exit code) |
| `make dev` | ROS 2 shell (open as many as you like); `cb` rebuilds your workspace |
| `make run CMD="..."` | run one command in the container |
| `make stop` | stop all magis containers |
| `make docker [WITH_ISAAC=0]`, `make build`, `make clean-ws` | image (WITH_ISAAC=0: sim-only, no CUDA / Isaac), build, clean build |
| `make preview [MODEL=magis_x2]` | render a model (visual check) |
| `make fw [BOARD=PRIMUS_X2_v1]`, `make flash`, `make st-flash` | build and flash the real firmware |
| `make sitl`, `make sitl-test`, `make sim-lite [N]` | firmware simulation on the host, no Docker |

Variables: `ROS_DOMAIN_ID` (default 0), `GPU=0|1`, `GUI=true|false`, `WORLD`, `MAX_DRONES` (10),
`DRIFT=0|1` (default 1), `WITH_ISAAC=0|1` (image: include Isaac ROS + RealSense, default 1), `CAM_HEIGHT` (m, default 4.0), `CAM_RES` (default 1280x720x30), `CAM_XY`, `CAM_SERIAL`, `TAG_SIZE` (m, 0.08), `TAGS` (count for `make apriltag`), `EVAL_LAPS` / `EVAL_AMPL` / `EVAL_ALT` / `EVAL_NAME` / `EVAL_RUN` / `DURATION` / `EVAL_CHECK` (evaluation), `CAMERA` / `CONTROL_ARGS` (controller test), `CHECK_DRONES` / `CHECK_DETECTOR` (`make check`), `ODOM` (`mocap`|`apriltag` for `make real`), `CALIB` (camera pose file), `HW` (hardware profile YAML), `MODEL` (model folder, default magis_x2),
`FCU` (tcp://192.168.4.1:23), `MOCAP` (true), `PLUGINS` (magisros plugins, comma separated; empty = the default set, which has no `pluto_compat`, so `drone_command` is off: use `PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat` for it).

## 11. Your own ROS packages

Put them in `~/magis_ws/src/`, then build them in a `make dev` shell with `cb`, or add
their folder to `COLCON_PATHS` in the Makefile so `make build` includes them. Code
written against the interface in section 7 runs unchanged on real drones.

## 12. Troubleshooting

| Problem | Fix |
|---|---|
| `image magis-sim:humble missing` | `make docker` |
| `drone count must be 1..10` | use a number from 1 to 10: `make sim_without_cam 4` |
| `ros2 topic pub ...` fails with `ValueError: Empty module name` | the message type is empty: a shell variable like `$P` isn't set in this terminal. Write the type out: `custom_msgs/msg/PlutoMsg` |
| No Gazebo window / `cannot open display` | run from the desktop session; `xhost +local:` |
| Slow or black window, GL errors | `GPU=0 make sim_without_cam 4` (or `GPU=0 make dev`), or install `nvidia-container-toolkit` |
| `make sim_with_camera` / `make apriltag`: "needs the NVIDIA GPU in Docker" | Isaac ROS runs on CUDA. Install `nvidia-container-toolkit`, `sudo nvidia-ctk runtime configure --runtime=docker`, restart Docker, check `docker run --rm --gpus all magis-sim:humble nvidia-smi`. Without a GPU use `make sim_without_cam` |
| `make sim_with_camera`: drones fly but `/droneK/odom` is silent | the camera does not see the tag: look at `ros2 topic echo /tag_detections`, raise `CAM_HEIGHT` or move the drones into view. More in the [magis_apriltag README](../magis_apriltag/README.md#troubleshooting) |
| `port ... already in use` | an old SITL or Gazebo is still running: `make stop` |
| `spawn_entity.py`: "Service /spawn_entity unavailable" | Gazebo isn't up yet, or is busy spawning others: wait for `gzserver`, spawn one at a time or pass `-timeout 120` |
| Drones behave strangely, or move without commands | another ROS 2 system on the same network and domain is publishing to `/droneK/...`. Isolate yours: `ROS_DOMAIN_ID=21 make sim_without_cam 4` and `ROS_DOMAIN_ID=21 make dev` |
| `ros2 topic list` in `make dev` shows no drones | same `ROS_DOMAIN_ID` in every terminal? sim fully started? |
| A drone won't arm | `ros2 topic echo /droneK/magisros/state`; delete `~/.magis/sitl/I<K-1>/` to reset its saved settings. The `/droneK/arm` message says why (`FCU not ready to arm: ...`) |
| `take_off` refused: `not armed, call /droneK/arm first` | arm first: `ros2 service call /droneK/arm std_srvs/srv/SetBool "{data: true}"`. This also applies to `command_type: 1` and to the old `cmd/takeoff` |
| `drone_command cannot arm; call /droneK/arm` in the log | `rc_aux4: 1500` no longer arms. Call the arm service (or set `allow_msg_arming:=true`) |
| Drone is disarmed after landing / reconnecting, and `take_off` is refused again | by design: the arm latch is cleared on disarm, FCU self-disarm and link loss. Call `/droneK/arm true` again |
| Drone disarmed by itself while waiting on the ground | firmware auto-disarm (`auto_disarm_delay`, 5 s with throttle low) only applies when arming by sticks. In Rx_ESP mode (AUX4 arm, throttle held at 1500 after arming) it should not trigger; if it does, the latch is cleared and `/droneK/arm true` is needed again |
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
| `magis_bringup` (this repo) | `ardupilot_gz` | `make sim_*`, `make real` (launch files), Docker image, Makefile, user guide, design docs |
| `pluto_ros2_package` | | existing Pluto teleop, works through magisros |

Per drone *K* (instance *K−1*): firmware MSP on `tcp://127.0.0.1:5761+10(K−1)`, physics on
UDP `9002+10(K−1)`, saved settings in `~/.magis/sitl/I<K−1>/`.

Notes:
- The containers use host networking and run as your user. ROS discovery works between `make sim_*`, `make real`, `make apriltag`, all `make dev` shells and the host.
- The simulated drone hovers at mid-stick (about 1500 µs) on purpose. MagisV2's altitude hold
  assumes it, so a real Pluto that hovers well above mid-stick (heavy payload, weak battery) will sag
  after each stick release.
- Model values (mass, inertia, thrust, drag, sensor errors, wind) live in
  `magis_gazebo/models/magis_x2/hardware.yaml`. Measure your drone and update them (section 4).
