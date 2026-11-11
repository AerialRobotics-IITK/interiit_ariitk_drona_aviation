# magis_ws: Pluto / MagisV2 drone swarm simulation and ROS 2 control

Simulate **1 to 10 Pluto drones** in Gazebo, running the real MagisV2 flight firmware
(software in the loop), and fly them from ROS 2 with **roll, pitch, yaw and throttle**
(`drone_command`, the pluto_ros2_package interface). Real Plutos use the same ROS topics,
so the same code, and the Pluto keyboard teleop, fly real drones.

Odometry (`/droneK/odom`) comes from one of two sources, you choose when you start the simulation:
**Gazebo ground truth** (`make sim_without_cam`: for testing, published as `/droneK/odom`; no camera, no Isaac ROS, no GPU), or an **overhead Intel
RealSense D435i that watches an AprilTag on every drone**, through **Isaac ROS 3.2**
(`make sim_with_camera`, and on real drones `make real ODOM=apriltag`). One Docker image, ROS 2 Humble.

```bash
git clone git@github.com:AerialRobotics-IITK/interiit_ariitk_drona_aviation.git ~/magis_ws
cd ~/interiit_ariitk_drona_aviation
make docker && make build     # once (needs only Docker; the camera part also needs the NVIDIA GPU in Docker:
                              # checklist of what to do yourself: src/magis_bringup/README.md, section 2)
make sim_without_cam 4        # terminal 1: Gazebo + 4 drones (1..10), Gazebo ground truth as odometry (no GPU needed)
make sim_with_camera 4        # ... or: the same, odometry from a simulated overhead D435i + AprilTags + Isaac ROS (GPU)
make apriltag                 # the REAL D435i on USB + Isaac AprilTag, no drones: prints where each tag is
make dev                      # terminal 2: ROS 2 shell: arm, take off, fly with /droneK/rpty, land (below)
make dev                      # terminal 3: the position controller (magis_control), before take off (below)
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23   # real Plutos: same ROS topics (+ ODOM=apriltag: overhead camera)
```

**Full guide: [src/magis_bringup/README.md](src/magis_bringup/README.md)**: setup, the ROS
interface, real drones with mocap, tests, troubleshooting.

## Odometry from the overhead camera (AprilTag + Isaac ROS)

A Pluto cannot carry a camera for this, so the camera is **fixed overhead** (4 m above the arena by
default, looking down) and every drone carries a **tag36h11 AprilTag** on top (tag id = drone number,
black square 12 cm). The [Isaac ROS 3.2](https://nvidia-isaac-ros.github.io) AprilTag detector finds the tags,
`magis_apriltag` turns each tag pose into the drone's world pose, and `magis_mocap` publishes
`/droneK/odom`, `/droneK/pose` and the TF: the same topics as before, so `take_off`, `cmd_pos` and
`magis_control` do not change.

```bash
make sim_with_camera 4                  # simulation: overhead D435i in Gazebo, 4 m high, tags on 4 drones
make sim_with_camera 4 CAM_HEIGHT=2.5   # camera height is yours to choose (m)
make apriltag                           # REAL D435i on USB, no drones: prints the world position of tag 1
make apriltag TAGS=3 CAM_HEIGHT=2.0     # tags 1..3, camera 2 m high
make real FCU=tcp://192.168.1.101:23 ODOM=apriltag    # real Pluto, odometry from the camera
```

**How it works.** One overhead camera, one tag per drone, five steps:

```
camera image -> Isaac ROS finds the tags -> tag pose in the camera -> + camera pose (height / calibration file) -> drone pose in the world
(/ceiling_cam)   (/tag_detections)           (tag_bridge)               (static TF)                              (/droneK/odom)
```

The camera pose is the only thing you have to tell it (`CAM_HEIGHT`, or a calibration file); the lens calibration comes from the camera itself.
Tag id *k* is drone *k*, the tag is centred on top of the drone with its top edge towards the nose.

### How accurate is it?

Measured in the simulation against Gazebo's exact ground truth (real Isaac ROS detector, camera 4 m up, 12 cm tag, drone flying at 1 m on the
camera odometry; error = AprilTag minus Gazebo):

| | horizontal RMS | horizontal max | z RMS | yaw RMS |
|---|---|---|---|---|
| Hovering (static) | 0.7 mm | 1.4 mm | 11 mm | 0.12° |
| Moving (2 m square, up to 1 m/s) | 5.4 mm | 60 mm (one transient) | 11 mm | 1.1° |

![moving: AprilTag vs Gazebo position over time](src/magis_apriltag/docs/eval_static_vs_moving/moving-square/position.png)

Grey line = Gazebo, dots = AprilTag camera, bottom panel = error. Both graphs (hovering and moving), the tables and how to repeat them:
[the camera README](src/magis_apriltag/README.md#how-good-is-it-at-a-glance). The simulated camera is ideal (no noise, global shutter), so
these are best-case numbers: the real camera has to be measured with the real camera.

```bash
make eval 1 EVAL_AMPL=0   EVAL_LAPS=1 EVAL_DWELL=10    # static: hover, then compare camera and Gazebo
make eval 1 EVAL_AMPL=1.0 EVAL_LAPS=2                  # moving: 2 laps of a 2 m square
make eval 4                                            # 4 drones at once; graphs and summary.md in ~/.magis/sitl/eval/<time>/
```

### Watch the tags detect the drones (simulation)

```bash
# terminal 1: Gazebo, 2 drones with a tag each, the overhead camera and the Isaac ROS AprilTag detector (GUI=false: no window)
make sim_with_camera 2

# terminal 2:
make dev
ros2 topic echo /tag_detections --once                  # what the detector sees: tag ids 1 and 2, corners in pixels, pose in the camera frame
ros2 topic hz /drone1/odom                              # odometry made from the camera, 25-30 Hz
ros2 topic echo /drone1/odom --once                     # the world pose of drone1 (x, y, z, yaw), measured from its tag
ros2 run rqt_image_view rqt_image_view /ceiling_cam/color/image_raw   # what the camera sees: the two black squares are the tags
```

In the log of terminal 1 you will see (numbers are examples):

```
[magis_bringup] overhead D435i 1280x720@30 (fx 924.3) at xyz [0.0, 0.0, 4.0], looking down; tag size 0.120 m
[tag_bridge]: tags -> drones: 1->drone1, 2->drone2; world frame 'world', level_only=True
[tag_bridge]: drone1: not seen | drone2: not seen            <- until the first frames have gone through the detector
[tag_bridge]: drone1: x -0.485 y 0.000 z 0.009 yaw 0.1 deg | drone2: x 0.480 y 0.001 z 0.009 yaw -0.1 deg
[error_monitor]: drone1: 303 samples  RMS xyz 3.5 2.1 11.0 mm, yaw 0.60 deg | max xy 14.0 mm
```

`tag_bridge` prints where each tag has put its drone every 2 s (a drone whose tag the camera does not see says `not seen`),
`error_monitor` compares the camera odometry with Gazebo's exact truth every 5 s. The chain is: Gazebo camera ->
`/ceiling_cam/color/image_raw` -> Isaac ROS rectify -> Isaac ROS AprilTag -> `/tag_detections` -> `tag_bridge` -> `/droneK/tag_pose` ->
`magis_mocap` -> `/droneK/odom`. Then fly as in the next section: the controller now flies on what the camera sees. If no tag is
detected: the tag must be at least ~25 pixels wide (12 cm from 4 m), the drone inside the camera's view (4.2 x 2.3 m at 4 m), and the GPU
available in Docker (or add `DETECTOR=cpu`); see the [troubleshooting table](src/magis_apriltag/README.md#troubleshooting).

### Real drones with the camera (`make real`)

One-off preparation (the full checklist is in [src/magis_bringup/README.md](src/magis_bringup/README.md), section 2):
the RealSense D435i on a **USB 3** port, mounted **overhead looking straight down** (about 4 m up: `CAM_HEIGHT`) where it sees every
drone for the whole flight; the udev rules installed on the host; a **tag36h11 tag with the drone's number** (ids 1..N, black square
exactly **12 cm**, white margin around it) taped flat on each Pluto, nose up; NVIDIA GPU in Docker (or `DETECTOR=cpu`).

```bash
make apriltag TAGS=2                    # 1. bench test, no drones: the camera and the tags. Prints where tag 1 and tag 2 are (x, y, z, yaw)
                                        #    in the world; move a tag by hand and watch the numbers follow. Ctrl-C when happy.
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23 ODOM=apriltag CAM_HEIGHT=4.0      # 2. the real thing
```

`make real ... ODOM=apriltag` starts, in one container: one `magisros` per Pluto (drone1 = the first address, drone2 = the second, ...),
the RealSense driver (colour stream only), the Isaac ROS detector, `tag_bridge` and `magis_mocap`, so `/droneK/odom` comes from the
camera while everything else is as with mocap. Then, in another terminal (`make dev`), start the controller, arm and fly exactly as in
simulation (next section, without `use_sim_time`).

| Option | What |
|---|---|
| `CAM_HEIGHT=4.0`, `CAM_XY="x y"`, `CAM_YAW=rad` | where the camera hangs over the world (default: 4 m above the origin, image up = +x) |
| `CALIB=path/to/camera_calibration.yaml` | your calibrated camera pose (`xyz`, `rpy`); default `~/.magis/sitl/camera_calibration.yaml` if it exists; wins over `CAM_HEIGHT` ([format](src/magis_apriltag/README.md#4-camera-pose-your-calibration-file)) |
| `CAM_RES=1280x720x30`, `CAM_SERIAL=<serial>` | colour mode (a datasheet mode, others are refused), and which camera when several are plugged in |
| `TAG_SIZE=0.12` | the black square's edge in metres (must match what you printed) |
| `DETECTOR=cpu` | OpenCV detector instead of Isaac ROS: no GPU in Docker needed, slower and less precise |
| `ISAAC_BACKENDS=CPU` (default) / `CUDA` | the Isaac detector's backend; `CPU` was the accurate and reliable one in the tests |

Safety: **the camera must see a drone's tag all the time.** If it loses the tag for more than 0.3 s the controller releases the
sticks and the firmware only holds altitude; land it (`/droneK/land`) or disarm (`/droneK/arm false`, the kill switch). Test in the
simulation first (`make sim_with_camera N`), fly in a netted area with guarded props, and keep the drones inside the camera's view
(4.2 x 2.3 m at 4 m; higher sees more, but needs bigger tags). Troubleshooting:
[src/magis_apriltag/README.md](src/magis_apriltag/README.md#troubleshooting).

Does everything work? `make check` runs, headless and in one command, the unit tests, a closed-loop test of the position / velocity
controller (`cmd_pos`, `cmd_vel`) on the real firmware in Gazebo, and the camera pose estimation against Gazebo's truth, and gives one verdict.

How good is the camera odometry? See *How accurate is it?* above; `make eval` writes `position.png` (AprilTag vs Gazebo position), error graphs and `summary.md` to `~/.magis/sitl/eval/<time>/`
([details](src/magis_apriltag/README.md#9-evaluation-camera-odometry-against-gazebo-ground-truth)).

The camera runs on the NVIDIA GPU, so these need `nvidia-container-toolkit` for Docker (`make sim_without_cam`
does not). The D435i's factory calibration is read from the device on the real camera, and the simulated
camera uses its nominal calibration. Full guide, calibration and troubleshooting:
[src/magis_apriltag/README.md](src/magis_apriltag/README.md).

## Fly a drone: arm, take off, rpty, land

Drone *K* lives in the namespace `/droneK` (simulation and real). Run these in a `make dev`
shell, with `make sim_without_cam N` or `make sim_with_camera N` (or `make real`) running in another terminal. Check first that
`ros2 topic echo /drone1/magisros/state` shows `connected: true` and `ok_to_arm: true`.

**1. Launch the controller in a new terminal, before taking off.** Open a third terminal
(`make dev` again, with the simulation still running) and start the position controller for the
drone. Leave it running. `take_off` starts it at once with a `cmd_pos` at the take-off point, so the drone goes
straight up and holds x, y and yaw from the first moment; without the controller the drone only hovers at
lift-off height and drifts.

```bash
# new terminal (make dev); simulation: use sim time. Real drone: leave use_sim_time out
ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true
```

**2. Arm.** Nothing takes off unless it is armed first.

```bash
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
```

**3. Take off** to a height in metres above the take-off point. The controller holds the take-off point from the first
moment (x, y and yaw; the lift-off only drives the throttle), so the drone goes straight up, then climbs to that height
and holds x, y, z and yaw. It is refused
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
| `odom` | `nav_msgs/Odometry` | feedback: world pose and velocity from `magis_mocap`: Gazebo truth (`make sim_without_cam`), the overhead camera + AprilTag (`make sim_with_camera`, `make real ODOM=apriltag`) or mocap on a real drone |
| `magisros/state` | `magisros_msgs/State` | FCU state: connected, armed, ok_to_arm, mode. The controller only acts while armed |

The newest of `cmd_pos` / `cmd_vel` selects the mode. Both are ignored unless the drone is armed
and `odom` is fresh. Details: [src/magis_control/README.md](src/magis_control/README.md).

Notes:
- The arm is cleared again after every disarm, on FCU link loss and at start-up, so call
  `/droneK/arm true` again before the next take-off.
- Several drones: use `/drone2/...`, `/drone3/...` and so on.
- `drone_command` (the Pluto keyboard teleop interface) is in the `pluto_compat` plugin, which
  is **off by default**. Turn it on with `make sim_without_cam 4 PLUGINS=sys_status,imu,altitude,battery,rc_io,command,pluto_compat`.
  Its `rc_aux4: 1500` can no longer arm; use the `arm` service.
- Details of every topic, service and parameter: [src/magisros/README.md](src/magisros/README.md).

| Folder | What |
|---|---|
| [`src/MagisV2`](src/MagisV2) | MagisV2 flight firmware (branch `feature/sitl`): builds for the Pluto and as SITL for your PC |
| [`src/magis_gazebo`](src/magis_gazebo) | Gazebo plugin, Pluto 1.2 model + hardware profile, worlds, `render_model.py` |
| [`src/magisros`](src/magisros) | ROS 2 ⇄ MSP bridge (pluto_ros2_package `plutonode` compatible), mocap odometry bridge |
| [`src/magis_apriltag`](src/magis_apriltag) | Overhead RealSense D435i + Isaac ROS AprilTag: tag detections to `/droneK/odom`, camera calibration, real-camera bench test |
| [`src/magis_control`](src/magis_control) | Position / velocity setpoint controller: `Twist` in, `rpty` sticks out |
| [`src/magis_bringup`](src/magis_bringup) | `make sim_without_cam`, `make sim_with_camera`, `make real`, the Docker image, Makefile, user guide, design docs |
| [`src/pluto_ros2_package`](src/pluto_ros2_package) | Pluto teleop and messages (`custom_msgs`, `plutodrone`, `plutoserver`), from DronaAviation/pluto_ros2_package |
