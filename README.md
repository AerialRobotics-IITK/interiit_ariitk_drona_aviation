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
make formation               # formation in simulation: asks shape, number of drones, start x,y (below)
```

**Full guide: [src/magis_bringup/README.md](src/magis_bringup/README.md)**: setup, the ROS
interface, real drones with mocap, tests, troubleshooting.

## Formation from random starts (`magis_formation`)

Fly 1–10 drones from wherever they stand into a **circle** or a **line**, neighbours **0.40 m** apart,
centred on (0, 0) at 1 m, without collisions (Hungarian + Murty assignment, straight-line paths at one
height, altitude layers 0.30 m apart only as a last resort, smooth minimum-jerk motion, live safety checks).

```bash
# simulation: you give the start x,y of every drone
make formation                                                    # asks shape, number, start x,y
make formation SHAPE=line SPAWN="-1.0,-1.2;1.0,-1.2;-1.0,1.2;1.0,1.2"  # same, no questions
make formation Z=althold PLOT=both GUI=false   # Z: direct (default) / althold, PLOT: swarm|drone|both|none

# real drones: the start positions come from mocap odometry (/droneK/odom)
make real FCU=...                                                 # terminal 1
ros2 launch magis_formation formation.launch.py count:=4 formation:=circle   # terminal 2 (make dev)
ros2 service call /formation/start std_srvs/srv/Trigger           # terminal 3 (make dev)
```

At the first lift-off a tracking window opens: for every drone the position and velocity error
between what the formation commands and what the drone does, and a top view of the whole formation
(`PLOT=drone|both|none` for the per-drone `magis_control` windows, both, or none).
In simulation `magis_control` also flies the height itself (`Z=direct`, manual throttle; `Z=althold`
leaves it to the firmware altitude hold): z error 0.3 cm RMS instead of 2.7 cm.

Details, parameters and the safety rules: [src/magis_formation/README.md](src/magis_formation/README.md).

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

| Folder | What |
|---|---|
| [`src/MagisV2`](src/MagisV2) | MagisV2 flight firmware (branch `feature/sitl`): builds for the Pluto and as SITL for your PC |
| [`src/magis_gazebo`](src/magis_gazebo) | Gazebo plugin, Pluto 1.2 model + hardware profile, worlds, `render_model.py` |
| [`src/magisros`](src/magisros) | ROS 2 ⇄ MSP bridge (pluto_ros2_package `plutonode` compatible), mocap odometry bridge |
| [`src/magis_control`](src/magis_control) | Position / velocity setpoint controller: `Twist` in, `rpty` sticks out |
| [`src/magis_formation`](src/magis_formation) | Formation (circle / line, 0.40 m apart) from random starts for 1–10 drones: C++ planner + `cmd_vel` executor, `make formation` |
| [`src/magis_bringup`](src/magis_bringup) | `make sim`, `make real`, Docker image, Makefile, user guide, design docs |
| [`src/pluto_ros2_package`](src/pluto_ros2_package) | Pluto teleop and messages (`custom_msgs`, `plutodrone`, `plutoserver`), from DronaAviation/pluto_ros2_package |
