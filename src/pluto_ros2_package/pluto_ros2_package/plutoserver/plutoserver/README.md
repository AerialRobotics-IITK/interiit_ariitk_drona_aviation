# plutoserver

ROS 2 package that provides the **ground-side helpers** for the Pluto
quadcopter:

- a `pluto_service` server that receives telemetry from the `plutodrone` driver,
- a keyboard node that turns key presses into an internal key code,
- a keyboard handler that turns those key codes into drone RC commands.

In short: `plutodrone` talks to the actual drone, `plutoserver` lets you
watch telemetry and fly it from your keyboard.

## Files

| File | Role |
|------|------|
| `key_command.py` | Reads the keyboard, publishes a numeric key code on `/input_key` |
| `key_handling.py` | Subscribes to `/input_key`, converts key codes into `PlutoMsg` on `/drone_command` |
| `PlutoServer.py` | `pluto_service` server that logs incoming telemetry and replies with RC values |
| `RequestData.py` | Second/experimental `pluto_service` server (same idea, prints telemetry) |
| `task1_mission.py` | Entry point that runs the Task 1 nodes together |
| `formations.py` | `formation_node`: shapes, Hungarian assignment, random starts / teleport |
| `trajectory.py` | `trajectory_node`: minimum-jerk paths, flatness mapping, CBF safety |
| `wave.py` | `wave_node`: travelling-wave setpoints after the formation is reached |
| `safety.py` | Layer-B CBF velocity filter used by the trajectory node |
| `__init__.py` | Marks this directory as a Python package (empty) |

Supporting package files (one level up):

| File | Role |
|------|------|
| `setup.py` | Declares the console scripts listed under **Running** |
| `package.xml` | ROS 2 package manifest (`ament_python`) |
| `launch/drone_comb.launch.py` | Starts `keyCommand` + `keyHandling` together |
| `launch/task1_mission.launch.py` | Full Task 1 simulation: Gazebo + SITL swarm + all mission nodes |

## How the pieces connect

```
Keyboard
   |
   v
key_command  --/input_key (Int16)-->  key_handling  --/drone_command (PlutoMsg)-->  plutodrone (PlutoNode)
                                                                                          |
                                                                                          v
                                                                                   drone over TCP
                                                                                          |
                                                                                          v
PlutoServer / RequestData  <---- pluto_service (PlutoPilot, telemetry request) ----  plutodrone
        |
        +---- response: rc_aux1 = 1800 (or rc_aux2 = 1500 for RequestData)
```

The drone driver (`plutodrone`) has **no telemetry publisher**. Instead it
*calls* the `pluto_service` service, putting telemetry in the **request** and
expecting RC channels in the **response**. That is why `plutoserver` runs a
service server: it is the place the driver sends telemetry to.

## `key_command.py` — keyboard → key code

Creates the `key_command` node, a publisher on `/input_key` (`std_msgs/Int16`),
and listens to the keyboard with `pynput`.

`on_press()` fires for every key press. It sends the key character (or the
special key name like `Key.up`) to `handle_key()`, which looks the value up in
`keyboard_control` and publishes the matching integer. Unknown keys publish
`80` (reset).

### Key map (`keyboard_control`)

| Key | Code | Meaning |
|-----|------|---------|
| `Key.up` | 10 | Forward |
| `Key.down` | 110 | Backward |
| `Key.left` | 30 | Left |
| `Key.right` | 40 | Right |
| `w` | 50 | Increase height |
| `s` | 60 | Decrease height |
| `Key.space` | 70 | Arm / disarm |
| `r` | 80 | Reset (also the fallback for unknown keys) |
| `t` | 90 | Toggle auto-pilot |
| `p` | 100 | (mapped, no handler) |
| `n` | 120 | (mapped, no handler) |
| `q` | 130 | Take off |
| `e` | 140 | Land |
| `a` | 150 | Yaw left |
| `d` | 160 | Yaw right |
| `+` | 15 | (mapped, no handler) |
| `1` / `2` / `3` / `4` | 25 / 30 / 35 / 45 | (mapped, no handler) |

`Key.esc` shuts ROS 2 down. The module-level `msg` string is a help banner
and is not printed by the code.

## `key_handling.py` — key code → RC command

Creates the `key_handling` node, subscribes to `/input_key`, and publishes
`custom_msgs/msg/PlutoMsg` on `/drone_command`.

It starts from a neutral command (all RC channels `1500`, `rc_aux4 = 1000`).
When a key code arrives, `identify_key()` calls the matching method:

| Key code | Action | Effect on `PlutoMsg` |
|----------|--------|----------------------|
| 70 | `arm()` / `disarm()` | toggles `rc_aux4` between 1500 and 1200 |
| 10 | `forward()` | `rc_pitch = 1600` |
| 110 | `backward()` | `rc_pitch = 1400` |
| 30 | `left()` | `rc_roll = 1400` |
| 40 | `right()` | `rc_roll = 1600` |
| 150 | `left_yaw()` | `rc_yaw = 1200` |
| 160 | `right_yaw()` | `rc_yaw = 1800` |
| 50 | `increase_height()` | `rc_throttle = 1800` |
| 60 | `decrease_height()` | `rc_throttle = 1300` |
| 80 | `reset()` | all sticks back to `1500` |
| 90 | auto-pilot | toggles `is_auto_pilot_on` (no publish) |
| 130 | `take_off()` | disarm → box arm → `command_type = 1` |
| 140 | `land()` | `command_type = 2` |

Notes: commands are **latched**, not continuously re-sent. A stick value
stays at its last value until another key changes it (`reset` centers it).
Arm state is read from `rc_aux4` (`1500` means armed).

## `PlutoServer.py` — telemetry service

Creates the node `pluto_service` and serves `pluto_service`
(`custom_msgs/srv/PlutoPilot`). For each request it logs:

- accelerometer `acc_x/y/z`, gyro `gyro_x/y/z`, magnetometer `mag_x/y/z`
- `roll`, `pitch`, `yaw`, `alt`, `battery`, `rssi`

and replies with `rc_aux1 = 1800`. All other response fields are left at 0.

## `RequestData.py` — alternative telemetry service

Very similar to `PlutoServer.py`, but implemented as a second node
(`pluto_receive_data`) that creates its own inner node (`drone_board_data`),
prints telemetry with `print()` instead of the ROS logger, and replies with
`rc_aux2 = 1500`.

Because both files register the **same service name** (`pluto_service`),
run only one of them at a time.

## `PlutoPilot` service (from `custom_msgs`)

Request (drone → server, this is telemetry):

```
int32 roll, pitch, yaw
float32 acc_x, acc_y, acc_z
float32 gyro_x, gyro_y, gyro_z
float32 mag_x, mag_y, mag_z
float32 alt, battery
int32 rssi
```

Response (server → drone, this is RC output):

```
int64 rc_roll, rc_pitch, rc_yaw, rc_throttle
int64 rc_aux1, rc_aux2, rc_aux3, rc_aux4
```

## Running

Build and source the workspace first:

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

Start telemetry server (choose one):

```bash
ros2 run plutoserver plutoserver       # or: plutoserver.RequestData via plutoserver/plutoreceivedata
ros2 run plutoserver plutoreceivedata
```

Start keyboard control:

```bash
ros2 run plutoserver keyCommand   # terminal 1: capture keys
ros2 run plutoserver keyHandling  # terminal 2: translate to drone commands
```

Or launch both keyboard nodes together:

```bash
ros2 launch plutoserver drone_comb.launch.py
```

Then start the driver in another terminal:

```bash
ros2 run plutodrone plutonode
```

## Autonomous Task 1 mission — formation shapes

Task 1 is split into independently runnable nodes. `task1_mission`
runs all of them in one process, so a single launch starts the whole mission.

```
formation_node  --/formation/targets (PoseArray)-->  trajectory_node
   shape + Hungarian assignment                         minimum-jerk + CBF
                                                             ^
                              wave_node --/formation/wave_targets (30 Hz)
                              travelling wave after the formation is reached
```

### `formation_node` — where every drone should go

1. samples random `(x, y)` start positions inside the arena,
2. teleports the Gazebo models there (`/gazebo/set_entity_state`),
3. waits for the drones to settle, reads `/droneK/odom`,
4. builds the requested shape (`line`, `circle`, `square`, `grid`),
5. assigns drones to slots with the Hungarian algorithm, minimizing
   `sum ||p_start - p_slot||^2` (short, non-crossing trajectories),
6. publishes one target per drone on `/formation/targets`
   (`geometry_msgs/PoseArray`, transient-local) and status on
   `/formation/status`.

Run it alone against an already running simulation:

```bash
ros2 run plutoserver formation_node --ros-args -p count:=4 -p shape:=circle
ros2 topic echo /formation/targets
```

### `trajectory_node` — how every drone gets there

For each drone it plans a rest-to-rest **minimum-jerk quintic**

```
s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5,   tau = t / T
```

with `v(0) = v(T) = 0`, `a(0) = a(T) = 0`. The duration is chosen from the
peak bounds `|v|_peak = 1.875 d / T` and `|a|_peak = 5.7735 d / T^2`, then
multiplied by `duration_safety`, so the executed trajectory stays under
`v_max` / `a_max`.

The minimum-jerk acceleration is mapped through differential flatness:
roll/pitch come from the horizontal acceleration, collective throttle from
the vertical component. A cascaded `position -> velocity -> acceleration`
loop closes the outer loop on `/droneK/odom`.

A CBF velocity filter (`safety.py`) runs every tick. For each pair inside
`sensing_radius` it enforces

```
h = ||p_i - p_j||^2 - d_safe^2
hdot + gamma * h >= 0
```

by reciprocally projecting the requested velocities apart. This is Layer B;
the ORCA/BVC predictive layer and the full HOCBF QP are the next step.

Run it alone if another node publishes `/formation/targets`:

```bash
ros2 run plutoserver trajectory_node --ros-args -p count:=4
```

### `wave_node` — make the formation move like a wave

`wave_node` waits until every drone has reached its slot, then publishes
`geometry_msgs/PoseArray` setpoints on `/formation/wave_targets` at 30 Hz.
The vertical offset is

```
dz_i(t) = A * env(t) * sin(2*pi*f*t - i*phase_step)
```

where `env(t)` is a smoothstep ramp, so the wave starts exactly at the
formation with no position jump. `phase_step` defaults to `2*pi/count`, so
the crest travels along the line (a classic sequential wave).

The trajectory node must run in wave mode to track this stream:

```bash
ros2 run plutoserver trajectory_node --ros-args -p motion:=wave -p count:=4
ros2 run plutoserver wave_node --ros-args \
  -p wave_amplitude:=0.35 -p wave_frequency:=0.3 -p wave_phase_step:=1.57
```

`wave_node` automatically reduces `wave_frequency` if `A*omega` or
`A*omega^2` would exceed `v_max` / `a_max`.

To stop the wave and return to the formation:

```bash
ros2 service call /wave/stop std_srvs/srv/Trigger
make wave-stop                 # same thing, short-hand
```

The node republishes the base slots and stops the stream; the trajectory
node flies back to the assigned formation. You can also make the wave
self-terminating with `-p wave_duration:=20.0`. If the wave node is killed
with Ctrl-C, the trajectory node notices the stale stream after 0.5 s and
also falls back to the base formation.

The default shape is a line along X: 4 drones at 1.2 m spacing sit at
`x = -1.8, -0.6, +0.6, +1.8`, all at `z = 1.5` m. Use `shape:=circle` for a
ring, `shape:=square` for four corners, `shape:=grid` for a matrix.
`line_axis:=y` turns the line, `line_z_spacing` makes it diagonal.

```bash
# easiest: Gazebo + 4 drones + Task 1
make build          # once, after pulling these changes
make task1 4
make task1 4 SHAPE=circle
make task1 4 MOTION=wave                 # formation, then a travelling wave
make task1 4 MOTION=wave SHAPE=circle
make task1 4 GUI=false SHAPE=square

# or straight from a sourced workspace
ros2 launch plutoserver task1_mission.launch.py count:=4
ros2 launch plutoserver task1_mission.launch.py count:=4 shape:=circle
ros2 launch plutoserver task1_mission.launch.py count:=4 motion:=wave
ros2 launch plutoserver task1_mission.launch.py motion:=wave wave_amplitude:=0.4
ros2 launch plutoserver task1_mission.launch.py count:=6 gui:=false shape:=grid
ros2 launch plutoserver task1_mission.launch.py line_axis:=y line_spacing:=1.5

# the nodes individually (e.g. on already running sim or real drones)
ros2 run plutoserver formation_node --ros-args -p count:=4 -p shape:=circle -p teleport:=false
ros2 run plutoserver trajectory_node --ros-args -p count:=4
ros2 run plutoserver trajectory_node --ros-args -p count:=4 -p motion:=wave
ros2 run plutoserver wave_node --ros-args -p count:=4 -p wave_amplitude:=0.35
```

Useful parameters:

| Parameter | Default | Node | Meaning |
|-----------|---------|------|---------|
| `count` | `4` | all | Number of drones (`/drone1` .. `/droneN`) |
| `shape` | `line` | formation | `line`, `circle`, `square`, `grid` |
| `seed` | `-1` | formation | Random seed; `-1` picks new start positions every run |
| `arena_size` | `8.0` | formation | Arena side length (m); `mocap_arena` is 8 x 8 m |
| `arena_margin` | `0.6` | formation | Keep-out distance from the arena walls |
| `min_start_separation` | `1.2` | formation | Minimum distance between random start positions |
| `random_starts` | `true` | formation | Randomize the start positions |
| `teleport` | `true` | formation | Move Gazebo models to the random starts |
| `formation_z` | `1.5` | formation | Formation altitude (m) |
| `line_axis` | `x` | formation | `x` or `y` |
| `line_spacing` | `1.2` | formation | Distance between neighbours on a line (m) |
| `line_center_x` / `line_center_y` | `0.0` / `0.0` | formation | Line centre |
| `line_z_spacing` | `0.0` | formation | Extra height per line slot (`0` = flat) |
| `circle_radius` | `1.5` | formation | Circle radius (m) |
| `circle_center_x` / `circle_center_y` | `0.0` / `0.0` | formation | Circle centre |
| `circle_start_angle` | `0.0` | formation | Angle of the first slot (rad) |
| `formation_min_spacing` | `1.0` | formation | Minimum neighbour spacing on a circle |
| `square_spacing` | `2.0` | formation | Side length for `shape:=square` |
| `grid_spacing` | `1.2` | formation | Spacing for `shape:=grid` |
| `v_max` | `2.5` | trajectory | Maximum speed (m/s), 2.0–3.5 |
| `a_max` | `2.0` | trajectory | Maximum acceleration (m/s^2) |
| `duration_safety` | `1.3` | trajectory | Minimum-jerk duration safety factor |
| `min_duration` | `1.5` | trajectory | Minimum trajectory duration (s) |
| `safety_enabled` | `true` | trajectory | Enable the CBF velocity filter |
| `d_safe` | `1.0` | trajectory | Preferred inter-drone distance (m) |
| `sensing_radius` | `4.5` | trajectory | Neighbour radius for the filter (m) |
| `cbf_gamma` | `1.5` | trajectory | CBF class-K gain |
| `land_at_end` | `false` | trajectory | Land after hovering in formation |
| `motion` | `formation` | trajectory/wave | `formation` (hover) or `wave` |
| `wave_amplitude` | `0.35` | wave | Vertical wave amplitude (m) |
| `wave_lateral_amplitude` | `0.0` | wave | Lateral y-sway amplitude (m) |
| `wave_frequency` | `0.30` | wave | Wave frequency (Hz) |
| `wave_phase_step` | `2*pi/count` | wave | Phase offset per drone (rad) |
| `wave_ramp_time` | `3.0` | wave | Smooth wave onset (s) |
| `wave_start_delay` | `2.0` | wave | Wait after arrival before waving (s) |
| `wave_duration` | `0.0` | wave | Wave length (`0` = until stopped) |
| `wave_arrival_tolerance` | `0.35` | wave | Slot-arrival tolerance (m) |

The random start positions use Gazebo's `/gazebo/set_entity_state` service.
The `mocap_arena` and `magis_empty` worlds load `libgazebo_ros_state.so` for
this. On real drones use `teleport:=false` (or `random_starts:=false`).

## Quick troubleshooting

- **Keyboard does nothing** — `key_command` needs a real keyboard focus and
  the `pynput` dependency; run it from a terminal, not a headless session.
- **Service call fails** — no `pluto_service` server is running. Start
  `PlutoServer` / `RequestData` before `plutonode`.
- **Both services seem broken** — do not run `PlutoServer` and `RequestData`
  at the same time; they use the same service name.
- **Keys mapped but ignored** — codes `15`, `25`, `35`, `45`, `100`, `120`
  are published by `key_command` but have no branch in `key_handling`.
- **Drone not reachable** — the driver expects the drone Wi-Fi network
  (`192.168.4.1:23`); see the `plutodrone` README.
