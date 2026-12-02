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
| `__init__.py` | Marks this directory as a Python package (empty) |

Supporting package files (one level up):

| File | Role |
|------|------|
| `setup.py` | Declares the four console scripts listed under **Running** |
| `package.xml` | ROS 2 package manifest (`ament_python`) |
| `launch/drone_comb.launch.py` | Starts `keyCommand` + `keyHandling` together |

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
