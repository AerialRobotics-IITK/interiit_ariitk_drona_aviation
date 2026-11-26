# Running the swarm with the tmux scripts

Three scripts run every use case. They call the normal `make` commands, so nothing else changes.

| Script | Run it in | What it does |
|---|---|---|
| `./swarm_up.sh` | terminal 1 | starts the sensors and drones step by step, with a live topic checklist |
| `./swarm_controller.sh` | terminal 2 | starts the swarm controller, with a status screen and one pane per drone |
| `./swarm_commands.sh` | terminal 3 | one pane per command: type the values, press Enter |

> **Tested:** only the Gazebo use case, without the Gazebo window. The real camera, real mocap and vision test use
> cases have **not** been run with these scripts. Try them with the propellers off first.

## Contents

* [Set up once](#set-up-once)
* [Gazebo simulation](#gazebo-simulation)
* [Real drones with the camera](#real-drones-with-the-camera)
* [Real drones with the mocap](#real-drones-with-the-mocap)
* [Vision accuracy test](#vision-accuracy-test)
* [swarm_up.sh](#swarm_upsh)
* [swarm_controller.sh](#swarm_controllersh)
* [swarm_commands.sh](#swarm_commandssh)
* [Using tmux](#using-tmux)
* [Logs and looking at topics](#logs-and-looking-at-topics)
* [Problems](#problems)

## Set up once

You need Docker and tmux (`sudo apt install tmux`). Run all commands from the repository root.

```bash
make docker      # build the image, once
make build       # build the workspace; run it again after pulling or merging
```

## Gazebo simulation

```bash
# terminal 1: wait for the green READY bar
./swarm_up.sh gazebo 2

# terminal 2: wait until every drone shows READY_DISARMED
./swarm_controller.sh

# terminal 3
./swarm_commands.sh
```

Fly from the command panes. Wait for each state in the swarm status pane before the next step.

| Step | Pane | Type | Wait for |
|---|---|---|---|
| 1 | `ARM` | Enter | `ARMED` |
| 2 | `TAKEOFF` | Enter, or a height such as `1.0` | `HOVER` |
| 3 | `FORMATION` | `2 line` (or `2 circle`) | `HOVER` |
| 4 | `WAVE` | Enter | `HOVER` |
| 5 | `LAND` | Enter | `LANDED` |

Stop everything:

```bash
./swarm_up.sh stop
```

Options:

```bash
./swarm_up.sh gazebo 4                    # four drones
./swarm_up.sh gazebo 2 GUI=false          # no Gazebo window
./swarm_up.sh gazebo 2 SPACING=0.7        # metres between drones at the start (default 0.6)
./swarm_up.sh gazebo 2 ROS_DOMAIN_ID=37   # another ROS domain (default 21)
```

With four drones a line formation is likely to fail: it runs along y by default, and its end drones reach the edge of
the camera's view. Setting `line_axis: x_axis` in `src/magis_swarm_control/config/high_level_controller.yaml` should
help (not tested).

## Real drones with the camera

Before the first run: calibrate the camera (`calibration/SETUP.md`), enter the drones in
`src/magis_bringup/config/drones.yaml`, join their router and check them:

```bash
make drones_check
```

Then:

```bash
./swarm_up.sh camera          # camera + detector, drones, position filter
./swarm_controller.sh
./swarm_commands.sh
```

```bash
./swarm_up.sh camera IDS=1,3              # only these drones (ArUco ids)
./swarm_up.sh camera MODE=browser         # a browser webcam: open http://localhost:8080 and press Start
./swarm_up.sh camera CAM_DEVICE=/dev/video4
./swarm_up.sh camera TOF=true             # also use the ToF range, if the drone publishes it
```

## Real drones with the mocap

On the lab PC, start the sender (or use `rishabh_inter_iit.launch`):

```bash
rosrun mocap_qualisys ros1_udp_sender_pose_velocity.py _target_ip:=<this PC's IP> _bodies:="[cam, marker_1, pluto_1]"
```

The rigid body of drone K must be named `droneK` in `src/magis_bringup/config/real.yaml` (`body_names`). To check that
packets arrive, run `make mocap_probe` before starting. Then on this computer:

```bash
./swarm_up.sh mocap           # UDP receiver, drones
./swarm_controller.sh
./swarm_commands.sh
```

## Vision accuracy test

No flight and no controller. It compares the camera position with the mocap, for one drone (the first enabled one).

```bash
./swarm_up.sh vision          # mocap, camera, drone, position filter
./swarm_commands.sh           # panes: eval, record, runs, report, replay, mocap_extrinsics
```

| Pane | Type | Does |
|---|---|---|
| `record` | a run name, e.g. `calib` | records the inputs; `Ctrl-C` ends it |
| `mocap_extrinsics` | the calibration run | finds the camera pose in the mocap frame (once per camera position) |
| `eval` | a run name, e.g. `static_01` (add `PLOT=false` for no window) | live comparison; `Ctrl-C` ends it |
| `runs` | Enter | lists the runs |
| `report` | `latest`, a number or a name (add `SEGMENT=12:40`) | report of a run |
| `replay` | a recorded run (add `SET="key=value"`, `RATE=1.0`) | runs the recorded inputs again |

First time: `record` with the name `calib` while moving the plate under the camera for 60 to 120 s, then
`mocap_extrinsics` with that run, then restart with `./swarm_up.sh stop` and `./swarm_up.sh vision`.

## swarm_up.sh

```bash
./swarm_up.sh gazebo [N] | camera | mocap | vision    # choose the use case (also saves it, like make use)
./swarm_up.sh                                         # the saved use case
./swarm_up.sh stop                                    # stop everything, including the other two scripts
./swarm_up.sh help
```

Each step's `make` command is typed into its own pane, and only after the previous step's topics are flowing. The bar
at the bottom shows progress: yellow while starting, **green `READY`**, red if a step failed.

| Pane | Shows |
|---|---|
| step panes | start-up, then only changes, warnings and errors; `THIS STEP ENDED UNEXPECTEDLY` with its last lines if it dies |
| topic checklist | every needed topic as `true` / `false`; redrawn only when something changes |

To restart one step, click its pane, press `Ctrl-C`, then the up arrow and Enter (tested with the filter step only).
In Gazebo, restart everything if the camera or drones step has to be restarted.

| Setting | Default | Meaning |
|---|---|---|
| `ROS_DOMAIN_ID` | 21 | ROS domain of everything started |
| `GATE_TIMEOUT` | 120 | seconds to wait for a step's topics |
| `COUNT`, `SPACING`, `GUI` | 2, 0.6, true | Gazebo only |
| `IDS`, `FCU`, `MODE`, `CAM_DEVICE`, `TOF` | from the config files | real drones; passed to every `make` step |
| `NO_ATTACH=1` | off | create the tmux session without opening it |
| `FORCE=1` | off | `stop` without asking, with real drones connected |

## swarm_controller.sh

```bash
./swarm_controller.sh         # every drone that is running
./swarm_controller.sh 2       # Gazebo: drones 1 and 2.  Real: drone 2 only
./swarm_controller.sh 1,3     # real drones 1 and 3
./swarm_controller.sh stop
```

With **one drone** the controller runs directly in the terminal (`Ctrl-C` stops it). With **two or more**:

| Pane | Shows |
|---|---|
| swarm status (top left) | swarm state, formation stage, queued commands, a table of all drones, events |
| controller (top right) | the full controller output |
| one per drone (bottom) | state, fault, link, armed, battery, position, tracking error, its events |

Positions are in metres. Red means a fault, a lost link or no position.

For real drones it asks first if the automatic mission script (`mission.script_enabled`) is on, and before stopping.

## swarm_commands.sh

```bash
./swarm_commands.sh           # open
./swarm_commands.sh stop      # close the panes; everything else keeps running
```

| Pane | Type | Works when |
|---|---|---|
| `ARM` | Enter | all drones are `READY_DISARMED` |
| `TAKEOFF` | Enter or a height | `ARMED` |
| `FORMATION` | `<n> <circle\|line>` | `HOVER` |
| `WAVE` | Enter | `HOVER`, after a formation |
| `LAND` | Enter | `HOVER` (typed during a formation or wave it is queued) |
| `STOP` | Enter | stops the running move |
| `GOTO` | `<drone> <x> <y> <z>` or `<drone a> <drone b>` | `HOVER` |
| `STATUS` | Enter | any time |
| `KILL` | Enter = **all drones**, or a drone number | any time; motors cut, flying drones fall |

> **Enter sends at once, also to real drones.** There is no second question in `ARM`, `TAKEOFF` or `KILL`.

Each pane shows the controller's reply. `NOT SENT: no controller` means terminal 2 is not running. `Ctrl-C` clears
what you are typing, and the up arrow brings back earlier values.

To fly again after `KILL` or `LAND`, restart the controller. Restart the simulation too if a formation is refused:
drones can end closer together than they started.

## Using tmux

| Action | Keys |
|---|---|
| select a pane | click it, or `Ctrl-b` then an arrow key |
| scroll | mouse wheel (`q` to return) |
| zoom one pane, and back | `Ctrl-b z` |
| leave, everything keeps running | `Ctrl-b d` |
| open again | `tmux attach -t swarm`, `swarmctl` or `swarmcmd` |

Stop with the scripts rather than by closing the terminal window: closing it leaves everything running.

## Logs and looking at topics

| What | Where |
|---|---|
| full output of each start-up step | `~/.magis/logs/<use case>_<time>/` |
| controller output (two or more drones) | `~/.magis/logs/controller_<time>.log` |
| flight data per drone (CSV) | `flight_logs/<time>/` |
| vision test runs | `~/.magis/vision_tests/` |

Use the same ROS domain in any extra terminal:

```bash
make topics ROS_DOMAIN_ID=21
make hz T=/drone1/odom ROS_DOMAIN_ID=21
make echo T=/drone1/odom SEC=3 ROS_DOMAIN_ID=21
make view ROS_DOMAIN_ID=21        # camera picture with the detected markers
make dev ROS_DOMAIN_ID=21         # a ROS shell
```

Emergency stop without the command panes, inside that `make dev` shell:

```bash
ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: 'KILL'}"
```

## Problems

| Symptom | What to do |
|---|---|
| red bar `STOPPED at '<step>'` | read that pane and `gate_<step>.log`, fix it, `./swarm_up.sh stop`, start again |
| `already started` or `container ... is already running` | `./swarm_up.sh stop` (or `make stop`) |
| `the workspace is not built` | `make build` |
| controller: `... is not running` | start `./swarm_up.sh` and wait for `READY` |
| drones not `READY_DISARMED` after a controller restart | `./swarm_controller.sh stop`, start it again; if that fails, restart everything. Seen 2 times in 16 test restarts, cause unknown |
| commands have no effect | the ROS domains differ; leave `ROS_DOMAIN_ID` unset so the scripts detect it |
| formation refused: `two starts closer than d_safe` | restart the simulation, or use a larger `SPACING` |
| `ODOM_LOST` in a formation | a drone left the camera's view (about ±1.4 m in x, ±0.8 m in y at 1 m height) or the marker was missed |
| a newly started program receives nothing | stop everything with `./swarm_up.sh stop` and start again; this clears leftover shared-memory files |
