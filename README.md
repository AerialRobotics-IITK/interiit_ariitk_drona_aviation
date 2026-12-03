# MagisV2 drone swarm (Drona Aviation / ARIITK)

This repository holds the software that flies up to four Pluto/Magis drones indoors in a 3 x 3 x 3 m room. A camera
above the room centre looks down at the floor. A detector finds the 6 cm ArUco marker on each drone, the EKF in
`ekf_fusion` computes each drone's position from the marker corners, and one C++ node, `magis_swarm_control`, flies
the swarm through take-off, formations, waves and landing. A lab motion-capture system can supply the positions
instead of the camera. The Gazebo simulation runs the same stack with up to ten drones. The software runs on ROS 2
Foxy and Gazebo 11 inside Docker (image `magis-sim:foxy`).

Further documentation:

* [`docs/SCRIPTS_USAGE.md`](docs/SCRIPTS_USAGE.md): every script and experiment in detail.
* [`docs/MOCAP_README.md`](docs/MOCAP_README.md): lab setup and the mocap link.
* [`localization/calibration/README.md`](localization/calibration/README.md): camera lens and pose calibration.
* [`swarm/magis_swarm_control/README.md`](swarm/magis_swarm_control/README.md): the controller, its states and its parameters.
* [`monitoring/web/README.md`](monitoring/web/README.md): the browser console.

## Repository layout

| Folder | Contents |
|---|---|
| `swarm/` | `magis_swarm_control` (controller node), `magis_swarm_common` (shared types and maths), `magis_bringup` (launch file for the real drones, design notes) |
| `control/` | `magis_low_level` (velocity, attitude and thrust loops), `magisros` (one ROS node per drone, MSP bridge), `pluto_ros2_package` |
| `localization/` | ArUco detection, camera driver, EKF (`ekf_fusion`), calibration, accuracy test (`localization_eval`), mocap receiver (`magis_mocap_udp`), experiments, tools |
| `safety/` | `magis_safety` (camera-view fence and ceiling, retreat, separation, take-off planning, safety monitor), `preflight` (start gates, drone check) |
| `monitoring/` | `web/` (browser console), `analysis/` (recording, plots), `debug/` (live checks) |
| `sim/` | `magis_gazebo` (models, worlds), `magis_sim` (launch), `MagisV2` (firmware and SITL), `tests/` (empty) |
| `config/` | every YAML file of the stack; the ROS package `magis_config` |
| `docker/` | `Makefile`, `mk/`, and the run scripts in `scripts/` |
| `logs/` | output of runs, not committed (see `logs/README.md`) |
| `docs/` | guides and manuals |
| `report/` | the two PDF reports (empty placeholder files) |
| `.github/`, `.claude/` | CI workflow; project notes for Claude Code |

## Setup and tests

```bash
make docker   # builds the image magis-sim:foxy (WITH_ISAAC=0 builds the simulation-only image)
make build    # colcon build; repeat after every pull and after editing a YAML file the nodes read
make test     # pytest and gtest suites
```

The console tests run with `monitoring/web/run.sh test` (Node.js and Python 3 with PyYAML, no Docker). On pull requests
and pushes to `main`, `.github/workflows/ci.yml` runs two jobs: `build-and-test` (`make docker WITH_ISAAC=0`,
`make build`, `make test`) and `console-tests`.

## Running in simulation

The simulation uses Gazebo with a simulated camera. No ground-truth position reaches the controller; positions come
from the detector and the EKF, as on the real drones. Start it from the repository root, one command per terminal:

```bash
./docker/scripts/swarm_up.sh gazebo_camera 1,2,3,4   # Gazebo, room, camera, detector, drones, EKF
./docker/scripts/swarm_controller.sh                 # the swarm controller
./docker/scripts/swarm_commands.sh                   # one tmux pane per command
```

`swarm_up.sh` starts each step after the topics of the previous step are flowing. When they do not appear within
`GATE_TIMEOUT` (120 s by default), it starts no further step and shows `STOPPED at <step>` in a red status line, with
the log under `logs/system/`. Its drone list takes numbers from 1 to 10 in Gazebo and from 1 to 4 for the real drones. `swarm_commands.sh` has
one pane per command; type the arguments and press Enter. `./docker/scripts/swarm_up.sh stop` closes the session, and
`make stop` stops every magis container.

`swarm_up.sh` runs with `ROS_DOMAIN_ID=21`. To look at topics, use `ROS_DOMAIN_ID=21 make dev`; ROS on the host does
not know the project's message types.

### Commands

A command is accepted only in the state shown. Words are not case sensitive.

| Command | Accepted in | Result |
|---|---|---|
| `ARM` | PREFLIGHT, all drones READY_DISARMED | ARMED |
| `TAKEOFF [height]` | ARMED | HOVER. Height in m, 0.60 to 1.25; the default is `mission.takeoff_height`, 1.0 |
| `FORMATION <n> circle [radius]` | HOVER | HOVER. Radius in m |
| `FORMATION <n> line [gap] [angle]` | HOVER | HOVER. Gap in m, centre to centre; angle in degrees from +x, counter-clockwise (0 along x, 90 along y) |
| `WAVE [k [v]]` | HOVER, after a line (linear wave) or a circle (circular wave) | HOVER. `k` and `v` change the wave shape and speed (1 is the YAML value) |
| `WAVE bob [height] [s_per_cycle] [cycles]`, `WAVE circle [radius] [s_per_lap] [laps]` | HOVER, exactly one drone in the air | HOVER |
| `GOTO <drone> <x> <y> <z>`, `GOTO <drone a> <drone b>` | HOVER | HOVER. One drone flies to the point, or to where drone b is |
| `LAND` | HOVER | LANDED |
| `STOP` | during a formation or wave | HOVER |
| `STATUS` | any state | prints the state of every drone |
| `KILL [id]` | any state | cuts the motors of drone `id`, or of all drones; the drones fall |

`FORMATION` needs `n` of at least 2. A command that arrives during a formation or a wave, other than `STOP`, `KILL`
and `STATUS`, waits in a queue and runs when the swarm is back in HOVER. The two tasks are:

```
ARM, TAKEOFF, FORMATION 4 line, WAVE, LAND
ARM, TAKEOFF, FORMATION 4 circle, WAVE, LAND
```

With `mission.script_enabled: true` in `config/swarm/mission.yaml`, the controller runs the list `mission.script` by
itself (by default ARM, TAKEOFF, a 4-drone line, WAVE, a 4-drone circle, WAVE, LAND). Wave settings are in
`config/swarm/wave_parameters.yaml`.

### Behaviour of the controller

Take-off. `TAKEOFF` plans all drones at once and logs the plan as a table. Two drones closer than 0.40 m on the floor
(`takeoff_stagger.min_gap_xy` in `config/safety/safety.yaml`) never lift off in the same wave. Each wave except the last
climbs to 0.40 m, moves sideways to a free spot inside the camera view and then climbs to the take-off height; the last
wave climbs straight up. When no wave order has a plan within 2 s, the controller logs a warning and switches to the
earlier scheme (`takeoff_stagger.mode: shift_late`), which plans each later wave just before it lifts off. `TAKEOFF` is
refused below 0.60 m, above 1.25 m, when a drone has an open fault, or when the swarm is not ARMED.

Line direction. A line goes along +x by default (`formation.line_axis` in `config/swarm/high_level_controller.yaml`).
For the real camera at height h below it, the view extends about 0.70 h either side of its centre along x and 0.40 h
along y. `FORMATION` is refused when its slots would be closer than the planner allows or outside the usable view.

Boundary. In the camera experiments the edge of the camera view is the only boundary; the arena box is off
(`swarm.arena_enabled: false` in `config/safety/arena.yaml`). Starting 0.35 m inside the edge, a drone is pushed back
toward the centre. The ceiling is at 1.60 m (`camera_view.ceiling.z`): the downward push starts at 1.25 m, and a drone
that stays above 1.60 m for 1.0 s is landed at once. With the mocap there is no camera view, so no boundary applies
unless `swarm.arena_enabled` is set to true.

Controller screen. `swarm_controller.sh` shows one block per drone: odometry age, whether the camera sees the marker,
radio link, battery, distance to the edge of the view, nearest drone and error to the target. A flight log lists the
events by phase. Yellow and red thresholds are in `config/monitoring/monitor.yaml`; the screen only displays and does
not change the flight.

## Running on the real drones

The scripts are the same as in simulation; only the experiment name changes. `<drones>` is a comma-separated list such
as `1,3`.

| Experiment | Command | Position source |
|---|---|---|
| camera | `./docker/scripts/swarm_up.sh real_camera <drones>` | roof camera and EKF |
| mocap | `./docker/scripts/swarm_up.sh real_mocap <drones>` | lab mocap |
| camera flight, mocap recorded | `./docker/scripts/swarm_up.sh real_mocap_camera <drones>` | roof camera and EKF; the mocap is only recorded for the analysis |
| accuracy test, no flight | `./docker/scripts/swarm_up.sh vision_test <drones>` | camera and mocap compared |

Then start `swarm_controller.sh` and `swarm_commands.sh` as in the simulation. Before a flight:

* Drone addresses are in `config/drones.yaml`. `make drones_check` tests every enabled drone.
* The camera experiments read the camera pose from `config/localization/calibration/cameras_calibrated.yaml`, which the
  calibration procedure produces (`make calibrate`, see the calibration README). `real_camera` falls back to the
  nominal pose with a warning when the file is missing.
  `real_mocap_camera` refuses to start without it and without `cameras_mocap.yaml` (`make mocap_extrinsics`).
* The camera driver (`mode: auto` in `config/localization/camera_driver/camera_driver.yaml`) uses the Jetson camera when
  its UDP frames arrive on port 5600 within 3 s, and a USB camera otherwise. `MODE=usb` or `MODE=udp` forces one.
* The mocap experiments need the lab PC sender described in `docs/MOCAP_README.md`.
* Keep the `KILL` pane of `swarm_commands.sh` ready. `KILL` cuts the motors.

## Console and recordings

`monitoring/web/run.sh` opens a tmux session and a web page on port 8000 that starts the same scripts. The page has a
start screen, pre-flight checks, a flight screen with every command and its key, and a flight report. `run.sh stop`
stops everything it started.

Every `swarm_up.sh` run is recorded in `logs/<simulation|hardware>/<experiment>/<time>/` (`bag`, `run.txt`, `params`,
`plots`). `./docker/scripts/analyze.sh <experiment>` draws the plots: set point against actual position, commanded
against actual attitude, the distance between drones, and, where the mocap was recorded, the camera estimate against
the mocap.

## Status

Not implemented: the end-to-end task tests (`sim/tests/`), the Airlink run scripts and dependency list
(`docker/scripts/airlink/`, `docker/requirements/`), and the two PDF reports in `report/` (the files are empty).

The planned take-off, the camera-view ceiling and the camera velocity in the EKF were added on 2 Dec 2026. Their
commit messages report unit tests, simulation and replay. No real flight with them is recorded in the repository.
Open problems from earlier take-off runs on the real drones (roll kick at spin-up, attitude estimate of the flight
controller) are listed in [`docs/TAKEOFF_INVESTIGATION.md`](docs/TAKEOFF_INVESTIGATION.md).
