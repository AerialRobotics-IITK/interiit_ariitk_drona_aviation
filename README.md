# Drona Aviation / ARIITK: MagisV2 drone swarm

Up to four Pluto/Magis drones fly indoors in a 3 x 3 x 3 m room. One camera looks down over the room centre and finds
the ArUco marker on each drone; an EKF turns the marker corners into a position; one C++ node (`magis_swarm_control`)
flies the swarm. ROS 2 Foxy, Gazebo 11, everything runs in Docker (image `magis-sim:foxy`).

This page is the quick start. The long guide is [`docs/SCRIPTS_USAGE.md`](docs/SCRIPTS_USAGE.md); the lab setup and the
mocap are in [`docs/MOCAP_README.md`](docs/MOCAP_README.md); the camera (lens and pose) is in
[`localization/calibration/README.md`](localization/calibration/README.md).

## Where things are

| Folder | What |
|---|---|
| `swarm/` | the swarm controller (`magis_swarm_control`, `magis_swarm_common`) and `magis_bringup` (launch files, docs) |
| `control/` | the low level cascade (`magis_low_level`), `magisros` (one ROS node per drone, MSP bridge), `pluto_ros2_package` |
| `localization/` | ArUco detection, camera driver, EKF, calibration, accuracy test, mocap receiver, experiments, tools |
| `safety/` | camera-view fence, retreat, separation, take-off stagger, safety monitor (`magis_safety`), pre-flight checks |
| `monitoring/` | `web/` (the browser console), `analysis/` (recording, plots), `debug/` (live checks) |
| `sim/` | Gazebo models and worlds (`magis_gazebo`), simulation launch (`magis_sim`), firmware + SITL (`MagisV2`), `tests/` (empty for now) |
| `config/` | every YAML of the stack: the ROS package `magis_config` |
| `docker/` | the Makefile (`docker/Makefile`, `docker/mk/`), the run scripts (`docker/scripts/`), `scripts/airlink/` (empty for now) |
| `logs/` | everything a run writes (nothing is committed, see `logs/README.md`) |
| `docs/`, `report/` | guides and manuals; the two reports (empty placeholders) |

## Set up

```bash
make docker             # once: builds the image (WITH_ISAAC=0 for the simulation-only image)
make build              # colcon build of the workspace (run again after every pull and after a YAML change that the nodes read)
make test               # unit tests (pytest, gtest)
```

## Run in simulation (Gazebo, simulated camera, no ground truth)

Three terminals, from the repository root:

```bash
./docker/scripts/swarm_up.sh gazebo_camera 1,2,3,4    # Gazebo, room, camera, detector, drones, EKF; wait for its READY bar
./docker/scripts/swarm_controller.sh                  # the swarm controller
./docker/scripts/swarm_commands.sh                    # one pane per command
```

Type into the command panes, each one after the swarm has reached the state before it:

| Command | Needs | Ends in |
|---|---|---|
| `ARM` | all drones ready | ARMED |
| `TAKEOFF` (or a height, e.g. `1.0`) | ARMED | HOVER |
| `FORMATION 4 line` / `FORMATION 4 circle` | HOVER | HOVER |
| `WAVE` | a line (linear wave) or a circle (circular wave) | HOVER |
| `LAND` | HOVER | LANDED |
| `STOP` | stops the move in progress | HOVER |
| `GOTO <drone> <x> <y> <z>` | HOVER | HOVER |
| `STATUS` | any time | prints every drone's state |
| `KILL [id]` | any time | disarms one drone or all |

The sequence of the two tasks:

* line + wave: `ARM`, `TAKEOFF`, `FORMATION 4 line`, `WAVE`, `LAND`
* circle + wave: `ARM`, `TAKEOFF`, `FORMATION 4 circle`, `WAVE`, `LAND`

`mission.script_enabled: true` in `config/swarm/mission.yaml` runs the list `mission.script` by itself. The wave
settings are in `config/swarm/wave_parameters.yaml`. Stop everything with `./docker/scripts/swarm_up.sh stop`
(or `make stop`).

## Run on the real drones

The same three scripts with another experiment name. `<drones>` is a list such as `1,3`.

| Experiment | Command | Position from |
|---|---|---|
| camera | `./docker/scripts/swarm_up.sh real_camera <drones>` | roof camera + ArUco |
| mocap | `./docker/scripts/swarm_up.sh real_mocap <drones>` | lab mocap |
| camera flies, mocap recorded | `./docker/scripts/swarm_up.sh real_mocap_camera <drones>` | roof camera (mocap is for the analysis) |
| accuracy test, no flight | `./docker/scripts/swarm_up.sh vision_test <drones>` | compares camera and mocap |

Then `./docker/scripts/swarm_controller.sh` and `./docker/scripts/swarm_commands.sh` as in the simulation. Before a
camera flight the camera pose must be calibrated (`config/localization/calibration/cameras_calibrated.yaml`,
`make calibrate`; see the calibration README). Drone addresses are in `config/drones.yaml`; `make drones_check` tests
them. Keep a `KILL` pane ready.

## Browser console

`monitoring/web/run.sh` starts the same scripts from a web page (start screen, pre-flight checks, flight screen with every
command and its key, flight report). Details: [`monitoring/web/README.md`](monitoring/web/README.md).

## Analysis

Every test of `swarm_up.sh` is recorded into `logs/<simulation|hardware>/<case>/<time>/`.
`./docker/scripts/analyze.sh <case>` draws the plots into its `plots/` folder.

## Not in place yet

* the end-to-end task tests (`sim/tests/`, line + wave and circle + wave), and
* the Airlink run scripts and the dependency list (`docker/scripts/airlink/`, `docker/requirements/`).
