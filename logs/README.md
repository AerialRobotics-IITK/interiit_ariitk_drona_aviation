# logs/

Everything a run writes lives here, and nothing in it goes to git (`.gitignore` keeps only this README and the
`.gitkeep` files that hold the folders). To share a test, send its folder.

| Folder | What | Written by |
|---|---|---|
| `simulation/gazebo_camera/<time>[_<name>]/` | one recorded Gazebo test: `bag/`, `run.txt`, `params/`, `plots/` | `./docker/scripts/swarm_up.sh gazebo_camera <drones> [RUN_NAME=<name>]`, plots by `./docker/scripts/analyze.sh gazebo_camera` |
| `hardware/<real_mocap\|real_camera\|real_mocap_camera\|vision_test>/<time>[_<name>]/` | the same for the tests with real drones | `./docker/scripts/swarm_up.sh <case> <drones>` |
| `simulation/flight/<time>/droneK.csv`, `hardware/flight/<time>/droneK.csv` | the controller's flight CSV per drone (one row per control tick while the drone is ACTIVE) | `swarm_control_node` (`debug.flight_log_dir`, `flight_log_dir:=` of `swarm_control.launch.py`) |
| `hardware/vision_tests/<name>_<date>/` | the accuracy runs of the vision positioning (`make eval`, `make record`, `make runs`, `make report`) | `localization_eval` |
| `hardware/bags/<name>_<time>/` | free recordings of `make bag` (also the ChArUco-board calibration bags) | `docker/mk/debug.mk` |
| `simulation/web/`, `hardware/web/` | flight reports saved from the web console (copy them here by hand: the page cannot write to the repo) | `monitoring/web` |
| `system/<profile>_<time>/` | the start-up logs of every step of `swarm_up.sh` (one file per step, gates, orchestrator) | `swarm_up.sh` |
| `system/controller_<time>.log` | the console log of the controller | `swarm_controller.sh` |
| `system/ros/` | the ROS 2 node logs of every container (`ROS_LOG_DIR`) | `docker/Makefile` (`DOCKER_RUN`) |

`gazebo_camera` is the only case under `simulation/`; every other case is hardware. `./docker/scripts/analyze.sh <case>` finds
the run of its case in the right place. The colcon build log is `log/` (no `s`) and is something else.
