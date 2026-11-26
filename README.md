# Drona / ARIITK drone swarm: how to use it

This repository flies a small swarm (up to 4) of Pluto drones indoors. The drones find their position in one of two ways:
from the **mocap** (the lab's motion capture) or from a **camera** on the roof that sees an **ArUco marker** on each drone.

You start everything with a few short commands. This page tells you **which command to use, and what each one is for**.

## 1. The four experiments

Pick the one you want. The numbers at the end are **the drones you use today** (1 to 4).

| Experiment | Command | Where the position comes from | Does it fly? |
|---|---|---|---|
| Mocap test | `./swarm_up.sh real_mocap 1,2,3` | the mocap | yes |
| Real camera test | `./swarm_up.sh real_camera 1,3` | the roof camera + ArUco markers | yes |
| Gazebo test (simulation) | `./swarm_up.sh gazebo_camera 1,2` | the simulated camera | yes (simulated) |
| Vision test | `./swarm_up.sh vision_test 1,2` | camera, compared with the mocap | **no**, it only measures how good the camera position is |

Drone number K always means: ArUco marker K on the drone, the rigid body `pluto_K` in the mocap, the name `/droneK` in ROS.

## 2. Set up once

You need Docker and tmux (`sudo apt install tmux`). Run every command from the main folder of this repository.

```bash
make docker      # builds the Docker image (only once)
make build       # builds the code (again after every git pull)
```

## 3. The scripts: what is each one for?

Every experiment uses up to three terminals. Each terminal runs one script.

| Terminal | Script | What it is for |
|---|---|---|
| 1 | `./swarm_up.sh <experiment> <drones>` | **Starts everything** (camera, mocap, drones, ...) one step at a time. A step starts only after the one before it works. Shows a live checklist. |
| 2 | `./swarm_controller.sh` | **Starts the controller** that flies the drones. Shows the state of the swarm and of each drone. (Not used in the vision test.) |
| 2 | `./vision_compare.sh` | **Vision test only.** Shows live numbers: camera/EKF position against mocap position, one pane per drone. |
| 3 | `./swarm_commands.sh` | **Your buttons.** One pane per command (`ARM`, `TAKEOFF`, `LAND`, ...). You type, press Enter. In the vision test: `eval`, `record`, `report`, ... |
| any | `./swarm_up.sh stop` | **Stops everything.** |

Always start terminal 1 first and wait for the **green READY bar** at the bottom before you go on.

## 4. Choosing your drones

Write the drones of **today's experiment** after the experiment name: `1,2,3` or `1 2 3` or `drone1,drone2`.

* Use 1 to 4 drones, each one once.
* The address (IP) of each drone is in `src/magis_bringup/config/drones.yaml`. Only the drones you list are used; the others are left alone.
  Drones 2, 3 and 4 have **fake addresses** for now: write the real ones in.
* **Gazebo:** list the drones as a sequence starting from 1 (`1`, `1,2`, `1,2,3` or `1,2,3,4`).
* **The camera** is never in the list. The program finds the USB camera (C920) by its name by itself. You do not have to write `/dev/video4` or anything like it.
* The mocap may show more bodies than you listed. That is fine, they are simply ignored.

## 5. What does the checklist check?

The checklist (bottom-right pane of terminal 1) shows `true` when something works and `false` when it is missing.
The next step starts only when the checks of the step before are `true`. If something is missing, the bottom bar turns **red** and tells you
which drone is missing what.

| Experiment | What must work for every drone you listed |
|---|---|
| `real_mocap` | mocap position and speed of the drone; the drone's own data (connected, imu, attitude, altitude); the drone's position `/droneK/odom` |
| `real_camera` | the camera picture and the ArUco detection; the drone's own data; then the position from the EKF (the marker must be **in view of the camera**) |
| `gazebo_camera` | the same as `real_camera` |
| `vision_test` | mocap position and speed of the **camera** and of the drone; camera + detection; the drone's own data; the EKF position |

(EKF = the filter that mixes the camera, the drone's IMU and its attitude into one good position.)
The ToF sensor is switched off and optional.

## 6. How to run each experiment

### Gazebo (simulation): good first try, nothing can break

```bash
./swarm_up.sh gazebo_camera 1,2      # terminal 1, wait for the green READY bar
./swarm_controller.sh                # terminal 2, wait until every drone says READY_DISARMED
./swarm_commands.sh                  # terminal 3
```

Then fly with the command panes. After each command, wait for the state in the swarm pane:

| Step | Pane | You type | Wait for |
|---|---|---|---|
| 1 | `ARM` | Enter | `ARMED` |
| 2 | `TAKEOFF` | Enter (or a height like `1.0`) | `HOVER` |
| 3 | `FORMATION` | `2 line` (or `2 circle`) | `HOVER` |
| 4 | `WAVE` | Enter | `HOVER` |
| 5 | `LAND` | Enter | `LANDED` |

Extra options: `GUI=false` (no Gazebo window), `SPACING=0.7` (distance between drones at the start), `ROS_DOMAIN_ID=37` (another ROS domain).

### Real camera

Before the first time: calibrate the camera (`calibration/SETUP.md`), write your drones in `drones.yaml`, connect your laptop to the drones' WiFi,
and check them with `make drones_check`. Then the same three terminals as above, with `./swarm_up.sh real_camera 1,3`.

Options: `MODE=browser` (use a webcam in the browser), `TOF=true`.

### Real mocap

**On the lab PC** start the sender and say which drones you fly:

```bash
roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<IP OF THIS PC> drones:=1,2,3
```

Options: `camera:=false` (do not send the camera body), `marker:=false` (do not send the marker stand).
The sender always uses **six fixed places** in its message: camera, drone1, drone2, drone3, drone4, marker stand. A drone you did not list is
sent as empty, so drone K is always `drone K` on our side. The QTM names are `cam`, `pluto_1` ... `pluto_4`, `marker_1`
(if your QTM names are different, change them in `rishabh_inter_iit.launch`).

**On this PC:**

```bash
make mocap_probe                     # optional: check that the lab PC's packets arrive
./swarm_up.sh real_mocap 1,2,3       # terminal 1
./swarm_controller.sh                # terminal 2
./swarm_commands.sh                  # terminal 3
```

No lab PC at hand? This sends fake packets for all six bodies: `python3 src/magis_mocap_udp/lab_pc/udp_test_send.py 127.0.0.1 5555 60`.

### Vision test (how good is the camera position?)

The drones do **not** fly. Each drone carries its ArUco marker. The camera sees it, the EKF makes a position, and we compare that position with the
mocap position of **the same drone**. Every drone is compared on its own, never mixed with another.

```bash
./swarm_up.sh vision_test 1,2        # terminal 1: mocap, camera, drones, EKF. Wait for READY
./vision_compare.sh                  # terminal 2: live numbers, one pane per drone
./swarm_commands.sh                  # terminal 3: eval, record, runs, report, replay, mocap_extrinsics
```

* **Terminal 2** shows for each drone: position (x, y, z), speed (x, y, z) and orientation (quaternion x, y, z, w), from the EKF and from the mocap,
  and the difference `EKF - mocap`. These are just the latest values, for watching.
* **Terminal 3, pane `eval`:** type a name for the run (for example `static_01`). It compares camera detection, EKF and mocap, saves the
  numbers, and opens **one window per drone** with 9 plots: position x, y, z, speed x, y, z, and roll, pitch, yaw (in degrees). Use `PLOT=false` for no window.
* **Pane `record`** saves all inputs of a run, **`report`** makes an analysis of a run, **`replay`** plays a saved run again, **`runs`** lists the runs.
* The comparison is done in the **mocap frame**: the camera's position in the mocap frame is saved in `calibration/output/cameras_mocap.yaml`.
  The origin of each drone's mocap body is taken as the drone's position point. If it is somewhere else, write the shift into
  `truth.body_to_base_m` in `src/localization_eval/config/eval.yaml`.
* **First time only:** the camera's position in the mocap frame must be measured once. Use pane `record` (name it `calib`, move a marker plate under the
  camera), then pane `mocap_extrinsics`. Details: `calibration/README.md`.

## 7. Other useful commands

| Command | What it is for |
|---|---|
| `make camera_test` | **Only** the camera and the ArUco detection, nothing else. Opens a window with the topics and the camera picture with the detected markers. Needs no drones and no mocap. |
| `make start` | The same job as `swarm_up.sh`, but in **one** tmux window with the controller included. Choose the experiment first with `make use real-camera` (or `real-mocap`, `gazebo-camera`, `real-vision-test`). Drones: `make start IDS=1,3`. Use either `make start` **or** the three scripts, not both. |
| `make topics` | List all topics. |
| `make hz T=/drone1/odom` | How fast is a topic? |
| `make echo T=/drone1/odom SEC=3` | Print a topic for 3 seconds. |
| `make view` | Open the camera picture with the detected markers. |
| `make drones_check` | Are the drones reachable on the WiFi? |
| `make dev` | A shell inside the Docker container, with ROS ready. |
| `make help` | The list of all commands. |

Please look at topics with these `make` commands, **not** with plain `ros2 topic ...`: your own laptop does not know our message types.

## 8. How to stop

| What | Command |
|---|---|
| Everything started by the scripts | `./swarm_up.sh stop` (with real drones it asks first: **land and disarm them before!**) |
| Only the controller | `./swarm_controller.sh stop` |
| Only the command panes | `./swarm_commands.sh stop` |
| Only the comparison panes | `./vision_compare.sh stop` |
| Everything started by `make start` or `make camera_test` | `make stop` |
| One step | click its pane, press `Ctrl-C` once, wait up to 15 seconds |

Closing the terminal window does **not** stop anything. Always use a stop command.

## 9. tmux in 30 seconds

| You want to | Keys |
|---|---|
| select a pane | click it (or `Ctrl-b` and an arrow key) |
| scroll | mouse wheel (`q` to get back) |
| make one pane big, and small again | `Ctrl-b z` |
| leave but keep everything running | `Ctrl-b d` |
| come back | `tmux attach -t swarm` (other names: `swarmctl`, `swarmcmd`, `visioncmp`, `magis`, `magiscam`) |
| copy text | hold `Shift`, drag with the mouse, then `Ctrl+Shift+C` |

## 10. Where are the logs?

| What | Where |
|---|---|
| Output of every start-up step | `~/.magis/logs/<experiment>_<time>/` |
| Controller output | `~/.magis/logs/controller_<time>.log` |
| Flight data of every drone (CSV) | `flight_logs/<time>/` |
| Vision test runs | `~/.magis/vision_tests/` |

## 11. Problems and what to do

| What you see | What to do |
|---|---|
| Red bar `STOPPED at '<step>' ... Missing: drones drone2 (...)` | The bar says which drone and which topics. Check that drone (power, WiFi) or marker or mocap, then `./swarm_up.sh stop` and start again. More detail is in `~/.magis/logs/.../gate_<step>.log`. |
| `the drones are numbered 1 to 4`, `at most 4 drones`, `listed twice` | Fix your list: numbers 1 to 4, each one once. |
| `drone 3 is not in drones.yaml` | Add its entry (`aruco_id`, `ip`, `port`, `mac`) to `src/magis_bringup/config/drones.yaml`. |
| `gazebo: the drones must be a sequence from 1` | Use `1`, `1,2`, `1,2,3` or `1,2,3,4`. |
| Mocap check fails for a drone | Is the lab sender running with that drone in `drones:=...` and the right `target_ip`? Is the drone tracked in QTM? Try `make mocap_probe`. |
| EKF check fails | The drone's ArUco marker must be in view of the camera. The checklist shows which marker ids the camera sees. |
| `already started` or `container ... is already running` | `./swarm_up.sh stop` (or `make stop`). |
| `the workspace is not built` | `make build`. |
| Controller: `... is not running` | Start `./swarm_up.sh` and wait for READY. |
| A new program receives nothing | `./swarm_up.sh stop` and start again. This cleans leftover files. |
| Commands do nothing | The ROS domains differ. Do not set `ROS_DOMAIN_ID` yourself, the scripts find it. |
| Drones not `READY_DISARMED` after a controller restart | `./swarm_controller.sh stop` and start it again. If that fails, restart everything. (Seen 2 times in 16 restarts, cause unknown.) |
| Formation refused: `two starts closer than d_safe` | Restart the simulation, or use a bigger `SPACING`. |
| `ODOM_LOST` during a formation | A drone left the camera's view (about ±1.4 m in x and ±0.8 m in y at 1 m height), or its marker was missed. |

## 12. Which file is for what?

| File or folder | What it is for |
|---|---|
| `swarm_up.sh`, `swarm_controller.sh`, `swarm_commands.sh`, `vision_compare.sh` | The four scripts of section 3. |
| `src/magis_bringup/config/drones.yaml` | The drones: ArUco id, IP address, port, MAC. |
| `src/magis_bringup/config/real.yaml` | Settings of the real setup: names of the mocap bodies (`body_names`), camera and IMU settings. |
| `src/magis_bringup/profiles/` | The four experiments as files (which steps each one has). |
| `src/magis_bringup/scripts/start_gates.py` | The list of checks of each experiment (what must be `true` before the next step). |
| `src/magis_bringup/Makefile` | All the `make` commands. |
| `rishabh_inter_iit.launch` | Starts the sender on the **lab PC** (`drones:=1,2,3`). |
| `src/magis_mocap_udp/` | Sends the mocap data from the lab PC (`lab_pc/`) and receives it on this PC. |
| `src/aruco_detection/` | Finds the ArUco markers in the camera picture. |
| `src/camera_driver/` | Reads the USB camera. |
| `src/ekf_fusion/` | The EKF: camera + IMU + attitude become the drone's position. |
| `src/magisros/` | Talks to each real drone. |
| `src/magis_swarm_control/` | The controller: takeoff, formations, wave, landing, safety. |
| `src/localization_eval/` | The vision test: comparison with the mocap, plots, reports. |
| `src/magis_gazebo/` | The simulation: room, drone model, camera. |
| `calibration/` | How to calibrate the camera. |
| `docs/mocap/` | Detailed notes about the mocap part. |
| `CLAUDE.md` | Short notes for the coding assistant. |

More detail about one part: look at the `README.md` inside that folder of `src/`.
