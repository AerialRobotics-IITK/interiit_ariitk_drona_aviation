# Drona / ARIITK drone swarm: how to use it

This repository flies a small swarm (up to 4) of Pluto drones indoors. The drones find their position in one of two ways:
from the **mocap** (the lab's motion capture) or from a **camera** on the roof that sees an **ArUco marker** on each drone.

**First time in the lab? Read [LAB_SETUP.md](LAB_SETUP.md): the whole lab setup (lab PC files, camera, calibration, drones, order of the day).**

**New to the team? Read [TEAM_MANUAL.pdf](TEAM_MANUAL.pdf): how to test, record, plot and tune, with flowcharts and the reason for each
step.** (Edit it in `docs/manual/make_manual.py`, then `python3 docs/manual/make_manual.py`.)

You start everything with a few short commands. This page tells you **which command to use, and what each one is for**.

## 1. The experiments

Pick the one you want. The numbers at the end are **the drones you use today** (1 to 4).

| Experiment | Command | Where the position comes from | Does it fly? |
|---|---|---|---|
| Mocap test | `./swarm_up.sh real_mocap 1,2,3` | the mocap | yes |
| Real camera test | `./swarm_up.sh real_camera 1,3` | the roof camera + ArUco markers | yes |
| Gazebo test (simulation) | `./swarm_up.sh gazebo_camera 1,2` | the simulated camera | yes (simulated) |
| Vision test | `./swarm_up.sh vision_test 1,2` | camera, compared with the mocap | **no**, it only measures how good the camera position is |
| Camera flight, mocap watching | `./swarm_up.sh real_mocap_camera 1,2` | the roof camera; the mocap is **only recorded and plotted** | yes |

Drone number K always means: ArUco marker K on the drone, the rigid body `droneK` in the mocap, the name `/droneK` in ROS.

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
| after the test | `./analyze.sh <experiment>` | **Draws the graphs** of a recorded test (every test is recorded by itself): set point vs actual, command vs actual, EKF vs mocap. See section 7. |

Always start terminal 1 first and wait for the **green READY bar** at the bottom before you go on.

## 4. Choosing your drones

Write the drones of **today's experiment** after the experiment name: `1,2,3` or `1 2 3` or `drone1,drone2`.

* Use 1 to 4 drones, each one once.
* The address (IP) of each drone is in `src/magis_bringup/config/drones.yaml`. Only the drones you list are used; the others are left alone.
  All four drones have their real address now (drone 4 = Pluto_2026_2544). Check them with `make drones_check`.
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
sent as empty, so drone K is always `drone K` on our side. The QTM names are `cam`, `drone1` ... `drone4`, `marker_1`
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

## 7. Every test is recorded, and `./analyze.sh` draws the graphs

You do not have to do anything to record. **Every test started with `./swarm_up.sh` (or `make start`) records all its topics by itself**
into the folder `analysis/`. It starts together with the other steps, so the start-up is in the recording too.

```
analysis/
  real_mocap/       one folder per test, named by date and time:  20261127_153000/   (or 20261127_153000_test_one)
  real_camera/        bag/      the recording (a rosbag)
  gazebo_camera/      run.txt   which drones, which ROS domain
  vision_test/        plots/    the graphs (made by ./analyze.sh)
                      params/   the settings used in that test, saved by itself
```

* **Settings are copied into every test**, so you can change a value for the next run and the old test still knows its own values.
  This only copies **into** the test folder; your files are never changed.

  | Experiment | `params/controller_<time>/` | `params/ekf_<time>/` |
  |---|---|---|
  | `real_mocap` | yes | no (no EKF) |
  | `real_camera`, `gazebo_camera` | yes | yes |
  | `vision_test` | no (no controller) | yes |

  `controller_...` = the YAML files of `magis_swarm_control/config`, copied when the controller starts. `ekf_...` = the YAML files of
  `ekf_fusion/config`, `magis_bringup/config/real.yaml` and the camera pose (and lens) file used, copied when the EKF starts. Each has an
  `info.txt` (what it was started with, git commit, uncommitted changes). `./analyze.sh` says what was saved. Older tests have none.
  Compare two tests: `diff -r analysis/<experiment>/<test A>/params/ekf_*/ analysis/<experiment>/<test B>/params/ekf_*/`.

* Give a test a name when you start it: `./swarm_up.sh real_mocap 1,2 RUN_NAME=test_one`.
* The recording has **no camera pictures** (they are huge). Add `BAG_IMAGES=all` for everything, or `BAG_IMAGES=debug` to also keep the
  picture with the detected markers: `./swarm_up.sh real_camera 1,3 BAG_IMAGES=debug`.
* Stop with `./swarm_up.sh stop` as always; this also closes the recording.
* The bags stay on your computer (git ignores `analysis/*/*/`).

### real_mocap_camera: fly on the camera, check with the mocap

The drones fly exactly as in `real_camera`. The mocap is never used for flying; it is recorded and drawn next to the set point and the EKF.
It needs **two camera files**, both for the camera where it stands now (it refuses to start without them):

| File | What | How to make it |
|---|---|---|
| `calibration/output/cameras_calibrated.yaml` | the camera pose in the room: the EKF flies with it | `calibration/SETUP.md` |
| `calibration/output/cameras_mocap.yaml` | the same camera in the mocap frame: only for the graphs | `make mocap_extrinsics` (`calibration/README.md`) |

```bash
# lab PC: start the mocap sender with drones:=1,2 (section 6), then
./swarm_up.sh real_mocap_camera 1,2 RUN_NAME=check_1   # mocap, camera, drones, EKF: each must deliver, the mocap too
./swarm_controller.sh                                  # then ./swarm_commands.sh and fly
./analyze.sh real_mocap_camera check_1
```

The mocap is drawn **relative to the camera** (its position seen from the camera in the mocap frame, then placed with the calibrated pose), so
the two frames need not match. Figures per drone:

| Figure | Curves | Error shown in the bands |
|---|---|---|
| `droneK_setpoint_vs_ekf_vs_mocap_room` / `_camera` | set point (black), EKF (blue), mocap (orange): x y z, vx vy vz | set point - mocap |
| `droneK_attitude_command_vs_ekf_vs_mocap` | command, EKF, mocap | command - mocap |
| `droneK_ekf_vs_mocap_room` / `_camera` | mocap, EKF | EKF - mocap |
| `droneK_phase_errors` | table: **control** error per phase (set point or command - mocap) | |
| `droneK_estimation_phase_errors` | table: **estimation** error per phase (EKF - mocap) | |

`summary.txt` also gives set point - EKF (the error the controller saw). The mocap body origin is corrected with
`truth.body_to_base_m` of `localization_eval/config/eval.yaml` (measured on drone 1 only). Recording times of the two sources are not
aligned for the clock delay, so during fast motion a few cm of the EKF - mocap difference can be timing.

**Making the graphs** (after the test, no need to start anything):

```bash
./analyze.sh list                      # which tests are recorded
./analyze.sh real_mocap                # the newest test of that experiment
./analyze.sh real_mocap test_one       # the test whose folder name contains "test_one" (or part of the time)
./analyze.sh real_mocap T=10:40        # only seconds 10 to 40 after ARM (T=all: everything; default: ARM to landed)
./analyze.sh real_camera drones=2      # only drone 2
```

The figures are written to `analysis/<experiment>/<test>/plots/`, with `summary.txt` (the numbers). Each folder in `analysis/<experiment>/`
is one separate test (one start of `swarm_up.sh`).

**How to read a figure**
* **One continuous time axis for the whole flight.** 0 = the moment the drone was armed. Every quantity is one full-width graph with two curves.
* **Coloured bands = the phases of that drone**, named on top: `ARMED`, `TAKEOFF`, `HOVER 1`, `FORMATION`, `HOVER 2`, `WAVE`, `HOVER 3`,
  `LANDING`. They come from the controller's log, so each drone has its own. A command that was refused makes no phase (you only see its dotted line).
* In every band: the **rms difference of that phase**; the **worst phase is written in red**. Dotted lines are the commands you sent.
* **`droneK_phase_errors.png`**: one table, quantities against phases (rms and max), the **worst phase of every row framed**. Colours compare the
  phases inside one row only. `-` means there is no set point or command in that phase (for example `LANDING`: the drone lands by itself).
* A big position z error in `TAKEOFF` is expected: the set point jumps to the take-off height at once and the drone needs time to climb.

| Experiment | Figures for every drone |
|---|---|
| `real_mocap` (controller tuning) | **`droneK_setpoint_vs_actual.png`**: x, y, z and vx, vy, vz: what the high level controller wanted (black) and what the drone really did (blue, from the mocap `/real/mocap/droneK/{pose,velocity}`). **`droneK_attitude_command_vs_actual.png`**: roll, pitch, yaw angle, yaw rate and climb rate: what the low level controller commanded (black) and what the mocap says (blue; the quaternion is turned into roll, pitch, yaw) |
| `real_camera`, `gazebo_camera` | the same two figures, but the blue curve is the **EKF** (`/ekf2/droneK/odom`) instead of the mocap |
| `vision_test` | **`droneK_ekf_vs_mocap_room.png`**: 9 graphs, x, y, z, vx, vy, vz, roll, pitch, yaw: EKF (blue) and the drone's own mocap body (black), in the room axes. **`droneK_ekf_vs_mocap_camera.png`**: the same, both moved into the camera's axes with the saved camera pose (`calibration/output/cameras_mocap.yaml`) |

### Paths and the drone's own sensors (made by the same command)

| Figure | Shows | In which experiments |
|---|---|---|
| `swarm_paths.png` | **all drones** in the XY, XZ and YZ planes: commanded path (dashed) and actual path (solid), a grey line every 2 s joining "commanded" and "real" of the same moment, circle = start, cross = end | the flying ones |
| `swarm_paths_by_phase.png` | the same, one row for each phase (take-off, hover, formation, wave, landing; the phase times of the first drone that flew) | the flying ones |
| `droneK_imu.png` | accelerometer x y z (against what it should read from the reference motion) and gyro x y z (against the turn rate of the reference) | all |
| `droneK_attitude_altitude.png` | flight controller roll, pitch, yaw; barometer altitude; climb speed, against the reference | all |
| `droneK_battery.png` | battery voltage over time, with the phases | all |
| `droneK_sensor_phase_errors.png` | difference drone sensor - reference in every phase | the flying ones |

* **Actual / reference:** `real_mocap` and `vision_test` = mocap; `real_camera`, `gazebo_camera` = EKF; `real_mocap_camera` = EKF and mocap
  (the difference shown is against the mocap). `vision_test` has no path figures (nothing is commanded).
* **With the EKF as reference the IMU comparison is not independent**: the EKF is computed from that same IMU. Use the mocap to judge a sensor.
* Constant offsets that mean nothing are removed and written in the legend: the magnetic yaw of the drone, and the barometer's zero
  (taken before arming). Roll and pitch are shown as they are. IMU and expected values are 0.1 s averages.
* Paths are drawn from the set points the controller published; during `LANDING` there is none (the drone lands by itself).

What the controller commands, and how it is drawn:
* The high level controller gives **position and velocity set points** (published in `/droneK/controller/tracking`).
* The low level controller does not give velocities. It gives **sticks** (`/droneK/rpty`, in microseconds). The graphs turn them back into what
  they mean: roll and pitch stick into degrees (with the measured tilt table of `low_level_controller.yaml`), the yaw stick into a turn rate, and
  the throttle stick into a **climb-rate request** (the drone's own altitude hold turns that into thrust; there is no thrust number to draw).
* The yaw angle graph shows the fixed reference yaw (`formation.yaw`). The actual yaw rate is the change of the yaw angle per second.
* Each drone is drawn on its own, drones are never mixed.

## 8. Other useful commands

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

### Debugging one part (no profile, no `make use`)

To test **one** part (only the camera, only the mocap, only the drones) you do not need a profile or the whole chain. These commands start
what they check and show **live** if it works and, if not, **why**. They ignore the chosen profile and change nothing of `swarm_up.sh`,
`make start` or the profiles (details and all options: `src/magis_bringup/debug/README.md`).

| Command | Starts | What it shows |
|---|---|---|
| `make cam_check` | camera + ArUco detector, and the **picture window** (`rqt_image_view`, markers drawn in; `VIEW=false` = no window) | picture rate, camera_info, detector rate, **which markers are in view**, raw detection per drone |
| `make mocap_check` | raw UDP probe, then the mocap receiver | every body: rate, position, **empty slot**, lost body (NaN), stale |
| `make drones_live` | drone reachability check + `magisros` | `connected`, `ok_to_arm`, `armed`, battery / crash flags, imu / attitude / altitude rates (propellers off) |
| `make doctor` | nothing | **one table of everything running** (camera, mocap, drones, EKF, `/droneK/odom`) and what is missing. Exit code 1 if something required is missing |
| `make bag NAME=x` | `ros2 bag record` | records topics without a profile into `~/.magis/bags` (`T="/topic ..."` to choose them) |

* Every row is `ok`, or `NO PUBLISHER` (step not running / wrong `ROS_DOMAIN_ID`), `SILENT` (no message), `STALE`, `SLOW`, with a hint below the table.
* Drones: `IDS=1,3`. Simulation: `ENV=gazebo`. **Look only, start nothing** (for example while `swarm_up.sh` runs): `CHECK_ONLY=1`.
  One snapshot and exit (for scripts): `ONCE=8`.
* The domain of `swarm_up.sh` is 21: `ROS_DOMAIN_ID=21 make doctor`.
* One program per device: stop a running camera before `cam_check`, a running `make drones` before `drones_live`, a running `make mocap` before `mocap_check`
  (or use `CHECK_ONLY=1`).

```bash
make cam_check                      # do I see marker 1?
make mocap_check                    # is the lab PC sending, which bodies are tracked?
make drones_live IDS=1,3            # are the drones reachable and talking?
ROS_DOMAIN_ID=21 make doctor        # the whole stack in one table
```

## 9. How to stop

| What | Command |
|---|---|
| Everything started by the scripts | `./swarm_up.sh stop` (with real drones it asks first: **land and disarm them before!**) |
| Only the controller | `./swarm_controller.sh stop` |
| Only the command panes | `./swarm_commands.sh stop` |
| Only the comparison panes | `./vision_compare.sh stop` |
| Everything started by `make start` or `make camera_test` | `make stop` |
| One step | click its pane, press `Ctrl-C` once, wait up to 15 seconds |

Closing the terminal window does **not** stop anything. Always use a stop command.

## 10. tmux in 30 seconds

| You want to | Keys |
|---|---|
| select a pane | click it (or `Ctrl-b` and an arrow key) |
| scroll | mouse wheel (`q` to get back) |
| make one pane big, and small again | `Ctrl-b z` |
| leave but keep everything running | `Ctrl-b d` |
| come back | `tmux attach -t swarm` (other names: `swarmctl`, `swarmcmd`, `visioncmp`, `magis`, `magiscam`) |
| copy text | hold `Shift`, drag with the mouse, then `Ctrl+Shift+C` |

## 11. Where are the logs?

| What | Where |
|---|---|
| Output of every start-up step | `~/.magis/logs/<experiment>_<time>/` |
| Controller output | `~/.magis/logs/controller_<time>.log` |
| Flight data of every drone (CSV) | `flight_logs/<time>/` |
| Recorded tests and their graphs (section 7) | `analysis/<experiment>/<test>/` |
| Vision test runs | `~/.magis/vision_tests/` |

## 12. Problems and what to do

| What you see | What to do |
|---|---|
| Red bar `STOPPED at '<step>' ... Missing: drones drone2 (...)` | The bar says which drone and which topics. Check that drone (power, WiFi) or marker or mocap, then `./swarm_up.sh stop` and start again. More detail is in `~/.magis/logs/.../gate_<step>.log`. |
| `the drones are numbered 1 to 4`, `at most 4 drones`, `listed twice` | Fix your list: numbers 1 to 4, each one once. |
| `drone 3 is not in drones.yaml` | Add its entry (`aruco_id`, `ip`, `port`, `mac`) to `src/magis_bringup/config/drones.yaml`. |
| `gazebo: the drones must be a sequence from 1` | Use `1`, `1,2`, `1,2,3` or `1,2,3,4`. |
| Mocap check fails for a drone | Is the lab sender running with that drone in `drones:=...` and the right `target_ip`? Is the drone tracked in QTM? Try `make mocap_probe`. |
| EKF check fails | The drone's ArUco marker must be in view of the camera. The checklist shows which marker ids the camera sees. |
| `ROS domain 21 is ALREADY IN USE` | Someone else on the same network (or a program left running on this computer) uses the same ROS domain. Two simulations on one domain break each other: the drones do not appear and the camera pictures stop. Start with your own number, for example `./swarm_up.sh gazebo_camera 1,2 ROS_DOMAIN_ID=37`, and use that number in every other command (`make topics ROS_DOMAIN_ID=37`). Agree on one number per person. |
| `already started` or `container ... is already running` | `./swarm_up.sh stop` (or `make stop`). |
| `the workspace is not built` | `make build`. |
| Controller: `... is not running` | Start `./swarm_up.sh` and wait for READY. |
| A new program receives nothing | `./swarm_up.sh stop` and start again. This cleans leftover files. |
| Commands do nothing | The ROS domains differ. Do not set `ROS_DOMAIN_ID` yourself, the scripts find it. |
| Drones not `READY_DISARMED` after a controller restart | `./swarm_controller.sh stop` and start it again. If that fails, restart everything. (Seen 2 times in 16 restarts, cause unknown.) |
| Formation refused: `two starts closer than d_safe` | Restart the simulation, or use a bigger `SPACING`. |
| `ODOM_LOST` during a formation | A drone left the camera's view (about ±1.4 m in x and ±0.8 m in y at 1 m height), or its marker was missed. |

## 13. Which file is for what?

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
| `analyze.sh`, `analysis/` | The graphs of a recorded test, and the folders where every test is recorded (section 7). The code is `src/magis_bringup/analysis/`. |
| `src/magis_gazebo/` | The simulation: room, drone model, camera. |
| `calibration/` | How to calibrate the camera. |
| `docs/mocap/` | Detailed notes about the mocap part. |
| `CLAUDE.md` | Short notes for the coding assistant. |

More detail about one part: look at the `README.md` inside that folder of `src/`.
