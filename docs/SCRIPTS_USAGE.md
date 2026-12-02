# Drona / ARIITK drone swarm: how to use it

This repository flies a small swarm (up to 4; the Gazebo simulation takes up to 10) of Pluto drones indoors. The drones find their position in one of two ways:
from the **mocap** (the lab's motion capture) or from a **camera** on the roof that sees an **ArUco marker** on each drone.

**First time in the lab? Read [docs/MOCAP_README.md](MOCAP_README.md): the lab setup and the mocap (lab PC files, mocap, drones, order of the day). The camera (lens and pose): [localization/calibration/README.md](../localization/calibration/README.md).**

**New to the team? Read [docs/TEAM_MANUAL.pdf](TEAM_MANUAL.pdf): how to test, record, plot and tune, with flowcharts and the reason for each
step.** (Edit it in `docs/manual/make_manual.py`, then `python3 docs/manual/make_manual.py`.)

You start everything with a few short commands. This page tells you **which command to use, and what each one is for**.

## 1. The experiments

Pick the one you want. The numbers at the end are **the drones you use today** (1 to 4).

| Experiment | Command | Where the position comes from | Does it fly? |
|---|---|---|---|
| Mocap test | `./docker/scripts/swarm_up.sh real_mocap 1,2,3` | the mocap | yes |
| Real camera test | `./docker/scripts/swarm_up.sh real_camera 1,3` | the roof camera + ArUco markers | yes |
| Gazebo test (simulation) | `./docker/scripts/swarm_up.sh gazebo_camera 1,2` | the simulated camera | yes (simulated) |
| Vision test | `./docker/scripts/swarm_up.sh vision_test 1,2` | camera, compared with the mocap | **no**, it only measures how good the camera position is |
| Camera flight, mocap watching | `./docker/scripts/swarm_up.sh real_mocap_camera 1,2` | the roof camera; the mocap is **only recorded and plotted** | yes |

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
| 1 | `./docker/scripts/swarm_up.sh <experiment> <drones>` | **Starts everything** (camera, mocap, drones, ...) one step at a time. A step starts only after the one before it works. Shows a live checklist. |
| 2 | `./docker/scripts/swarm_controller.sh` | **Starts the controller** that flies the drones. Shows the state of the swarm and of each drone. (Not used in the vision test.) |
| 2 | `./docker/scripts/vision_compare.sh` | **Vision test only.** Shows live numbers: camera/EKF position against mocap position, one pane per drone. |
| 3 | `./docker/scripts/swarm_commands.sh` | **Your buttons.** One pane per command (`ARM`, `TAKEOFF`, `LAND`, ...). You type, press Enter. In the vision test: `eval`, `record`, `report`, ... |
| any | `./docker/scripts/swarm_up.sh stop` | **Stops everything.** |
| after the test | `./docker/scripts/analyze.sh <experiment>` | **Draws the graphs** of a recorded test (every test is recorded by itself): set point vs actual, command vs actual, drone paths, drone sensors, EKF vs mocap. See section 7. |

Always start terminal 1 first and wait for the **green READY bar** at the bottom before you go on.

## 4. Choosing your drones

Write the drones of **today's experiment** after the experiment name: `1,2,3` or `1 2 3` or `drone1,drone2`.

* Use 1 to 4 drones (1 to 10 in Gazebo), each one once.
* The address (IP) of each drone is in `config/drones.yaml`. Only the drones you list are used; the others are left alone.
  All four drones have their real address now (drone 4 = Pluto_2026_2544). Check them with `make drones_check`.
* **Gazebo** takes the same lists (`4`, `1,3`, ...): drone K is simulated as `/droneK` with ArUco marker K.
* **The camera** is never in the list. Which camera is used is `mode:` in `config/localization/camera_driver/camera_driver.yaml` (`auto` (default): the first of `auto.order` that is there, UDP then USB; `udp`/`jetson`: the UDP frames of the Jetson `jetson.host`, default `192.168.10.2`, to this PC `192.168.10.1`, port 5600; `usb`: the program finds the C920 by its name by itself).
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
| `real_mocap_camera` | mocap position and speed of the drone (so there is something to compare with); then the same as `real_camera` |
| `vision_test` | mocap position and speed of the **camera** and of the drone; camera + detection; the drone's own data; the camera detection of the drone and the EKF position |

(EKF = the filter that mixes the camera, the drone's IMU and its attitude into one good position.)
The ToF sensor is switched off and optional.

## 6. How to run each experiment

### Gazebo (simulation): good first try, nothing can break

```bash
./docker/scripts/swarm_up.sh gazebo_camera 1,2      # terminal 1, wait for the green READY bar
./docker/scripts/swarm_controller.sh                # terminal 2, wait until every drone says READY_DISARMED
./docker/scripts/swarm_commands.sh                  # terminal 3
```

Then fly with the command panes. After each command, wait for the state in the swarm pane:

| Step | Pane | You type | Wait for |
|---|---|---|---|
| 1 | `ARM` | Enter | `ARMED` |
| 2 | `TAKEOFF` | Enter (or a height like `1.0`) | `HOVER` |
| 3 | `FORMATION` | `2 line` (or `2 circle`, or `3 circle 0.4` for a ring of radius 0.4 m) | `HOVER` |
| 4 | `WAVE` | Enter (one drone alone: `bob` or `circle`, see below) | `HOVER` |
| 5 | `LAND` | Enter | `LANDED` |

Extra options: `GUI=false` (no Gazebo window), `SPACING=0.7` (distance between drones at the start), `ROS_DOMAIN_ID=37` (another ROS domain).

If the EKF line in the swarm pane flickers between `READY` and `COASTING` in hover, the simulated camera frames are being lost on the way
to the detector: check that the host allows 4 MB socket buffers (`sysctl net.core.rmem_max`, it should print 4194304 or more; set it with
`sudo sysctl -w net.core.rmem_max=4194304 net.core.wmem_max=4194304`). The camera container uses `config/sim/fastdds_camera_udp.xml`.
Closing the stack takes about 9 s (`./docker/scripts/swarm_up.sh stop`), the controller about 0.5 s.

### One drone alone: smooth up and down, or a circle (`WAVE bob`, `WAVE circle`)

The formation waves need 2 drones (line) or 3 (circle). With **exactly one drone in the air** you can still test how well it follows a
moving set point. It works in every flying experiment. `ARM`, `TAKEOFF`, wait for `HOVER`, then type in the `WAVE` pane:

| You type | The drone does | Values |
|---|---|---|
| `bob` | smooth up and down around its hover height, x and y fixed | 0.15 m, 4 s per cycle, 3 cycles (16 s) |
| `bob 0.2 4 3` | the same with your values | height [m], seconds per cycle, cycles |
| `circle` | a horizontal circle, height and yaw fixed | radius 0.30 m, 8 s per lap, 3 laps (26 s) |
| `circle 0.3 6 3` | the same with your values | radius [m], seconds per lap, laps |
| Enter | the formation wave, as before | |

* The circle starts where the drone hovers; its centre is one radius away **toward the room centre** (already there: toward -x). The speed
  builds up in 2 s, stays **constant**, then slows down, and it ends on the start point.
* Suggested order, slow to fast: `circle 0.3 10 2`, `circle`, `circle 0.3 6 3`, `circle 0.3 5 3`. First time on a real drone: `bob`.
* `STOP`: bob shrinks smoothly back to the start height; the circle finishes its lap (the next one when it is too late to slow down).
  `LAND` and `KILL` as always. A fault during a circle lands the drone at once; during a bob it is handled like in hover.
* Refused (with the reason in the pane): more or less than one drone in the air, faster than 0.40 m/s, radius below 0.15 m, a cycle or lap
  shorter than 3 s, or a path that leaves the arena or the camera cone.
* Defaults and limits: `config/swarm/wave_parameters.yaml` (restart the controller after a change).
* Afterwards `./docker/scripts/analyze.sh <experiment>` draws `droneK_wave.png`: how well it followed (section 7.3).

### Real camera

Before the first time: calibrate the camera (`localization/calibration/README.md`: `make calibrate`, then `make calibration_ext`), write your drones in `drones.yaml`, connect your laptop to the drones' WiFi,
and check them with `make drones_check`. Then the same three terminals as above, with `./docker/scripts/swarm_up.sh real_camera 1,3`.

The calibrated camera pose is read from `config/localization/calibration/cameras_calibrated.yaml`. If that file is missing, the **nominal** pose (roof
centre, looking down) is used and a warning says so: the positions are then not accurate.

Options: `MODE=auto|udp|usb|jetson_http|browser` (for one run; the default is `mode:` of `camera_driver.yaml`), `JETSON_HOST=...`, `TOF=true`.

### Real mocap

**On the lab PC** start the sender and say which drones you fly:

```bash
roslaunch mocap_qualisys localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<IP OF THIS PC> drones:=1,2,3
```

Options: `camera:=false` (do not send the camera body), `marker:=false` (do not send the marker stand).
The sender always uses **six fixed places** in its message: camera, drone1, drone2, drone3, drone4, marker stand. A drone you did not list is
sent as empty, so drone K is always `drone K` on our side. The QTM names are `cam`, `drone1` ... `drone4`, `marker_1`
(if your QTM names are different, change them in `localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch`).

**On this PC:**

```bash
make mocap_probe                     # optional: check that the lab PC's packets arrive
./docker/scripts/swarm_up.sh real_mocap 1,2,3       # terminal 1
./docker/scripts/swarm_controller.sh                # terminal 2
./docker/scripts/swarm_commands.sh                  # terminal 3
```

No lab PC at hand? This sends fake packets for all six bodies: `python3 localization/magis_mocap_udp/lab_pc/udp_test_send.py 127.0.0.1 5555 60`.

### Camera flight, mocap watching (`real_mocap_camera`)

The drones fly exactly as in `real_camera`. The mocap is **never used for flying**; it is only recorded, and drawn next to the set point and
the EKF after the test. It needs **two camera files**, both for the camera where it stands now (it refuses to start without them):

| File | What | How to make it |
|---|---|---|
| `config/localization/calibration/cameras_calibrated.yaml` | the camera pose in the room: the EKF flies with it | `make calibration_ext` (`localization/calibration/README.md`) |
| `config/localization/calibration/cameras_mocap.yaml` | the same camera in the mocap frame: only for the graphs | `make mocap_extrinsics` (`docs/MOCAP_README.md` section 7) |

```bash
# lab PC: start the mocap sender with drones:=1,2 (see "Real mocap" above), then on this PC
./docker/scripts/swarm_up.sh real_mocap_camera 1,2 RUN_NAME=check_1   # terminal 1: mocap, camera, drones, EKF
./docker/scripts/swarm_controller.sh                                  # terminal 2
./docker/scripts/swarm_commands.sh                                    # terminal 3, fly
./docker/scripts/analyze.sh real_mocap_camera check_1                 # afterwards
```

The mocap is drawn **relative to the camera** (the drone's position seen from the camera in the mocap frame, then placed with the calibrated
pose), so the two frames need not match. The mocap body origin is corrected with `truth.body_to_base_m` of
`localization_eval/config/eval.yaml` (measured on drone 1 only). The clock delay between the two sources is not removed, so during fast
motion a few cm of the EKF - mocap difference can be timing.

### Vision test (how good is the camera position?)

The drones do **not** fly. Each drone carries its ArUco marker. The camera sees it, the EKF makes a position, and we compare that position with the
mocap position of **the same drone**. Every drone is compared on its own, never mixed with another.

```bash
./docker/scripts/swarm_up.sh vision_test 1,2        # terminal 1: mocap, camera, drones, EKF. Wait for READY
./docker/scripts/vision_compare.sh                  # terminal 2: live numbers, one pane per drone
./docker/scripts/swarm_commands.sh                  # terminal 3: eval, record, runs, report, replay, mocap_extrinsics
```

* **Terminal 2** shows for each drone: position (x, y, z), speed (x, y, z) and orientation (quaternion x, y, z, w), from the EKF and from the mocap,
  and the difference `EKF - mocap`. These are just the latest values, for watching.
* **Terminal 3, pane `eval`:** type a name for the run (for example `static_01`). It compares three things for every drone: the camera
  detection of one picture ("raw"), the EKF, and the mocap.

**What `eval` gives, live** (two windows per drone; `PLOT=false` for no windows):

| What | Shows |
|---|---|
| position window | the last 30 s: position x, y, z, speed x, y, z and roll, pitch, yaw (mocap, raw, EKF; the drone's own roll and pitch too), a top view, and an error table: **mean** = constant offset, **rmse** = size of the error |
| IMU window | the drone's accelerometer and gyro against what the mocap motion says they should read, and the offset the EKF has learned |
| terminal line, once a second | the running rmse of raw and EKF |
| topics | `/eval/truth/...`, `/eval/error/...`, `/eval/stats` (for `rqt_plot` or PlotJuggler) |

**Saved runs** (folder `logs/hardware/vision_tests/<name>_<date>_<time>/`: the numbers as CSV files, the settings, the recording and the report):

| Pane | What it gives |
|---|---|
| `record` | a recording of all inputs of the run (needed for `replay`) |
| `runs` | the list of runs with their accuracy |
| `report` | `report/summary.md` (rmse, mean, 95 %, max of position, speed and angles, for raw and EKF; time shift; EKF status), `overview_droneK.png`, `errors_droneK.png`. `RUN=a,b` puts runs side by side |
| `replay` | plays a saved run again through detector and EKF with a changed setting (`SET="key=value"`) and makes a new report |

`eval` is for looking **while** the test runs. `./docker/scripts/analyze.sh vision_test` (section 7) draws the graphs **after** it, from the recording in
`logs/hardware/vision_test/`. More detail: `localization/localization_eval/README.md`.

* The comparison is done in the **mocap frame**: the camera's position in the mocap frame is saved in `config/localization/calibration/cameras_mocap.yaml`.
  The origin of each drone's mocap body is taken as the drone's position point. If it is somewhere else, write the shift into
  `truth.body_to_base_m` in `config/localization/localization_eval/eval.yaml`.
* **First time, and every time the camera is moved:** measure the camera's position in the mocap frame. Start the lab sender with
  `marker:=true`, use pane `record` (name it `calib`) and move the marker plate (marker id 1, mocap body `marker_1`) under the camera, then
  pane `mocap_extrinsics`. Details: `docs/MOCAP_README.md` section 7.

## 7. Every test is recorded, and `./docker/scripts/analyze.sh` draws the graphs

### 7.1 Recording

You do not have to do anything to record. **Every test started with `./docker/scripts/swarm_up.sh` records all its topics by itself**
into the folder `logs/` (`logs/README.md`). It starts together with the other steps, so the start-up is in the recording too.

```
logs/<simulation|hardware>/<experiment>/   gazebo_camera (under simulation/), real_mocap, real_camera, vision_test or real_mocap_camera (under hardware/)
  20261127_153000_test_one/      one folder per test: date and time, and the name if you gave one
    bag/       the recording (a rosbag); bag/late_<n>/ = topics the recorder missed at first, caught by its watchdog (see below)
    run.txt    which drones, which ROS domain
    params/    the settings used in that test, saved by itself
    plots/     the graphs (made by ./docker/scripts/analyze.sh)
```

* **No topic is lost to the recorder.** Foxy's `ros2 bag record` can stop finding new topics without a word (then the bag has only the
  mocap and `/rosout`, and `./docker/scripts/analyze.sh` draws nothing). `record_run.py` watches it: a topic that exists but is not recorded for 8 s
  is recorded by an extra recorder into `bag/late_<n>/`, with a `WARN the recorder missed ...` line in `logs/system/<experiment>_<time>/bag.log`.
  `./docker/scripts/analyze.sh` reads those together with the main bag. The controller's flight log `logs/<simulation|hardware>/flight/<UTC time>/droneK.csv` is a second copy.
* **Settings are copied into every test**, so you can change a value for the next run and the old test still knows its own values.
  This only copies **into** the test folder; your files are never changed.

  | Experiment | `params/controller_<time>/` | `params/ekf_<time>/` |
  |---|---|---|
  | `real_mocap` | yes | no (no EKF) |
  | `real_camera`, `gazebo_camera`, `real_mocap_camera` | yes | yes |
  | `vision_test` | no (no controller) | yes |

  `controller_...` = the YAML files of `config/swarm`, `config/safety` and `config/control`, copied when the controller starts. `ekf_...` = the YAML files of
  `config/localization/ekf_fusion`, `config/real.yaml` and the camera pose (and lens) file used, copied when the EKF starts. Each has an
  `info.txt` (what it was started with, git commit, uncommitted changes). `./docker/scripts/analyze.sh` says what was saved. Older tests have none.
  Compare two tests: `diff -r logs/<where>/<experiment>/<test A>/params/ekf_*/ logs/<where>/<experiment>/<test B>/params/ekf_*/`.

* Give a test a name when you start it: `./docker/scripts/swarm_up.sh real_mocap 1,2 RUN_NAME=test_one`.
* The recording has **no camera pictures** (they are huge). Add `BAG_IMAGES=all` for everything, or `BAG_IMAGES=debug` to also keep the
  picture with the detected markers: `./docker/scripts/swarm_up.sh real_camera 1,3 BAG_IMAGES=debug`.
* Stop with `./docker/scripts/swarm_up.sh stop` as always; this also closes the recording.
* The bags stay on your computer (git ignores everything in `logs/` except its README and the `.gitkeep` files).

### 7.2 Making the graphs

After the test; nothing needs to be running.

```bash
./docker/scripts/analyze.sh list                      # which tests are recorded
./docker/scripts/analyze.sh real_mocap                # the newest test of that experiment
./docker/scripts/analyze.sh real_mocap test_one       # the test whose folder name contains "test_one" (or part of the time)
./docker/scripts/analyze.sh real_mocap T=10:40        # only seconds 10 to 40 after ARM (T=all: everything; default: ARM to landed)
./docker/scripts/analyze.sh real_camera drones=2      # only drone 2
```

The figures are written to `logs/<simulation|hardware>/<experiment>/<test>/plots/`, with `summary.txt` (the numbers). Each folder in `logs/<simulation|hardware>/<experiment>/`
is one separate test (one start of `swarm_up.sh`).

### 7.3 What you get

**M** = `real_mocap`, **C** = `real_camera`, **G** = `gazebo_camera`, **MC** = `real_mocap_camera`, **V** = `vision_test`.
K = drone number; each drone is drawn on its own.

| What "actual" or the reference is | M | C | G | MC | V |
|---|---|---|---|---|---|
| | mocap | EKF | EKF | EKF and mocap | EKF compared with mocap |

**Control: did the drone do what it was told?**

| File (`.png`) | What is in it | M | C | G | MC | V |
|---|---|---|---|---|---|---|
| `droneK_setpoint_vs_actual` | x, y, z and vx, vy, vz: what the high level controller wanted and what the drone did | x | x | x | | |
| `droneK_setpoint_vs_ekf_vs_mocap_room`, `_camera` | the same with three curves: set point, EKF, mocap (in room axes and in camera axes) | | | | x | |
| `droneK_attitude_command_vs_actual` | roll, pitch, yaw, yaw rate, climb rate: low level command and actual | x | x | x | | |
| `droneK_attitude_command_vs_ekf_vs_mocap` | the same with command, EKF, mocap | | | | x | |
| `droneK_phase_errors` | table: error of every quantity in every phase, worst one framed (MC: against the mocap) | x | x | x | x | |
| `swarm_paths` | **all drones** in the XY, XZ and YZ planes: commanded path (dashed), actual path (solid) | x | x | x | x | |
| `swarm_paths_by_phase` | the same, one row per phase (phase times of the first drone that flew) | x | x | x | x | |
| `droneK_wave` | one row per `WAVE`: top view, height and the numbers of its steady part. Circle: radius flown, centre shift, distance from the circle, delay. Up and down: % of the commanded height reached, delay | x | x | x | x | |

**Estimation: how good is the camera position?**

| File (`.png`) | What is in it | M | C | G | MC | V |
|---|---|---|---|---|---|---|
| `droneK_ekf_vs_mocap_room`, `_camera` | x, y, z, vx, vy, vz, roll, pitch, yaw: EKF and the drone's own mocap body, in room axes and in camera axes | | | | x | x |
| `droneK_estimation_phase_errors` | table: EKF - mocap in every phase | | | | x | |

**The drone's own sensors** (from the `/droneK/magisros/...` topics)

| File (`.png`) | What is in it | M | C | G | MC | V |
|---|---|---|---|---|---|---|
| `droneK_imu` | accelerometer x, y, z against what the reference motion says it should read; gyro x, y, z against its turn rate | x | x | x | x | x |
| `droneK_attitude_altitude` | flight controller roll, pitch, yaw; barometer height; climb speed | x | x | x | x | x |
| `droneK_battery` | battery voltage over time: how fast it drains | x | x | x | x | x |
| `droneK_sensor_phase_errors` | table: sensor - reference in every phase | x | x | x | x | |

Sensors with nothing to compare against (magnetometer, ToF, sticks) are not drawn; the battery is the one exception.
**A drone that never flew** has no set points (they exist only from take-off until `LAND`). It gets no control, path or wave graphs, only
the sensor and estimation ones, and `./docker/scripts/analyze.sh` says why, for example:
`drone2 never flew: ARM refused: drone2 not READY_DISARMED (NOT_READY). Last state: not ready; its position x 3.00, y 0.03 m is OUTSIDE the
allowed area`. The same line is in `summary.txt`.

### 7.4 How to read them

* **One continuous time axis for the whole flight.** 0 = the moment the drone was armed.
* **Coloured bands = the phases of that drone**, named on top: `ARMED`, `TAKEOFF`, `HOVER 1`, `FORMATION`, `HOVER 2`, `WAVE`, `HOVER 3`,
  `LANDING`. They come from the controller's log, so each drone has its own. A command that was refused makes no phase (you only see its dotted line).
* In every band: the **rms difference of that phase**; the **worst phase is written in red**. Dotted lines are the commands you sent.
* **Phase tables:** quantities against phases (rms and max), the **worst phase of every row framed**. Colours compare the phases inside one row
  only. `-` means there is no set point or command in that phase.
* **Colours.** Two curves: black = set point or command (vision test: mocap; sensor graphs: the drone's sensor), blue = actual or reference
  (vision test: EKF). Three curves: black as before, blue = EKF, orange = mocap.
* **Paths:** every drone has its colour; a grey line every 2 s joins where it was told to be and where it was at that moment;
  circle = start, cross = end.
* **In `real_mocap_camera`** the bands show set point (or command) - mocap, and `summary.txt` also gives set point - EKF (the error the
  controller saw).
* A big z error in `TAKEOFF` is expected: the set point jumps to the take-off height at once and the drone needs time to climb. In `LANDING`
  there is no set point and no commanded path: the drone lands by itself.
* **With the EKF as reference the IMU comparison is not independent**: the EKF is computed from that same IMU. Use the mocap to judge a sensor.
* Constant offsets that mean nothing are removed and written in the legend: the drone's magnetic yaw offset and the barometer's zero (taken
  before arming). Roll and pitch are shown as they are. IMU curves are 0.1 s averages.

What the controller commands, and how it is drawn:
* The high level controller gives **position and velocity set points** (published in `/droneK/controller/tracking`).
* The low level controller does not give velocities. It gives **sticks** (`/droneK/rpty`, in microseconds). The graphs turn them back into what
  they mean: roll and pitch stick into degrees (with the measured tilt table of `low_level_controller.yaml`), the yaw stick into a turn rate, and
  the throttle stick into a **climb-rate request** (the drone's own altitude hold turns that into thrust; there is no thrust number to draw).
* The yaw angle graph's reference line is the high level's yaw (`formation.yaw`). With `low_level.yaw_lock: true` (the default) the
  controller ignores it and holds each drone's take-off heading, so compare the yaw against its value at take-off instead; with
  `yaw_lock: false` there is no yaw control at all (`swarm/magis_swarm_control/README.md`, section 8). The actual yaw rate is the change of
  the yaw angle per second.

## 8. Other useful commands

| Command | What it is for |
|---|---|
| `make drones_check` | Are the drones reachable on the WiFi? |
| `make dev` | A shell inside the Docker container, with ROS ready: look at topics here (`ros2 topic list`, `ros2 topic hz /drone1/odom`, `ros2 topic echo /drone1/odom`). Use `ROS_DOMAIN_ID=21 make dev` while `swarm_up.sh` runs. |
| `make help` | The list of all commands. |

Look at topics inside `make dev`, **not** with plain `ros2 topic ...` on your laptop: it does not know our message types. The camera picture: `./docker/scripts/swarm_up.sh` opens it by itself, `make cam_check` too.

The profile steps (`make use`, `make camera`, `make aruco`, `make drones`, `make ekf_fusion`, `make mocap`, `make controller`) are **not commands**: typed by hand they only tell you to use `./docker/scripts/swarm_up.sh`. `make start` and `make camera_test` are gone (the camera alone: `make cam_check`).

### Debugging one part (no experiment needed)

To test **one** part (only the camera, only the mocap, only the drones) you do not need a profile or the whole chain. These commands start
what they check and show **live** if it works and, if not, **why**. They ignore the chosen profile and change nothing of `swarm_up.sh`,
the profiles (details and all options: `monitoring/debug/README.md`).

| Command | Starts | What it shows |
|---|---|---|
| `make cam_check` | camera + ArUco detector, and the **picture window** (`rqt_image_view`, markers drawn in; `VIEW=false` = no window) | picture rate, camera_info, detector rate, **which markers are in view**, raw detection per drone |
| `make mocap_check` | raw UDP probe, then the mocap receiver | every body: rate, position, **empty slot**, lost body (NaN), stale |
| `make drones_live` | drone reachability check + `magisros` | `connected`, `ok_to_arm`, `armed`, battery / crash flags, imu / attitude / altitude rates (propellers off) |
| `make doctor` | nothing | **one table of everything running** (camera, mocap, drones, EKF, `/droneK/odom`) and what is missing. Exit code 1 if something required is missing |
| `make bag NAME=x` | `ros2 bag record` | records topics without a profile into `logs/hardware/bags/` (`T="/topic ..."` to choose them) |

* Every row is `ok`, or `NO PUBLISHER` (step not running / wrong `ROS_DOMAIN_ID`), `SILENT` (no message), `STALE`, `SLOW`, with a hint below the table.
* Drones: `IDS=1,3`. Simulation: `ENV=gazebo`. **Look only, start nothing** (for example while `swarm_up.sh` runs): `CHECK_ONLY=1`.
  One snapshot and exit (for scripts): `ONCE=8`.
* The domain of `swarm_up.sh` is 21: `ROS_DOMAIN_ID=21 make doctor`.
* One program per device: stop a running `./docker/scripts/swarm_up.sh` (`./docker/scripts/swarm_up.sh stop`) before `cam_check`, `drones_live` or `mocap_check`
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
| Everything started by the scripts | `./docker/scripts/swarm_up.sh stop` (with real drones it asks first: **land and disarm them before!**) |
| Only the controller | `./docker/scripts/swarm_controller.sh stop` |
| Only the command panes | `./docker/scripts/swarm_commands.sh stop` |
| Only the comparison panes | `./docker/scripts/vision_compare.sh stop` |
| Every magis container, whatever started it (emergency) | `make stop` |
| One step | click its pane, press `Ctrl-C` once, wait up to 15 seconds |

Closing the terminal window does **not** stop anything. Always use a stop command.

## 10. tmux in 30 seconds

| You want to | Keys |
|---|---|
| select a pane | click it (or `Ctrl-b` and an arrow key) |
| scroll | mouse wheel (`q` to get back) |
| make one pane big, and small again | `Ctrl-b z` |
| leave but keep everything running | `Ctrl-b d` |
| come back | `tmux attach -t swarm` (other names: `swarmctl`, `swarmcmd`, `visioncmp`) |
| copy text | hold `Shift`, drag with the mouse, then `Ctrl+Shift+C` |

## 11. Where are the logs?

| What | Where |
|---|---|
| Output of every start-up step | `logs/system/<experiment>_<time>/` |
| Controller output | `logs/system/controller_<time>.log` |
| Flight data of every drone (CSV) | `logs/<simulation|hardware>/flight/<time>/` |
| Recorded tests and their graphs (section 7) | `logs/<simulation|hardware>/<experiment>/<test>/` |
| Vision test runs | `logs/hardware/vision_tests/` |
| ROS node logs of every container | `logs/system/ros/` |

## 12. Problems and what to do

| What you see | What to do |
|---|---|
| Red bar `STOPPED at '<step>' ... Missing: drones drone2 (...)` | The bar says which drone and which topics. Check that drone (power, WiFi) or marker or mocap, then `./docker/scripts/swarm_up.sh stop` and start again. More detail is in `logs/system/<experiment>_<time>/gate_<step>.log`. |
| `the drones are numbered 1 to 4`, `max 4 drones`, `gazebo: 1 to 10 drones`, `listed twice` | Fix your list: numbers 1 to 4 (1 to 10 in Gazebo), each one once. |
| `drone 3 is not in drones.yaml` | Add its entry (`aruco_id`, `ip`, `port`, `mac`) to `config/drones.yaml`. |
| Mocap check fails for a drone | Is the lab sender running with that drone in `drones:=...` and the right `target_ip`? Is the drone tracked in QTM? Try `make mocap_probe`. |
| `cannot start: missing calibration` | `real_mocap_camera` needs both camera files (section 6). |
| `droneK never flew: ...` or `no set points in this recording` (`./docker/scripts/analyze.sh`) | That drone was not flown; the line says why. Fix that and fly again. Sensor graphs are still made. |
| EKF check fails | The drone's ArUco marker must be in view of the camera. The checklist shows which marker ids the camera sees. |
| `ROS domain 21 is ALREADY IN USE` | Someone else on the same network (or a program left running on this computer) uses the same ROS domain. Two simulations on one domain break each other: the drones do not appear and the camera pictures stop. Start with your own number, for example `./docker/scripts/swarm_up.sh gazebo_camera 1,2 ROS_DOMAIN_ID=37`, and use that number in every other command (`ROS_DOMAIN_ID=37 make dev`). Agree on one number per person. |
| `already started` or `container ... is already running` | `./docker/scripts/swarm_up.sh stop` (or `make stop`). |
| `the workspace is not built` | `make build`. |
| Controller: `... is not running` | Start `./docker/scripts/swarm_up.sh` and wait for READY. |
| A new program receives nothing | `./docker/scripts/swarm_up.sh stop` and start again. This cleans leftover files. |
| Commands do nothing | The ROS domains differ. Do not set `ROS_DOMAIN_ID` yourself, the scripts find it. |
| Drones not `READY_DISARMED` after a controller restart | `./docker/scripts/swarm_controller.sh stop` and start it again. If that fails, restart everything. (Seen 2 times in 16 restarts, cause unknown.) |
| Formation refused: `two starts closer than d_safe` | Restart the simulation, or use a bigger `SPACING`. |
| `WAVE bob/circle refused` | The pane says why: one drone only in the air, speed, radius, time, arena or camera cone (section 6). |
| `ODOM_LOST` during a formation | A drone left the camera's view (about ±1.4 m in x and ±0.8 m in y at 1 m height), or its marker was missed. |

## 13. Which file is for what?

| File or folder | What it is for |
|---|---|
| `swarm_up.sh`, `swarm_controller.sh`, `swarm_commands.sh`, `vision_compare.sh` | The four scripts of section 3. |
| `config/drones.yaml` | The drones: ArUco id, IP address, port, MAC. |
| `config/real.yaml` | Settings of the real setup: names of the mocap bodies (`body_names`), camera and IMU settings. |
| `config/profiles/` | The five experiments as files (which steps each one has). |
| `safety/preflight/start_gates.py` | The list of checks of each experiment (what must be `true` before the next step). |
| `docker/Makefile` | All the `make` commands. |
| `localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch` | Starts the sender on the **lab PC** (`drones:=1,2,3`). |
| `localization/magis_mocap_udp/` | Sends the mocap data from the lab PC (`lab_pc/`) and receives it on this PC. |
| `localization/aruco_detection/` | Finds the ArUco markers in the camera picture. |
| `localization/camera_driver/` | Reads the USB camera. |
| `localization/ekf_fusion/` | The EKF: camera + IMU + attitude become the drone's position. |
| `control/magisros/` | Talks to each real drone. |
| `swarm/magis_swarm_control/` | The controller: takeoff, formations, wave, landing, safety. |
| `localization/localization_eval/` | The vision test: comparison with the mocap, plots, reports. |
| `docker/scripts/analyze.sh`, `logs/` | The graphs of a recorded test, and the folders where every test is recorded (section 7, `logs/README.md`). The code is `monitoring/analysis/`. |
| `sim/magis_gazebo/` | The simulation: room, drone model, camera. |
| `localization/calibration/` | Calibrate the camera: the lens (`make calibrate`) and its pose in the room (`make calibration_ext`). |
| `docs/TEAM_MANUAL.pdf`, `docs/manual/` | The team manual and the script that makes it. |
| `docs/MOCAP_README.md` | The lab setup and the mocap: lab PC, receiver, drones, accuracy test, order of the day. |
| `.claude/CLAUDE.md` | Short notes for the coding assistant. |

More detail about one part: the `README.md` inside that folder.
