# Debugging one part at a time (no profile, no tmux)

`make start`, `swarm_up.sh` and the profiles start a whole chain. To test **one part** use these targets. They need **no** `make use`,
ignore the chosen profile, start what they check (unless `CHECK_ONLY=1`) and show **live** whether it works and, if not, **why**.
They live in `debug.mk` (included at the end of `src/magis_bringup/Makefile`) and `dbg_check.py`. The profiles, `make start`,
`swarm_up.sh` and every other script are untouched.

| Command | Starts | Checks (live, refreshed every second) |
|---|---|---|
| `make cam_check` | camera driver + ArUco detector (the two programs of `make camera`) **and the `rqt_image_view` window** with the detected markers drawn in (`VIEW=false` = no window; needs a display) | picture rate, `camera_info`, detector rate, **markers in view** (ids), raw detection per drone |
| `make mocap_check` | 1. raw UDP probe (4 s), 2. the receiver | every body of `config/real.yaml`: pose + velocity rate, position, **EMPTY slot**, NaN (body lost), stale |
| `make drones_live` | `drones_check` (reachable?) + `magisros` of the drones | `connected`, `ok_to_arm`, `armed`, mode, battery/crash/signal flags, imu / attitude / altitude / ToF rates |
| `make doctor` | **nothing** | one snapshot of everything running: camera, mocap, drones, EKF (`/ekf2/droneK/odom`), `/droneK/odom`. Exit code 1 if something required is missing |
| `make bag` | `ros2 bag record` | profile-free `make record`: `T="/topic ..."`, `NAME=x`, into `~/.magis/bags` |
| `make bag_plot [BAG=<name>]` | nothing | graphs of **everything in a bag** (default: the newest in `~/.magis/bags`) into `flight_logs/<run>/bag_<bagname>/`: `00_overview.png` (commands, arm state, position, speed, attitude of the flight controller and of the mocap, altitude, IMU, battery, RC sticks, controller output, with the events as vertical lines), one figure per topic, `events.txt` (commands and /rosout). `OUT=<folder>`, `T="/topic ..."` |
| `make view` (existing) | the picture with the markers drawn | `make view VIEW_TOPIC=/real/camera/debug_image` works without a profile |

Every row is `ok` or says why not:

* `NO PUBLISHER`: nobody advertises the topic. The step is not running, or **wrong `ROS_DOMAIN_ID`** (swarm_up.sh uses 21: `ROS_DOMAIN_ID=21 make doctor`).
* `SILENT`: advertised, but no message arrived (sender stopped, or the first message is still on its way).
* `STALE`: it flowed but stopped (last message > 1.5 s ago). `SLOW`: flowing below the minimum rate.
* the line below the table names the likely cause per problem (camera not plugged in, marker not in view, body not tracked, drone not reachable, ...).

## Options (all targets)

| Option | Meaning |
|---|---|
| `IDS=1,3` | drones to check (default: the enabled ones of `drones.yaml`) |
| `ENV=real\|gazebo` | which topic names (`/real/...` or `/gazebo/...`); `cam_check` and `doctor` |
| `VIEW=false` | `cam_check`: do not open the `rqt_image_view` window (it also stays closed with `ONCE` or without a display) |
| `CHECK_ONLY=1` | do **not** start the driver / receiver / drones, only look at what already runs (for example under `swarm_up.sh`) |
| `ONCE=8` | print **one** snapshot after 8 s and exit (exit code 1 when something required is missing): for scripts and logs |
| `SEC=6` | `doctor`: sampling time (default 4 s) |
| `ROS_DOMAIN_ID=21` | the domain of the stack you want to look at |
| `MODE`, `CAM_DEVICE`, `CAM_MATCH`, `MARKER_CM`, `FCU`, `MOCAP_PORT`, `MOCAP_NAMES` | the same as for `make camera`, `make drones`, `make mocap` |

## Typical uses

```bash
make cam_check                    # camera + ArUco only: is the picture there, do I see marker 1?
make cam_check IDS=1,3            # also the raw detection of drone 3
make mocap_check                  # is the lab PC sending, which bodies are tracked, any EMPTY slot?
make drones_live IDS=1,3          # are the drones reachable and talking, no propellers
ROS_DOMAIN_ID=21 make doctor      # the whole running stack in one table (also while swarm_up.sh runs)
ROS_DOMAIN_ID=21 make doctor ENV=gazebo IDS=1,2
make cam_check CHECK_ONLY=1 ENV=gazebo      # only watch a running simulation
make bag NAME=hover T="/real/camera/markers /drone1/magisros/imu/data"
```

Rules of thumb: one program per camera (stop a running `make camera` / `swarm_up.sh` before `cam_check`; or use `CHECK_ONLY=1`), one
client per drone's port 23 (stop `make drones` before `drones_live`), one receiver per UDP port (stop `make mocap` before `mocap_check`).
Container names are `magis-dbg-*`; `make stop` stops them too.
