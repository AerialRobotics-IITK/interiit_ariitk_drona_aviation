# magis_formation

Formation from random start positions for 1–10 Pluto / MagisV2 drones. You choose the **shape**
(`circle` or `line`) and the **number of drones**; the drones take off to 1 m and fly, collision-free,
into the formation. Neighbouring drones in the finished formation are always **0.40 m** apart.

- **Simulation:** you give the start x,y of every drone (`make formation`).
- **Real drones:** the start positions are read from mocap odometry (`/droneK/odom`); you give only
  the shape and the number of drones.

## Quick start (simulation)

```bash
make formation                     # asks: shape, number of drones, start x,y of each drone
```

```
shape [circle/line] (default circle): circle
number of drones (1-10): 4
drone1 start x,y (m): -1.0,-1.2
...
-> 4 drones into a circle (neighbours 0.40 m apart, radius 0.283 m), centre (0, 0), height 1 m
```

Gazebo opens, the drones take off together to 1 m and form the shape. Ctrl+C (or `make stop`) ends it.

**Tracking window.** At the first lift-off a window opens with a separate block for every drone:
what `magis_formation` commands (reference position `cmd_ref`, velocity `cmd_vel`) minus what the drone
really does under `magis_control` (odom), as position error x, y, z above velocity error x, y, z, with
RMS / max in each block's title. On the right a top view of the whole formation: target slots and
outline, every drone's flown trail, where it is now with its safety circle (d_safe / 2: circles that
overlap are too close) and its formation reference; the title gives the closest pair and how many
drones are in a slot. On Ctrl+C the per-drone table is printed (not on `make stop`).
`make formation PLOT=drone` gives the per-drone `magis_control` windows instead, `PLOT=both` both,
`PLOT=none` no window (launch argument `error_plot`). `Z=direct` (default in simulation) lets
`magis_control` fly the height, `Z=althold` leaves it to the firmware altitude hold (launch argument
`z_mode`; real drones: `formation.launch.py` uses the `magis_control` default, `althold`).

![Formation tracking window, 4 drones into a circle](docs/tracking_window.png)

With `Z=direct` (the simulation default) `magis_control` flies the height itself and z (blue) is as
flat as x and y: z error RMS 0.3 cm against 2.7 cm with the firmware altitude hold (`Z=althold`),
see [magis_control result 5](../magis_control/README.md#5-direct-z-vs-firmware-altitude-hold-in-formation).
Without questions:

```bash
make formation SHAPE=line SPAWN="-1.0,-1.2;1.0,-1.2;-1.0,1.2;1.0,1.2"        # GUI=false: no window
```

Start positions must be at least 0.40 m apart (0.35 m safety distance + 0.05 m planner buffer).

## Result: 4-drone line on the 54 g model

`make formation SHAPE=line SPAWN="-1.0,-1.2;1.0,-1.2;-1.0,1.2;1.0,1.2" GUI=false Z=direct`, stopped with
Ctrl+C after the formation was complete. Pluto 1.2 CAD hardware (54 g, `hardware.yaml`), default
`magis_control` gains, Gazebo drift on. Formation command minus drone (`swarm_plot` table), from
take-off to the end of the run, including the final hover:

| Drone | Position error RMS / max | Velocity error RMS / max |
|---|---|---|
| drone1 | 1.9 / 4.0 cm | 0.022 / 0.055 m/s |
| drone2 | 1.4 / 3.8 cm | 0.018 / 0.036 m/s |
| drone3 | 1.7 / 4.5 cm | 0.021 / 0.052 m/s |
| drone4 | 1.5 / 3.7 cm | 0.018 / 0.042 m/s |

The formation completed with the drones 0.9, 1.9, 1.5 and 1.3 cm from their slots (drones 1 to 4), in
two waves of 10.8 s and 9.6 s (longest moves 1.44 m and 1.27 m). One run, so differences between drones
are within noise.

The `magis_control` log of each drone shows a larger figure (position RMS about 0.10 to 0.12 m, max
about 0.8 m). That one counts the climb from the ground at take-off, where the reference is already at
1 m, so it is not the formation tracking error.

Why this is far below the step-test error in the
[magis_control results](../magis_control/README.md#6-pluto-12-cad-hardware-54-g-and-the-gain-sweep): the
formation reference is a minimum-jerk trajectory (peak about 0.25 m/s and 0.07 m/s², far below the
drone's 3.6 m/s² limit), and the tracker closes the position error. A step test commands full speed
instantly, which no drone can follow.

## Real drones

```bash
make real FCU=tcp://192.168.1.101:23,tcp://192.168.1.102:23,tcp://192.168.1.103:23,tcp://192.168.1.104:23
make dev
ros2 launch magis_formation formation.launch.py count:=4 formation:=circle        # starts from mocap
ros2 service call /formation/start std_srvs/srv/Trigger                            # after checking the plan
```

`/droneK/odom` must be the drone's pose in the arena frame; the formation is centred on (0, 0) of that
frame (`centre_x`, `centre_y` to move it). Before flying: measure `D` (prop tip to prop tip), the
errors `e_*` and the downwash gap `dz_safe`, set `geofence`, `z_min` / `z_max`, and set `rpty_timeout`
(about 0.3 s) on each magisros. `ros2 service call /formation/land_all std_srvs/srv/Trigger` lands the
drones one by one (firmware LAND, no x/y hold yet).

## How it works

```
 /droneK/odom ─┐                                                     ┌─► /droneK/cmd_vel ─► magis_control ─► rpty
 FCU state ────┤   formation_node (one for the whole swarm)          ├─► /droneK/cmd_ref    (one controller per drone)
               ▼                                                     │   (reference x,y,z,yaw:      │
   formation.py ─► planner.py ─► trajectory.py ─► tracker.py ────────┘    error reference only)     │
   slots            plan_cli       min-jerk,        cmd_vel = feedforward + kp·error,               │
   (circle/line)    (C++)          synced waves     slew limited                                    │
                        ▲                                          /droneK/controller/tracking ◄────┘
                    safety.py: re-check before each wave,                     │
                    freeze, geofence, odom loss                swarm_plot ◄───┘  tracking window
```

1. **Slots** (`formation.py`): circle of radius 0.40 / (2·sin(π/N)) or a line along x, neighbours
   0.40 m apart, centred on (0, 0), at the formation height `h` = 1 m.
2. **Plan on the ground** (refuse before anything flies), **take off** together straight up to `h`,
   then **plan again** from the real airborne positions.
3. **Planner** (C++, `src/formation_planner.cpp`): squared-distance cost, Hungarian + Murty k-best
   assignments, then the ladder
   - **L1** one straight line per drone at one height: Tier 1 (any order) or Tier 2 (precedence order);
   - **L2** altitude layers 0.30 m apart (climb / cross / settle), only if no single-height plan exists;
   - **L3** park one blocking drone aside first; **L4** refuse.

   Drones whose paths are pairwise clear move together in a wave (`W_max` = 10).
   Safety distance between drone centres: `d_safe = D + min_gap = 0.20 + 0.15 = 0.35 m`.
4. **Fly** (`trajectory.py`, `tracker.py`): every wave follows one minimum-jerk profile (all its drones
   start and stop together, velocity and acceleration zero at both ends); each drone gets
   `cmd_vel = feedforward + kp·(reference − position)`, slew limited, to its `magis_control` controller.
5. **Safety** (`safety.py`): before each wave the paths are re-checked against the real positions
   (blocked: hold 2 s, then re-plan); every tick a pair closer than 0.28 m, a drone off its path or far
   behind its reference freezes the motion (smooth stop); frozen > 5 s: re-plan (3 times, then land);
   no odom for 0.3 s or outside the geofence: that drone lands, the others hold. If the node dies,
   `magis_control` brakes and holds each drone after 0.5 s.

| File | What | ROS? |
|---|---|---|
| `magis_formation/formation.py` | circle / line slots, fixed 0.40 m spacing | no |
| `magis_formation/planner.py` | runs `plan_cli`, parses the plan | no |
| `magis_formation/trajectory.py` | minimum-jerk motion, synchronised waves, freeze ramp | no |
| `magis_formation/tracker.py` | cmd_vel: feedforward + P, speed caps, acceleration (slew) limit, yaw | no |
| `magis_formation/safety.py` | blocked paths, pair gap, off-path, lag, geofence | no |
| `magis_formation/node.py` | ROS I/O and the mission (plan, take off, fly, re-plan, land); publishes `cmd_vel` + `cmd_ref` | yes |
| `magis_formation/swarm_plot.py` | tracking window: formation command vs every drone (from `controller/tracking`) | yes |
| `src/formation_planner.cpp`, `src/plan_cli.cpp` | the planner and its text interface | — |
| `launch/formation.launch.py` | controllers + formation node (real drones or a running sim) | — |
| `launch/formation_sim.launch.py` | Gazebo with the given starts + the above | — |
| `scripts/formation_sim.sh` | the questions of `make formation` | — |

## Parameters

`config/formation.yaml`; the launch files accept `count`, `formation`, `centre_x`, `centre_y`,
`theta`, `h`, `speed`, `accel`, `W_max`, `takeoff_together`, `auto_start`, `config`.

| Parameter | Default | Meaning |
|---|---|---|
| `formation` | `circle` | `circle` or `line` |
| `h` | 1.0 m | take-off and formation height |
| `D`, `min_gap` | 0.20, 0.15 m | drone size and required body gap (`d_safe` = 0.35 m) |
| `dz_safe` | 0.10 m | gives altitude layers 0.30 m apart (`dz_safe + 2 e_z + 2 ds`) |
| `speed`, `accel` | 0.25 m/s, 0.25 m/s² | peak speed and acceleration of a move |
| `W_max` | 10 | drones moving together in one wave (1 = one at a time) |
| `takeoff_together` | true | false: take off one by one |
| `d_stop` | 0.28 m | live pair gap that freezes the motion |
| `geofence` | ±3 m | x / y limits (land outside) |

## Tests

```bash
make dev
python3 -m pytest src/magis_formation/test      # 37 tests, no ROS needed (plan_cli tests need colcon build)
```
