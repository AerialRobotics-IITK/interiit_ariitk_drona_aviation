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
(Measured with the earlier position-tracking executor; the velocity-setpoint executor sends vz = 0 while
moving, so z is held at zero climb rate rather than at a height until the drone settles on `cmd_pos`.)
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

## Gain tuning for formation tracking (4-drone line, 54 g model)

Same run as above (4 drones, line, `Z=direct`, Gazebo drift on, stopped 10 s after `FORMATION COMPLETE`), flown
repeatedly with different `magis_control` velocity gains and formation tracker gains. The number is the
`swarm_plot` position error RMS averaged over the 4 drones (formation command minus drone, from take-off to the
end of the hover). All 28 runs are in
[`docs/results/formation_gain_sweep.csv`](docs/results/formation_gain_sweep.csv).

| Setting | Position error RMS | Max (worst drone) | Velocity error RMS |
|---|---|---|---|
| **Defaults** (`vel_kp_xy` 3, `vel_ki_xy` 1, tracker `kp` 1), 3 runs | 1.73 / 1.75 / 1.75 cm | 4.5 – 5.1 cm | 2.07 cm/s |
| `vel_kp_xy` 2 | 2.25 cm | 5.9 cm | 2.72 cm/s |
| `vel_kp_xy` 5 | 1.35 cm | 5.6 cm | 1.43 cm/s |
| `vel_ki_xy` 0 | 2.72 cm | 6.5 cm | 2.95 cm/s |
| `vel_ki_xy` 2.5 | 1.40 cm | 5.4 cm | 1.75 cm/s |
| `vel_kd_xy` 0.3 / 0.8 | 1.98 / 2.22 cm | 5.8 / 6.1 cm | 2.20 / 2.50 cm/s |
| `drag_ff_xy` 0.94 | 1.78 cm | 5.8 cm | 2.00 cm/s |
| tracker `kp` 2 / 3 | 1.18 / 1.03 cm | 5.9 / 5.7 cm | 2.25 / 2.70 cm/s |
| `vel_kp_xy` 5, `vel_ki_xy` 2.5, tracker `kp` 2, 3 runs | 0.80 / 0.77 / 0.75 cm | 3.9 – 5.1 cm | 1.4 cm/s |
| `vel_kp_xy` 5, `vel_ki_xy` 2.5, tracker `kp` 2.5, 3 runs | 0.67 / 0.70 / 0.67 cm | 4.1 – 4.3 cm | 1.5 cm/s |
| **`vel_kp_xy` 6, `vel_ki_xy` 4, tracker `kp` 2.5**, 3 runs | **0.60 / 0.63 / 0.60 cm** | **3.9 – 4.3 cm** | **1.3 cm/s** |

The best setting cuts the position error RMS from 1.74 cm to 0.61 cm (65 % lower) and the velocity error
RMS from 2.07 to 1.30 cm/s. The three runs of the default agree within 0.02 cm, so differences above about
0.05 cm are real.

- **Proportional and integral gains:** raising `vel_kp_xy` and `vel_ki_xy` together helps most. Lowering either
  hurts (`vel_ki_xy` 0 is the worst run, 2.72 cm).
- **Derivative gain:** any `vel_kd_xy` is worse (the acceleration estimate is noisy), so keep it at 0.
- **Tracker `kp`:** a higher value lowers the position error further, but above about 2.5 it raises the
  velocity error and the worst-case spike (tracker `kp` 3 alone: 11 cm/s max).
- **`drag_ff_xy`:** no effect at formation speeds (0.25 m/s).
- **Max error:** the worst-case position error only drops from about 4.5–5 to about 4 cm. The RMS gain is
  mostly the hover and the slow moves.
- **Not changed in the defaults.** These values are tuned for the 0.25 m/s formation moves in simulation. In the
  [3 m/s and 1 m/s step tests](../magis_control/README.md#6-pluto-12-cad-hardware-54-g-and-the-gain-sweep)
  `vel_kp_xy` 6 with `vel_ki_xy` 3 was worse than the defaults, so `default.yaml` and `formation.yaml` keep
  `vel_kp_xy` 3, `vel_ki_xy` 1 and `kp` 1. They are not tested on a real Pluto.

To fly the best setting, pass the gains on the launch line (the `make formation` shortcut does not take them):

```bash
ros2 launch magis_formation formation_sim.launch.py formation:=line gui:=false \
    spawn:="-1.0,-1.2;1.0,-1.2;-1.0,1.2;1.0,1.2" \
    ctrl_params:=vel_kp_xy=6.0,vel_ki_xy=4.0 form_params:=kp=2.5
```

`ctrl_params` overrides any `magis_control` parameter of every drone and `form_params` any formation parameter,
both as `name=value,name=value`. They are also accepted by `formation.launch.py`.
One run in the sweep (`vel_ki_xy` 4 with tracker `kp` 2) failed at start-up (take-off refused: no fresh odom)
and was repeated, the repeat is the row in the table.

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
 /droneK/odom ─┐                                                     ┌─► /droneK/cmd_vel (moving: ideal velocity)
 FCU state ────┤   formation_node (one for the whole swarm)          ├─► /droneK/cmd_pos (holding / arriving)
               ▼                                                     ├─► /droneK/cmd_ref (reference x,y,z,yaw:
   formation.py ─► planner.py ─► scheduler.py ─► trajectory.py ──────┤    error reference only, not control)
   slots            plan_cli       who may start   min-jerk profile:  │        ─► magis_control ─► rpty
   (circle/line)    (C++)          now (per drone) velocity setpoint, │                │
                        ▲                          no error term      └─► /droneK/formation/reference
                    safety.py: re-check before each start,                 (trajectory_recorder)
                    freeze, geofence, odom loss          /droneK/controller/tracking ─► swarm_plot window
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
4. **Schedule** (`scheduler.py`), per drone: a drone starts as soon as every drone it clashes with has
   **arrived** (inside `tol_goal` of its slot for `t_settle`, checked on odom). Clashes are the planner's
   rules: its path passes another drone's start (that one goes first), passes another's slot (it goes
   first), or comes within `d_safe` of another moving path (never together). Drones that do not clash fly
   at the same time (at most `W_max`).
5. **Fly** (`trajectory.py`): each drone follows its own minimum-jerk profile (velocity and acceleration
   zero at both ends) and gets only the **ideal velocity** as `cmd_vel`: no position-error term, this node
   closes no loop. When the profile ends it gets its slot as `cmd_pos`, and `magis_control`'s position mode
   removes what drift is left; standing drones get `cmd_pos` of their point.
6. **Safety** (`safety.py`): before each start the path is re-checked against the real positions
   (blocked for 5 s: re-plan); every tick a pair closer than 0.28 m or a drone more than `tol_path` off its
   path freezes the motion (smooth stop); a drone that does not arrive within `arrive_timeout`: re-plan; frozen > 5 s: re-plan (3 times, then land);
   no odom for 0.3 s or outside the geofence: that drone lands, the others hold. If the node dies,
   `magis_control` brakes and holds each drone after 0.5 s.

| File | What | ROS? |
|---|---|---|
| `magis_formation/formation.py` | circle / line slots, fixed 0.40 m spacing | no |
| `magis_formation/planner.py` | runs `plan_cli`, parses the plan | no |
| `magis_formation/scheduler.py` | per-drone start order: waits for the drones it clashes with to arrive | no |
| `magis_formation/trajectory.py` | minimum-jerk motion (the velocity setpoints), freeze ramp | no |
| `magis_formation/safety.py` | blocked paths, pair gap, off-path, lag, geofence | no |
| `magis_formation/node.py` | ROS I/O and the mission (plan, take off, schedule, fly, re-plan, land); publishes `cmd_vel` (moving), `cmd_pos` (holding), `cmd_ref`, `formation/reference` | yes |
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
| `W_max` | 10 | drones moving at the same time (1 = strictly one at a time) |
| `tol_goal`, `t_settle` | 0.10 m, 1.0 s | "arrived": inside `tol_goal` of the slot for `t_settle` |
| `arrive_timeout` | 15 s | not arrived this long after the profile ended: re-plan |
| `takeoff_together` | true | false: take off one by one |
| `d_stop` | 0.28 m | live pair gap that freezes the motion |
| `geofence` | ±3 m | x / y limits (land outside) |

## Desired vs actual trajectory

`formation_node` publishes each drone's desired trajectory on `/droneK/formation/reference`
(`nav_msgs/Odometry`: pose = desired position, twist = feed-forward velocity, `child_frame_id` `wave`
while moving / `hold`). `trajectory_recorder` pairs it with the actual position from Gazebo ground
truth (`/droneK/gz/odom`, interpolated to the same stamp) and writes `results/<time>/trajectory.csv`.
On Ctrl+C it writes `report.txt` and `top_view.png`, `xyz_vs_time.png`, `error_vs_time.png`,
`pair_distance.png`.

- `make formation ...` records by default (`record:=false` in `formation_sim.launch.py` turns it off).
- Real drones: `ros2 launch magis_formation formation.launch.py record:=true` (actual = `/droneK/odom`).
- Re-evaluate a run: `python3 -m magis_formation.evaluation results/<time>`.

The report gives, per drone, the plain error |actual − desired| (3D, xy, z), the deviation from the
planned path (`e_track`), the hold drift (`e_drift`), the lag of actual behind desired, and the final
error. For the swarm it gives the smallest centre distance between drones, desired and actual.

## Tests

```bash
make dev
python3 -m pytest src/magis_formation/test      # 69 tests with magis_control's, no ROS needed (plan_cli tests need colcon build)
```
