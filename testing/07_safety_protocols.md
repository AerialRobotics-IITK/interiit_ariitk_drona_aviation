# 7. Safety protocols

**Purpose.** Every safety measure in `config/safety.yaml` acts as designed. Each has an `enabled` switch; test with it on, and once off to see it is really that measure.

The logs name the cause: `[SAFETY] FAULT droneK <cause> detected by ...; response ...`. Faults are F1 (controller released, drone in
firmware hold; lands after `fault_persist_time` 2.0 s with `fault_response: land_drone`, the others carry on; `swarm_hover`: everyone hovers).
F2 is `KILL`. During a **circular wave** a faulty drone lands at once.

Use a profile YAML (`launch ... profile:=/path/file.yaml`, same structure as the config files) to change a limit just for one test.

## Fault measures (F1)
| Measure (`safety.yaml`) | How to trigger | Expect | Restore |
|---|---|---|---|
| `odometry_lost` (0.3 s) | stop the odometry node (sim: kill `drone_odom_publisher`; real: stop the odometry source) | `ODOMETRY_LOST`, controller released, lands after 2 s | restart the node, relaunch the controller |
| `link_lost` (1.0 s) | sim: kill one SITL (`pkill -f 'magis_sitl -I 2'` for drone3); real: power off one drone | `LINK_LOST` for that drone, others keep holding | restart |
| `geofence` | profile with a small arena, e.g. `swarm.arena_min/arena_max` of +-0.3 m; or let the geofence limit be off and send a drone out | `GEOFENCE` with the axis and limit in the text | normal arena |
| `camera_cone` | a drone far out at height (outside the cone, radius 4 m at the floor to 0 at 3 m) | `CAMERA_CONE` | |
| `crash`, `low_battery`, `signal_loss`, `fcu_disarmed` | the flags come from the FCU state message (`/droneK/magisros/state`); real drone only: a tilt past the crash limit, a low battery, RC signal off, disarm in the air | the matching fault | |

## Camera view geofence: return to the origin
| Case | How to trigger | Expect | Restore |
|---|---|---|---|
| outside the usable view for `outside_return_after` (1.0 s) | cannot be forced by a command: the wall limits the setpoint, so a drone only gets outside through something the controller does not command (wind, a wrong estimate). Covered by the unit tests `CameraViewGuard.*` (`make test`); in the simulator: push a hovering drone out through the edge of the picture (e.g. a Gazebo model-state push) and keep it there for more than 1 s | after 1.0 s `[SAFETY] camera view: droneK has been .. m outside the usable view for 1.0 s ...: RETURN TO ORIGIN`; it flies to the origin at about 0.6 m/s keeping its height; `... is back at the origin ...: the mission has it back`; the other drones are not disturbed | |
| camera file missing | start the controller without `cameras_file:=` | WARN `camera view force field OFF: ... no camera pose was loaded`; drones are not held inside the view | give the file |

For each: note the time from the cause to the log line (detection time), the response, whether the others were disturbed, and whether the drone landed.

## Speed limits that keep a drone from reaching a fault
| Measure | How to trigger | Expect |
|---|---|---|
| `geofence_limit` (stop 10 cm inside the wall) | `GOTO 2 1.7 -0.5 1.0` (a point 0.4 m past the +x wall) | speed falls as it nears, it stops about 8 to 10 cm inside, no fault; `[SAFETY] boundary limit ...` |
| `camera_cone` limit (stop 15 cm inside) | `GOTO 2 1.2 -0.5 2.3` (outside the cone at that height, inside the arena) | stops about 13 cm inside, `boundary limit ... camera cone` |
| both together | into a corner near the cone | both stay satisfied |
| `camera_view` geofence (`config/geofence.yaml`, stop 10 cm inside the usable view, force field 35 cm wide) | one drone in HOVER at 1 m, `GOTO 1 0 1.5 1.0` repeated outward in steps of 0.3 m past the edge of the camera's picture (the node logs the usable view at start: `camera view force field ON: usable view at z = 1.0 m is x .., y ..`) | the speed falls inside the force field, the drone stops about 10 cm inside the edge and waits there, never outside; `[SAFETY] camera view: droneK is at the edge ...`; the marker stays detected |

## Drone-to-drone
| Measure | How to trigger | Expect |
|---|---|---|
| `collision_filter` | two hovering drones, `GOTO 2 1` (drone 2 flies to where drone 1 is) | `[SAFETY] collision filter braking droneK ...`; only the faster approacher is braked; stops at a 4 cm surface gap or more; the other is untouched |
| filter retreat (`retreat_*`) | leave the stopped drone against its neighbour in HOVER | after `retreat_after` (1.0 s) `[SAFETY] collision retreat ...`: the drone backs off to 0.45 m centre distance |
| `freeze.too_close` (0.28 m / 0.30 m) | a mover that gets closer than that to a neighbour during a formation move | `[SAFETY] move group frozen: too close`, resumes when it clears, replan after `t_freeze_max` (5 s) |
| `freeze.off_path` (0.30 m) | disturb a mover (push) during a move | frozen, `off path` |
| `freeze.lagging` (0.40 m) | hold a mover back (push against its motion) | frozen, `lagging` |

## Operator and state protections
* `KILL 2` disarms drone2 only; `KILL` disarms all (F2). Check the motors stop and a later `ARM` clears it.
* `STOP` in a formation or a wave; `LAND` from HOVER and the refusal of `LAND` while a formation runs (queued until HOVER).
* A command in the wrong state: `ARM` before PREFLIGHT, `TAKEOFF` before ARMED, `FORMATION`/`WAVE` outside HOVER: refused with a log line.
* Arming outside the arena is refused (`ARM refused ... not READY_DISARMED`).
* Fault in the middle of a wave, a formation and a take-off: check the response and what the others do.

## Record
For each row: trigger, time of the trigger, time of the log line, log text, response, outcome (landed / held / continued), pass or fail.

## Pass criteria
Every measure above does what the "Expect" column says with `enabled: true`, and does nothing when set to `enabled: false`;
no measure fires during a normal flight (tests 2 to 6 are the check for false triggers).
