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
| `crash`, `low_battery`, `signal_loss`, `fcu_disarmed` | the flags come from the FCU state message (`/droneK/magisros/state`); real drone only: a tilt past the crash limit, a low battery, RC signal off, disarm in the air | the matching fault | |

For each: note the time from the cause to the log line (detection time), the response, whether the others were disturbed, and whether the drone landed.

## Drone-to-drone
| Measure | How to trigger | Expect |
|---|---|---|
| `separation_guard` brake (starts at `min_xy` 0.40 m XY centre to centre for slow drones, earlier for fast ones so the stop ends by `stop_xy` 0.28; pairs within 10 cm in height; dead band 0.06 m/s) | two hovering drones, `GOTO 2 1` | `[GUARD] drone2 braking for drone1: 4x cm apart`, the GOTO is cancelled, `[GUARD] drone2 stopped (braked .. s, closest .. cm)`; Gazebo 3 Dec, cross-pack GOTO at 0.40 m/s: brake at 41 cm, closest 29 cm, no landing |
| `separation_guard` move apart (`separate.to_xy` 0.42 m) | the same drones at rest inside 0.40 m | after 0.5 s `[GUARD] moving apart drone1 and drone2: 30.1 cm -> 42 cm` |
| `separation_guard` formation pause (`resume.pause_xy` 0.35) | a mover braked to 0.35 m or closer (forced in Gazebo with a stricter temporary line, e.g. `min_xy` 0.50, `pause_xy` 0.47) | above 0.35: only the brake, the formation goes on; at 0.35 or closer: `[GUARD] formation paused`, move apart, `[GUARD] formation resumed: re-planning 1 of 5`; after `max_replans` dropped |
| `separation_guard` wave hold | a wave drone braked to `pause_xy` or closer (forced: `min_xy` 0.50, circle radius 0.305) | `[GUARD] wave held ... all at the wave's base height 1.00 m`, at rest -> `[GUARD] wave restart 1 of 1: the circle formation is made again`, `running queued command: FORMATION ..`, then `running queued command: WAVE`; a second hold ends the wave (Gazebo 3 Dec: seen, the remade formation without any brake) |
| `separation_guard` GOTO refusal | `GOTO 1 x y z` with the point closer than 0.45 m (XY) to another drone at that height | `GOTO refused: the target is 18 cm from drone2` |
| `separation_guard.emergency` (< 0.20 m XY and still closing > 0.10 m/s) | not triggered on purpose | `ERROR [GUARD] TOO CLOSE: droneA and droneB are .. cm apart ...: both land` |
| `freeze.off_path` (0.30 m) | disturb a mover (push) during a move | frozen, `off path` |
| `freeze.lagging` (0.40 m) | hold a mover back (push against its motion) | frozen, `lagging` |

## Operator and state protections
* `KILL 2` disarms drone2 only; `KILL` disarms all (F2). Check the motors stop and a later `ARM` clears it.
* `STOP` in a formation or a wave; `LAND` from HOVER and the refusal of `LAND` while a formation runs (queued until HOVER).
* A command in the wrong state: `ARM` before PREFLIGHT, `TAKEOFF` before ARMED, `FORMATION`/`WAVE` outside HOVER: refused with a log line.
* Fault in the middle of a wave, a formation and a take-off: check the response and what the others do.

## Record
For each row: trigger, time of the trigger, time of the log line, log text, response, outcome (landed / held / continued), pass or fail.

## Pass criteria
Every measure above does what the "Expect" column says with `enabled: true`, and does nothing when set to `enabled: false`;
no measure fires during a normal flight (tests 2 to 6 are the check for false triggers).
