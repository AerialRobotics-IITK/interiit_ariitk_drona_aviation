# Camera-view geofence

The overhead camera only sees a drone while its marker is inside the picture. This measure keeps every flying drone inside the
**usable part of the camera's field of view**, in every state of the swarm, and sends a drone that has left it back to the origin.

Code paths are relative to `safety/magis_safety/` unless another package is named. Every number named here is a key of `config/safety/safety.yaml` (repo root) unless another file is given; the arena box is in `config/safety/arena.yaml`.

| | |
|---|---|
| Settings | `config/safety/safety.yaml` (`safety.camera_view.*`) |
| Code | `include/magis_swarm_control/safety/camera_view.hpp`, `src/safety/camera_view.cpp` (`CameraView`, `CameraViewGuard`) |
| Where it acts | `swarm/magis_swarm_control/src/ros/swarm_control_node.cpp`, `controlTick()`, step 7a (velocity setpoints) |
| Camera pose | read by `launch/swarm_control.launch.py` from the cameras file of the profile |
| Tests | `test/camera_view_test.cpp` (`make test`), protocol `docs/testing/07_safety_protocols.md` |
| Status | unit tested; **not yet flown and not yet run in simulation** |

---

## 1. Why it exists

The EKF flies the drones on the camera. When a drone leaves the picture the camera loses its marker, the estimate drifts or snaps to a
look-alike, and the controller flies on a wrong position. In a recorded flight (30 Nov 2026, run `20261130_014338`) the command
`GOTO 1 1 1 1` asked for a point that lies outside the picture; the marker left the image at the top edge, the EKF snapped to a static
look-alike marker on the floor, and the drone flew away. Holding the drone inside the usable view would have stopped that command at the wall.

## 2. How it relates to the other boundary measures

| Measure | Region | Reaction | Config |
|---|---|---|---|
| `geofence` (fault) | the arena box (`swarm.arena_min/max`) | F1 fault, the drone lands after `fault_persist_time` | `arena.yaml` (off since 1 Dec) |
| `geofence_limit` | the arena walls | outward speed cut so the drone stops inside | `arena.yaml` / `safety.yaml` |
| `camera_cone` | a circular cone over the arena centre (off) | the same two, for a cone | `safety.yaml` |
| **`camera_view`** (this document) | **the real field of view of the camera, at the drone's height** | **force field, hard wall, return to the origin** | **`safety.yaml`** |

They are independent and can be on together. The speed limits are swept together (section 5), so none of them gives back what another cut.

## 3. What it does

It works on the **velocity setpoint of every ACTIVE drone, in every state** (HOVER, formation, wave, GOTO). It never
changes a mission: a drone is simply held inside while the mission carries on. Only the horizontal velocity is touched.

```
nominal velocity (position loop)  ->  collision filter  ->  CameraViewGuard  ->  sweeps of the hard limits  ->  low level
                                                            force field  OR      view wall, camera cone,
                                                            return to origin     arena wall (3 sweeps)
```

### 3.1 The region
The usable view is the picture **shrunk by `margin_px` on every side** (the whole marker must be in the picture to be detected). Its four
edges are planes through the camera centre, built from the camera pose and intrinsics (`CameraView`). At the drone's height the region is a
rectangle on the horizontal plane that grows with the distance to the camera. `depth(p)` is the horizontal distance from `p` to the
nearest edge at `p`'s height, positive inside.

For the camera calibrated on 29 Nov 2026 (3.26 m high, 5.7 degrees from straight down) the usable view at z = 1.0 m is
x -1.65 .. 1.91 m, y -1.24 .. 0.70 m. The node prints it at start; it follows the calibration.

### 3.2 Backward force field (soft)
Inside a zone of `field_width` along every edge a speed pushes the drone back in. It is 0 at `field_width` inside the edge and grows
linearly to `push_speed` at the edge and beyond. The pushes of all edges are added (never longer than `push_speed`) and added **once**
to the setpoint. A drone that is moving inward faster is not slowed.

### 3.3 Hard wall
The outward speed through each edge is cut to the largest value from which the drone can still stop `stop_margin` inside the edge
(deceleration `a_brake`, lag of the velocity loop `lag`). Closer than `stop_margin`, or outside, the drone is pushed back in
(at most 0.3 m/s). The limit is idempotent, like the other limiters, so it can be swept together with them.

A target outside the usable view (a `GOTO`, a formation slot) is therefore never reached: the drone waits at the wall, 10 cm inside the
edge, and the force field adds a gentle push back from 35 cm.

### 3.4 Return to the origin
`CameraViewGuard` keeps one clock per drone.

```
 inside the view            -> clock off
 outside, odometry fresh    -> clock runs
 clock >= outside_return_after (1.0 s)  ->  RETURN_STARTED
 RETURNING: the horizontal setpoint is  origin - position, speed min(return_speed, 0.1 + distance); the height stays the mission's
 distance <= return_tolerance AND depth >= field_width   ->  RETURN_DONE  (the mission has the drone back)
 30 s without arriving                                    ->  RETURN_TIMEOUT (the same)
```

* A **stale odometry** neither starts the clock nor drives a return: the position is not known (ODOM_LOST handles that drone).
* The hard wall is still applied to the returning setpoint, so a return can never push a drone out.
* The mission is **not paused**. The drone is overridden, then handed back; if the mission still wants a point outside the view, the wall holds it again.
* Only the drone that left is overridden; the others carry on.

## 4. Behaviour in the cases that matter

| Case | Result |
|---|---|
| `GOTO` / formation slot outside the view | held at the wall, no fault, no return, the mission carries on |
| a formation or wave pulls a drone toward an edge | the force field and wall hold it inside |
| a disturbance blows a drone out for less than 1 s | the field and wall bring it back, no return |
| outside for more than 1 s | RETURN TO ORIGIN, then the mission has it back |
| stale odometry | not acted on; ODOM_LOST lands the drone |
| drone not ACTIVE (IDLE, landed, faulted) | not acted on; the clock restarts when it is flown again |
| no camera pose | the measure is OFF (see section 6), logged as a warning |

## 5. Where it sits in the control tick

`swarm/magis_swarm_control/src/ros/swarm_control_node.cpp`, `controlTick()`, step 7a. For every ACTIVE drone with a valid odometry:

1. the nominal velocity of the low level goes through the collision filter;
2. `CameraViewGuard::apply()` adds the force field, or replaces the horizontal velocity during a return, and reports the events;
3. up to 3 sweeps apply, in turn, `CameraView::limit()`, the camera cone and the arena wall until none of them changes the velocity;
4. the result is the velocity override of the low level.

## 6. The camera pose

The geofence must use the **same camera as the EKF**, so the pose is not copied by hand:

```
profile cameras_file  ->  make controller  ->  swarm_control.launch.py cameras_file:=...
        ->  aruco_detection.geometry.load_cameras()  ->  safety.camera_view.{pose_loaded, position, R_wc, fx, fy, cx, cy, width, height}
```

`make controller` (also used by `./docker/scripts/swarm_controller.sh`) passes the profile's `cameras_file`. Every pose format of `load_cameras` works
(`R_wc`, `yaw/pitch`, `forward/up_hint`, `nadir_tilt_deg`). If no file is given, it does not exist, or it cannot be read, `pose_loaded`
stays `false`: the node prints `camera view force field OFF: ... drones are NOT held inside the view` and the measure does nothing.

## 7. Settings (`config/safety/safety.yaml`)

| Key (`safety.camera_view.`) | Default | Unit | Meaning |
|---|---|---|---|
| `enabled` | `true` | | `false`: the measure is not made at all |
| `margin_px` | 90 | px | the usable view is the picture shrunk by this on every side |
| `field_width` | 0.35 | m | the force field starts this far inside an edge (must be at least `stop_margin`) |
| `push_speed` | 0.5 | m/s | push-back speed at the edge and outside |
| `stop_margin` | 0.10 | m | the hard wall: the drone stops this far inside the edge |
| `a_brake` | 1.5 | m/s^2 | deceleration the stop is planned with (below what the drone reaches) |
| `lag` | 0.5 | s | delay of the velocity loop before the deceleration starts |
| `outside_return_after` | 1.0 | s | outside the usable view this long in a row: return to the origin |
| `origin` | `[0, 0]` | m | x y of the origin in the camera's world (the frame of `cameras_calibrated.yaml`) |
| `return_speed` | 0.6 | m/s | horizontal speed of the return |
| `return_tolerance` | 0.15 | m | the return ends this close to the origin |
| `pose_loaded`, `position`, `R_wc`, `fx`, `fy`, `cx`, `cy`, `width`, `height` | | | written by the launch file; do not edit |

A value is changed for one test with a profile YAML (`profile:=/path/file.yaml`, same structure), or in the file followed by `make build`.
The node validates the numbers at start and lists any problem.

### Tuning
* **`margin_px`**: half the marker edge in pixels (about 15 px for a 6 cm marker at 2.3 m) plus the detector's margin and the tilt of a flying drone. Larger = a smaller usable view.
* **`field_width`**: wide enough that a drone moving at `max_vel_xy` is slowed before the wall; it must not exceed the room left between the origin and the edge.
* **`origin`**: a point well inside the usable view at flight height. A return ends only inside the force-field zone, otherwise it times out after 30 s.

## 8. Logs

```
camera view force field ON: usable view at z = 1.0 m is x -1.65..1.91, y -1.24..0.70 m (picture shrunk by 90 px); field 35 cm wide ...
[SAFETY] camera view: drone1 is at the edge of the usable view (8 cm inside): its outward speed is cut, the force field pushes it back in
[SAFETY] camera view: drone1 has been 0.21 m outside the usable view for 1.0 s (at ...): RETURN TO ORIGIN (0.00, 0.00), the mission for this drone is overridden until it is back
[SAFETY] camera view: drone1 is back at the origin (0.12 m from the origin, 0.80 m inside the view): the mission has it back
camera view force field OFF: enabled in config/safety/safety.yaml, but no camera pose was loaded ...        (warning, at start)
```

## 9. Tests

`make test` runs `build/magis_swarm_control/camera_view_test` (gtest, no ROS).

| Test | What it proves |
|---|---|
| `DepthSignAgreesWithTheProjection` | 4000 random points: inside the view exactly when an independent pinhole projection lands in the shrunk picture |
| `MovingOutByTheDepthLandsOnTheEdge` | `depth()` is a true horizontal distance, the outward normal is horizontal and a unit vector |
| `TheCommandedPointOfTheLastFlightIsOutside` | `(1, 1, 1)` is outside, `(0, 0, 1)` is well inside |
| `FieldPushPointsInwardAndIsZeroDeepInside` | zero deep inside, inward in the zone, `push_speed` at the edge and outside |
| `LimitStopsTheDroneInsideTheEdgeAndIsIdempotent` | a drone told to fly out at 1 m/s stops `stop_margin` inside; applying the limit twice changes nothing |
| `ForceFieldPlusWallHoldsADroneThatThePositionLoopPullsOut` | a mission target 1 m outside never takes the drone out |
| `SwitchedOffOrWithoutAPoseNothingHappens` | no pose, or a margin that leaves no picture: every method is a no-op |
| `CommandedOutsideTheDroneIsHeldInsideAndNeverReturns` | case 1: held, no return, 80 s |
| `ADroneBlownOutsideLongerThanOneSecondReturnsToTheOrigin` | case 2: return starts, ends at the origin, the mission has it back |
| `TheReturnStartsAfterOneSecondNotBefore` | the clock; the return setpoint points at the origin and keeps the mission's height |
| `AShortExcursionAndAStaleOdometryNeverStartAReturn` | no false return |
| `AReturnThatCannotSettleGivesTheDroneBackAfterThirtySeconds` | the timeout |

### Not covered
* **No flight and no simulation yet.** Test it first with one drone, low speed, `GOTO` steps toward the edge (`docs/testing/07_safety_protocols.md`).
* The node's tick (ordering with the other limits) is not unit tested; it runs when the controller runs.

## 10. Limits

* **It trusts the estimate.** If the EKF is wrong (snapped to a look-alike marker, a flipped pose) the drone can leave the real picture while the estimate says it is inside. The geofence prevents the commanded exit, not a wrong position.
* A drone outside the picture usually has a stale or coasting estimate; then it is not acted on and ODOM_LOST applies.
* The edges ignore lens distortion; `margin_px` covers it.
* The region is horizontal only. Height limits are the arena's (`swarm.arena_min/max`).
* A formation or wave that needs a point outside the usable view cannot complete for that drone; the formation's freeze and replan logic applies.
* The return goes straight to the origin; it does not avoid other drones (the collision filter still acts on the setpoint).
