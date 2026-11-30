# 04. Camera-view geofence

| | |
|---|---|
| Date | 2026-11-30 |
| Area | `src/magis_swarm_control/` (controller), `src/magis_bringup/Makefile`, `testing/` |
| Type | feature (flight safety) |
| Status | **unit tested and checked at node start-up; not flown and not run in simulation** |
| Full description | [`src/magis_swarm_control/docs/GEOFENCE.md`](../../src/magis_swarm_control/docs/GEOFENCE.md) |

## Summary
The controller holds every flying drone inside the usable part of the camera's field of view, in every swarm state, and sends a drone that has
been outside it for more than one second back to the origin.

## Motivation
In the flight of run `20261130_014338` the command `GOTO 1 1 1 1` asked for a point outside the camera's picture. The marker left the picture at the
top edge, the EKF snapped to a static look-alike marker on the floor, and the drone flew away. The existing limiters protect the arena walls and a
circular cone; none of them knows the real field of view of the camera the EKF flies with.

## Behaviour
| Case | Result |
|---|---|
| a command or formation slot outside the view | held at a hard wall 10 cm inside the edge; the mission carries on; a backward force field pushes it back from 35 cm |
| a mission pulls a drone toward an edge | the same field and wall hold it inside |
| a drone outside the usable view for more than 1 s | its horizontal setpoint flies to the origin at 0.6 m/s (height kept), then the mission has it back |
| stale odometry, no camera pose, a drone not under the controller | not acted on |

## Changes
| File | Change |
|---|---|
| `include/.../safety/camera_view.hpp`, `src/safety/camera_view.cpp` | `CameraView` (region, force field, hard wall) and `CameraViewGuard` (outside clock, return to the origin). Plain C++, no ROS. |
| `config/geofence.yaml` (new) | all settings (`safety.camera_view.*`), moved apart from `safety.yaml`; the pose keys are written by the launch file |
| `config/safety.yaml` | the camera-view block removed (pointer comment left); no other key touched |
| `launch/swarm_control.launch.py` | merges `geofence.yaml`; reads the camera pose and intrinsics from the new `cameras_file:=` argument with `aruco_detection.geometry.load_cameras` |
| `src/magis_bringup/Makefile` | `make controller` passes the profile's `cameras_file`; `make test` runs the new test |
| `src/ros/swarm_control_node.cpp`, `include/.../ros/swarm_control_node.hpp` | one guard per drone in `controlTick()` step 7a; start-up log of the usable view |
| `src/ros/params.cpp`, `src/utils/utils.cpp`, `include/.../utils/utils.hpp` | `CameraViewParams`: reading and validation |
| `test/camera_view_test.cpp`, `CMakeLists.txt`, `package.xml` | 12 gtest tests |
| `docs/GEOFENCE.md`, `README.md`, `testing/07_safety_protocols.md` | description, file map, test protocol rows |

## How to use
On by default. It needs the camera pose: `make controller` passes the profile's `cameras_file` (also `./swarm_controller.sh`). Without it the node prints
`camera view force field OFF: ...` and drones are not held. Switch it off with `camera_view.enabled: false` in `config/geofence.yaml`
(or one test with `profile:=file.yaml`). The node logs `[SAFETY] camera view: ...` when the wall acts, a return starts and a return ends.

## Verification
```bash
make test        # includes build/magis_swarm_control/camera_view_test: 12 tests, all passing
```
* Geometry: inside the view exactly when an independent pinhole projection lands in the shrunk picture (4000 random points).
* Behaviour: a mission target 1 m outside never takes the drone out; a disturbance that blows a drone out for more than 1 s starts a return that ends at the origin; a gust shorter than 1 s, a stale odometry and a missing pose start nothing; a return that cannot settle ends after 30 s.
* Start-up: with the calibrated camera the usable view at z = 1 m is x -1.65..1.91, y -1.24..0.70 m; `(1, 1, 1)` is outside it. A profile override of `margin_px` changes it; no camera file gives the warning.

## Limitations
* **Not flown, not simulated.** Test with one drone at low speed first (`testing/07_safety_protocols.md`).
* It trusts the EKF: a wrong position (a snap to a look-alike marker) is not prevented, only the commanded exit.
* A target outside the view can never be reached; a formation that needs it stalls for that drone.
* The return goes straight to the origin and does not avoid other drones (the collision filter still acts).
