# magis_control

Position and velocity setpoint controller for MagisV2 / Pluto drones. You publish a `Twist`; it
flies the drone by writing `/droneK/rpty` (via [magisros](../magisros)), closing the loop on
`/droneK/odom` (Gazebo truth in simulation, mocap on hardware).

## Architecture

The reference multicopter architecture (position P, velocity PID, acceleration + yaw to
attitude, angle P, rate PID, mixer) is split where the firmware starts. MagisV2 already runs
the angle P, the angular-rate PID and the mixer (and an altitude hold) at 250 Hz / 1 kHz, and
only accepts sticks, so this package is the **outer half**, in the inertial frame:

```
 cmd_pos (Twist) ─► position P ─┐
                                ├─► velocity sp ─► velocity PID ─► accel sp (world, jerk limited)
 cmd_vel (Twist) ───────────────┘        ▲ odom                          │ rotate by yaw
                                                                          ▼
                              tilt = atan(a/g), clamp ─► roll/pitch stick (µs) ┐
 yaw P / yaw rate ─────────────────────────────────────► yaw stick (µs)        ├─► /droneK/rpty ─► firmware
 z: P / climb rate ────────────────────────────────────► throttle stick (µs)   ┘  (angle, rate, mixer, alt hold)
```

Differences from the textbook diagram, and why:

- **Stops at sticks, not thrust and body rates.** The firmware has no attitude or thrust input;
  tilt maps to a stick value through the measured map (`stick_per_deg`).
- **Vertical axis rides the firmware altitude hold.** Climb rate maps to the throttle stick;
  zero climb centres it and the firmware holds height. No z velocity PID.
- **Velocity setpoint is a first-class input**, not only the output of the position loop;
  the newest of `cmd_vel` / `cmd_pos` selects the mode.
- **Anti-windup** (conditional integration), **D on the measurement** with a low-pass, a **jerk
  limit** on the acceleration setpoint, and tilt, acceleration and velocity caps. The velocity
  integrator absorbs wind and the simulated accelerometer/motor bias.
- **Safety state machine**: idle until a setpoint arrives while armed with fresh odom. Then
  stale `cmd_vel` (`setpoint_timeout`) brakes and holds position; lost odom, disarm or the
  `release` service publishes all-0 `rpty`, so the firmware levels and holds altitude.
- The core (`magis_control/core.py`) has no ROS dependency and is unit tested, including a
  point-mass simulation (step, wind, yawed frame, windup).

## Topics (relative, drone K in `/droneK`)

| Topic | Type | Meaning |
|---|---|---|
| `cmd_vel` (in) | `geometry_msgs/Twist` | `linear` = velocity setpoint m/s (`velocity_frame`: `world` ENU or `body` FLU), `angular.z` = yaw rate rad/s, CCW positive |
| `cmd_pos` (in) | `geometry_msgs/Twist` | `linear` = position setpoint m, world ENU, `angular.z` = absolute yaw rad (a Twist is used as requested; the fields are not rates here) |
| `odom` (in) | `nav_msgs/Odometry` | feedback: world pose, world-frame twist (`magis_mocap`) |
| `magisros/state` (in) | `magisros_msgs/State` | armed flag |
| `rpty` (out) | `magisros_msgs/Rpty` | sticks µs, only while active |
| `controller/release` | `std_srvs/Trigger` | stop controlling, release the sticks |

## Use

```bash
# 1. In a NEW terminal (make dev, with make sim running in another): start the controller and leave it
#    running. Do this before take_off. Simulation: add use_sim_time:=true
ros2 launch magis_control control.launch.py namespace:=drone1 use_sim_time:=true

# 2. Back in your first make dev terminal:
ros2 service call /drone1/arm std_srvs/srv/SetBool "{data: true}"
# take_off lifts off, then publishes one cmd_pos (start x, y, yaw, z = start z + altitude): the
# controller climbs the rest of the way and holds the position, so the drone does not drift
ros2 service call /drone1/take_off magisros_msgs/srv/TakeOff "{altitude: 1.0}"

# go to x=1, y=0.5, z=1.2, yaw 0 (published once: position holds)
ros2 topic pub --once /drone1/cmd_pos geometry_msgs/msg/Twist "{linear: {x: 1.0, y: 0.5, z: 1.2}, angular: {z: 0.0}}"
# fly +x at 0.3 m/s (stream it, 10+ Hz: it brakes and holds after 0.5 s without messages)
ros2 topic pub -r 20 /drone1/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
ros2 service call /drone1/controller/release std_srvs/srv/Trigger   # hand the sticks back
ros2 service call /drone1/land std_srvs/srv/SetBool "{data: true}"
```

Release the controller (`controller/release`) before `land`, or the sticks may fight the landing.
Parameters: `config/default.yaml` (launch accepts the common ones, e.g. `max_tilt_deg:=8.0`).

## Status

Built and unit-tested on paper only: not yet flown in Gazebo or on a Pluto. The gains and the
stick maps are starting points, check them in `make sim` first (README of `magis_bringup`, section 6).
Tests: `python3 -m pytest src/magis_control/test` (no ROS needed).
