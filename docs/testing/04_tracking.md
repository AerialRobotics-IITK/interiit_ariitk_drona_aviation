# 4. Tracking

**Purpose.** The drone follows commanded velocity setpoints and trajectories, and the tracking error is measured.

## What can be commanded today
The node has no command that sends a free velocity setpoint. The trajectories it can fly:
* **Formation moves** (`FORMATION n circle|line`): minimum-jerk paths, `transition.speed` 0.25 m/s, `transition.accel` 0.25 m/s^2
  (`config/high_level_controller.yaml`). Velocity feed-forward is part of the reference.
* **Waves** (`WAVE`): a vertical sine travelling along the line (linear), and a rotating ring plus the sine (circular).
* **Hold points** (take-off, end of a formation): step changes of the position setpoint.

> **Single-drone moves:** `GOTO <drone> <x> <y> <z>` (or `GOTO <a> <b>`) moves the hold point of one hovering drone: a step in position, flown
> through the whole stack. Free velocity setpoints and your own trajectories are still not possible (a later addition if the formation and wave
> trajectories are not enough).

## Setup
Hover test passed. Run each trajectory with 1 drone first, then the whole swarm. To change the speed or acceleration between runs,
pass a profile YAML (`profile:=/path/file.yaml`), same structure as the config files, for example:
```yaml
swarm_control_node:
  ros__parameters:
    transition:
      speed: 0.4
      accel: 0.4
```

## Steps
1. HOVER, then one trajectory: a line formation, a circle formation, a linear wave, a circular wave.
2. Repeat at 2 or 3 speeds and accelerations (stay inside `wave.max_speed`, 0.40 m/s).
3. For velocity steps (with the test command): +-0.1, 0.2, 0.3 m/s along x, y and z, held 3 s, then to 0.

## Record and analyse
From the flight log, rows of the trajectory:
* position error `x_d - x` etc.: RMS and max;
* velocity error `vx_d - vx`: RMS and max;
* lag: time shift that minimises `|x_d(t - T) - x(t)|` (the velocity loop has a 0.15 s time constant and about 0.2 s dead time in Gazebo);
* steady-state error on the constant-speed part;
* `cmd_roll_deg`, `cmd_pitch_deg`: saturation against the tilt limits;
* the 5 s `[TRACK]` summary lines and `/droneK/controller/tracking`.
* Plots: `drone<K>_error.png`, `drone<K>_odometry.png` (the desired curve is dashed over the actual).

## Pass criteria (proposed, adjust)
* error stays inside `settle_tol` (0.10 m) on the whole trajectory, with a lower team target recorded after the first runs;
* no oscillation after a step; no tilt saturation;
* no freeze (`too_close`, `off_path`, `lagging`) caused by the tracking error.
