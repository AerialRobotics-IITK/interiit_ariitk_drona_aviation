# Models: how to make or change a drone model

A model is one folder here. `magis_x2` (Pluto 1.2) is the reference. Copy it to make your own.

```
models/
├── magis_x2/
│   ├── model.config        name and description (Gazebo model database format)
│   ├── model.sdf.xacro     the model: body, collision, visuals, MagisPlugin, rotors, odometry, AprilTag plate
│   ├── hardware.yaml       numbers to tune: mass, inertia, thrust, drag, drift (sensor errors, wind), apriltag (size, id)
│   ├── meshes/             visual meshes (.dae / .stl): only for looks
│   └── materials/          the AprilTag textures (tag36h11 ids 0..9) and their OGRE materials (../scripts/make_tag_textures.py)
└── overhead_camera/        the simulated Intel RealSense D435i, fixed overhead (not a drone): model.sdf.xacro with width, height, hfov,
                            intrinsics and fps as arguments; spawned by sim.launch.py (make sim_with_camera)
```

How a drone is made from it, with `render_model.py --model <folder>`:
1. It renders `model.sdf.xacro` with `instance` (0, 1, ...) and `namespace` (`drone1`, ...).
2. It writes the values of `hardware.yaml` (or `--hardware ...`) into the SDF: the mass and
   inertia of the first link, the MagisPlugin airframe parameters, and the drift values.
3. Your swarm manager spawns that SDF, and starts a MagisV2 SITL and a magisros for the drone
   (`magis_bringup` README, section 4).

The physics is one rigid body (the first link) plus rotor forces from MagisPlugin. Meshes
don't affect flight. See [`../docs/PHYSICS.md`](../docs/PHYSICS.md).

## Quick path: same frame, different numbers

For a Pluto with different mass, battery, motors or sensor errors you don't need a new
model, only a hardware profile:

```bash
cp src/magis_gazebo/models/magis_x2/hardware.yaml src/my_pluto.yaml   # keep it inside ~/magis_ws
# edit mass, inertia, thrust_max, linear_drag, accel_bias, ...
make sim_without_cam 4 HW=src/my_pluto.yaml   # or, from your own swarm manager:
ros2 run magis_gazebo render_model.py --instance 0 --namespace drone1 --hardware src/my_pluto.yaml -o drone1.sdf
```

(The shipped `hardware.yaml` is the Pluto 1.2 CAD model: 0.054 kg, `thrust_max` 0.53 N.)
Keep `thrust_max ≈ mass × 9.81`, so the drone hovers at about 1500 µs: MagisV2's altitude
hold needs mid-stick hover (PHYSICS.md §4.1).

## New model, step by step

### 1. Copy the folder

```bash
cd ~/magis_ws/src/magis_gazebo/models
cp -r magis_x2 my_quad
```

In `my_quad/model.config`, set `<name>my_quad</name>` and the description. In
`model.sdf.xacro`, change mesh URIs from `model://magis_x2/meshes/...` to
`model://my_quad/meshes/...` (the `m` property at the top).

### 2. Geometry: rotor positions

Set the arm length (`arm` property: the x and y offset of each motor from the centre, in
metres). For an X frame, `arm = wheelbase / (2·√2)`, where the wheelbase is the diagonal
motor-to-motor distance (Pluto: 130 mm → 0.046).

The rotors are listed in the MagisPlugin block as `<control>` elements, **in the firmware's
mixer order** (MagisV2 `flight/mixer.cpp`, quad X):

| channel | motor | position (x, y) | `direction` | prop spins |
|---|---|---|---|---|
| 0 | REAR_R | (−arm, −arm) | +1 | clockwise (from above) |
| 1 | FRONT_R | (+arm, −arm) | −1 | counter-clockwise |
| 2 | REAR_L | (−arm, +arm) | −1 | counter-clockwise |
| 3 | FRONT_L | (+arm, +arm) | +1 | clockwise |

Body frame is x forward, y left, z up. `direction` is the sign of the yaw torque the rotor
puts on the body (+1 = counter-clockwise = the prop spins clockwise). It must equal **minus**
the mixer's yaw column; with the sign wrong the yaw loop runs away (PHYSICS.md §4.4). The
same `channel` and `direction` go into the prop visual's `MagisPropVisual` plugin (the
`rotor_visuals` macro), so the props spin the right way on screen.

The firmware has one mixer, so a model for MagisV2 must be a quad X with this channel order.

### 3. Body: collision and visuals

- **Collision:** keep one simple box (`body_collision`): the frame's footprint, 2 cm tall.
  Its bottom is what touches the ground. Spawn height is 2 cm, so the box's bottom should sit
  about 1 cm below the link origin.
- **Visuals:** meshes or simple shapes. The `vz` property shifts all visuals vertically.
  The motors, props and guards follow `arm`, but the Pluto body mesh's arms are fixed at
  46 mm. With a different arm length, scale the body mesh (`<scale>` of the `body` visual)
  or use your own, or the motors float past the arm ends. This is visual only.
  Mesh `<scale>` converts the mesh's units to metres. Check every change with
  `make preview MODEL=my_quad` (images in `~/.magis/sitl/preview/`: iso, top, side, next to
  RGB axes and a 160 mm square; rendered without drift). Front props red and rear blue make the heading visible.

### 4. Numbers: `hardware.yaml`

| Key | How to get it |
|---|---|
| `airframe.mass` | scale, with battery (kg) |
| `airframe.inertia` | CAD, or estimate: each motor+prop as a point mass m at radius r → `Izz ≈ Σ m r²`, `Ixx ≈ Iyy ≈ Izz / 2`, plus the body |
| `airframe.thrust_max` | `mass × 9.81` for a mid-stick hover (or `m g / (4 c²)` with `c = (hover_pwm − 1000)/1000`) |
| `airframe.linear_drag` | fly at a fixed tilt θ, measure the speed v: `m g tan θ / v` |
| `airframe.motor_time_constant` | throttle step on a test stand (s) |
| `airframe.torque_per_thrust` | yaw-rate response; 0.01 m is a reasonable start for small props |
| `drift.*` | sensor biases, noise, motor mismatch, wind: measured values or random ranges (PHYSICS.md §12) |

### 5. Keep these parts as they are

- the MagisPlugin `<plugin>` block: `fdm_port_in` = `9002 + 10 * instance` (one UDP port per
  drone), `lock_step`, `timeout_ms`;
- the ground-truth `libgazebo_ros_p3d.so` plugin publishing `/<ns>/gz/odom` (`magis_mocap`
  turns it into `/<ns>/odom`);
- the first `<link>` must be the body (name `base_link`, with `<inertial>`): the launch writes
  mass and inertia there.

### 6. Build and test

```bash
cd ~/magis_ws
make build                          # installs the new folder (models are installed by colcon)
make preview MODEL=my_quad          # looks right? axes: red +X (front), green +Y, blue +Z
```

Then fly it: `make sim 1 MODEL=my_quad DRIFT=0`. Your own swarm manager uses
`render_model.py ... --model my_quad` (`magis_bringup` README, section 4).

Then, in `make dev`:

```bash
ros2 service call /drone1/magisros/cmd/takeoff magisros_msgs/srv/CommandTOL "{altitude: 1.0}"
ros2 topic echo /drone1/odom                # after the climb it should hold ~1 m (DRIFT=0: also stays in place)
```

Checks before trusting a model:
- Rendered with `--no-drift`: after takeoff the drone hovers in place. If it spins,
  the `direction` signs are wrong. If it rolls or pitches away, the positions or channel
  order are wrong.
- It **holds its height** once the takeoff climb ends. If it slowly sinks, `thrust_max` is
  too low for the mass. If it creeps up, it's too high. Aim for `thrust_max ≈ mass × 9.81`.
  `rc/in` won't show this: in alt hold the throttle stick reads 1500 whatever the thrust is.
- A yaw stick (`drone_command` `rc_yaw: 1600`) turns it **clockwise**, and `rc_pitch: 1560`
  flies it **forward** along its nose.

These steps were tested by making a model from `magis_x2` with a 60 mm arm and 80 g mass:
it held 0.9 m in place without drift, yawed clockwise on `rc_yaw: 1600`, flew along its
nose on `rc_pitch: 1560`, and landed.

## Rendering a model by hand

```bash
xacro model.sdf.xacro instance:=0 namespace:=drone1 drift:=1 > drone1.sdf
gz sdf -k drone1.sdf          # validate
```

A hand-rendered SDF uses the defaults in the xacro (and the plugin draws its own random
drift values). `render_model.py` applies `hardware.yaml` on top.
