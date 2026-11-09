# magis_gazebo

Gazebo Classic 11 plugin, model and worlds for MagisV2 SITL, in the style of
`ardupilot_gazebo`. No ROS dependency in the plugin (builds with plain CMake or colcon).

**How the physics works (rotor model, frames, sensor maths): [docs/PHYSICS.md](docs/PHYSICS.md)**
**How to make or change a drone model: [models/README.md](models/README.md)**

- `MagisPlugin` (`libMagisPlugin.so`): ArduPilot JSON SITL protocol, lockstep.
  Each physics step it waits for `magis_sitl`'s motor packet, applies rotor
  thrust/drag at the motor positions, and after the step replies with the
  vehicle state (body FRD, world NED). IMU comes from the rigid-body state
  (deterministic, no sensor-thread timing).
- `models/magis_x2/model.sdf.xacro`: Pluto 1.2 (54 g from the CAD model, set in `models/magis_x2/hardware.yaml`; 130 mm wheelbase -> motors at
  ±46 mm, 160 mm over the guards). One rigid body for physics; meshes (body, shell,
  motors, props, guards) from `pluto_swarm_sim/pluto_gazebo/models/pluto_x` for the look.
  Front props red, rear blue. Rotors in MagisV2 mixer order.
  Render per drone: `xacro model.sdf.xacro instance:=0 namespace:=drone1`.
  Ground truth: `libgazebo_ros_p3d` on `/<ns>/gz/odom` (100 Hz), re-published by
  `magis_mocap` as the mocap-style `/<ns>/odom`.
- `MagisPropVisual` (`libMagisPropVisual.so`): visual plugin inside each prop `<visual>` that
  spins the prop mesh from MagisPlugin's rotor commands (`~/<model>/rotor_<ch>`, 30 Hz).
  Visual only: the physics is unchanged. Speed is scaled down (`max_speed`, default 80 rad/s
  at full command) so the props don't strobe at screen frame rates.
- `worlds/mocap_arena.world`: 8 x 8 m mocap arena, origin at the
  centre, red/green/blue axes = +X/+Y/+Z, 1 m grid, camera posts, 1 kHz physics.
- `worlds/magis_empty.world`: ground plane only.
- `worlds/model_preview.world` + `scripts/preview_model.sh` (`make preview`): renders the
  model headless from three cameras (iso, top, side) next to axes and a 160 mm square.

Rotor yaw `direction` is the sign of the rotor's reaction torque on the body (+1 = +z,
prop spins CW) and equals minus the mixer yaw column, because MagisV2 applies
`-yaw_motor_direction * axisPID[YAW] * yaw` (`yaw_motor_direction = 1`). Thrust is
applied along the body z axis with `AddLinkForce` (link frame).

```xml
<plugin name="magis_plugin" filename="libMagisPlugin.so">
  <fdm_addr>127.0.0.1</fdm_addr>
  <fdm_port_in>9002</fdm_port_in>            <!-- 9002 + 10 * instance -->
  <lock_step>1</lock_step>
  <thrust_max>0.53</thrust_max>              <!-- N per rotor (= mass * g); hover ~1500 us -->
  <control channel="0"><position>-0.046 -0.046 0</position><direction>1</direction></control>
  ...
</plugin>
```

Standalone: `gazebo --verbose worlds/magis_empty.world`, spawn a rendered model, then
`MagisV2/tools/sim_magis.py --physics gazebo`. `scripts/render_model.py` renders one drone
with its hardware profile; the `magis_bringup` README (section 4) lists how to start a drone.
