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
  `magis_mocap` as the mocap-style `/<ns>/odom` (`make sim_without_cam`). With the camera (`make sim_with_camera`) `/<ns>/odom`
  comes from the AprilTags and `/<ns>/gz/odom` stays the ground truth that `magis_apriltag`'s evaluation and tests compare against.
  **AprilTag on top:** a flat tag36h11 plate (the 8 cell tag plus a 2 cell white margin all round) 2 mm above the shell (the target of the overhead camera, see
  `magis_apriltag`). `hardware.yaml` `apriltag:` sets `enabled`, `size` (black square, default 0.12 m) and `id`
  (default: drone number, `drone1` -> 1); `render_model.py --no-tag` leaves it off. Textures and OGRE materials
  (`Magis/Tag36h11_<id>`, ids 0..9, the official AprilTag images) are in `models/magis_x2/materials/`;
  `scripts/make_tag_textures.py` adds more ids. Visual only: the few grams of the real paper tag are not simulated.
- `models/overhead_camera/model.sdf.xacro`: a fixed Intel RealSense D435i colour camera (Gazebo camera sensor +
  `libgazebo_ros_camera`), the simulated odometry camera of `make sim_with_camera`. Publishes
  `/ceiling_cam/color/image_raw` and `/ceiling_cam/color/camera_info` (frame `ceiling_cam_color_optical_frame`), the
  topics of the real driver with `camera_name:=ceiling_cam`. Resolution, field of view and intrinsics are
  xacro arguments filled by `sim.launch.py` from `magis_apriltag/config/d435i.yaml`; the pose (default 4 m up,
  looking down, `CAM_HEIGHT`) is given at spawn time. Camera link: x forward, y left, z up.
- `MagisPropVisual` (`libMagisPropVisual.so`): visual plugin inside each prop `<visual>` that
  spins the prop mesh from MagisPlugin's rotor commands (`~/<model>/rotor_<ch>`, 30 Hz).
  Visual only: the physics is unchanged. Speed is scaled down (`max_speed`, default 80 rad/s
  at full command) so the props don't strobe at screen frame rates.
- `worlds/mocap_arena.world`: 8 x 8 m mocap arena, origin at the
  centre, red/green/blue axes = +X/+Y/+Z, 1 m grid, camera posts, 1 kHz physics. The blue z axis post stands 15 cm beside the origin
  (the red and green bars meet exactly at it): a drone spawned at the origin (1, 7 or 9 drones) would otherwise be skewered by it and
  the post would hide its AprilTag from the overhead camera.
- `worlds/magis_empty.world`: ground plane only (no arena markings under the tags: the simplest world for the overhead camera).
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
