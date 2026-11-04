# magis_gazebo

Gazebo Classic 11 plugin, model and worlds for MagisV2 SITL, in the style of
`ardupilot_gazebo`. No ROS dependency in the plugin (builds with plain CMake or colcon).

- `MagisPlugin` (`libMagisPlugin.so`): ArduPilot JSON SITL protocol, lockstep.
  Each physics step it waits for `magis_sitl`'s motor packet, applies rotor
  thrust/drag at the motor positions, and after the step replies with the
  vehicle state (body FRD, world NED). IMU comes from the rigid-body state
  (deterministic, no sensor-thread timing).
- `models/magis_x2/model.sdf.xacro`: Pluto X class quad, rotors in MagisV2 mixer
  order. Render per drone: `xacro model.sdf.xacro instance:=0 namespace:=drone1`.
- `worlds/magis_empty.world`: 1 kHz physics.

```xml
<plugin name="magis_plugin" filename="libMagisPlugin.so">
  <fdm_addr>127.0.0.1</fdm_addr>
  <fdm_port_in>9002</fdm_port_in>            <!-- 9002 + 10 * instance -->
  <lock_step>1</lock_step>
  <thrust_max>0.59</thrust_max>              <!-- N per rotor; hover ~1500 us -->
  <control channel="0"><position>-0.045 -0.045 0</position><direction>-1</direction></control>
  ...
</plugin>
```

Standalone: `gazebo --verbose worlds/magis_empty.world`, spawn a rendered model, then
`MagisV2/tools/sim_magis.py --physics gazebo`. Usually started by `magis_bringup` (`make sim N`).
