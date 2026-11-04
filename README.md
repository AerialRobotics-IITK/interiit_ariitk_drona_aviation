# magisros

MAVROS-like ROS 2 interface to MagisV2 / Pluto flight controllers over MSP. The
same node drives a real Pluto (`tcp://192.168.4.1:23`) or MagisV2 SITL
(`tcp://127.0.0.1:5761+10N`).

```bash
ros2 launch magisros magisros.launch.py fcu_url:=tcp://192.168.4.1:23
ros2 launch magisros magisros.launch.py namespace:=drone2 fcu_url:=tcp://127.0.0.1:5771
```

| Plugin | Topics / services |
|---|---|
| `sys_status` | `~/state` |
| `imu` | `~/imu/data`, `~/imu/mag` (FLU = REP-103 `base_link`, orientation ENU) |
| `altitude` | `~/altitude` |
| `battery` | `~/battery` |
| `rc_io` | `~/rc/in`, `~/rc/override` |
| `command` | `~/cmd/arming`, `~/cmd/takeoff`, `~/cmd/land`, `~/set_mode` |
| `setpoint_velocity` | `~/setpoint_velocity/cmd_vel` (`TwistStamped`), `cmd_vel_unstamped` |
| `pluto_compat` | `drone_command`, `drone_ap_command`, `pluto_service` (from `pluto_ros2_package`) |

How it flies the firmware:
- RC is streamed at 50 Hz from its own thread. AUX channels hold arm and mode
  (Rx_ESP mapping: AUX3 = alt hold, AUX4 = arm). The newest fresh stick source wins
  (`rc/override`, `setpoint_velocity`, takeoff climb); `pluto_compat` can take all 8 channels.
- Takeoff: arm with throttle low, then a guided climb (the firmware's alt hold is
  velocity mode, `(rc-1500)/4` cm/s), then centre the stick to hold.
- Land: the firmware's LAND command. When the FCU disarms on its own (land,
  failsafe, crash) magisros releases its ARM channel so the firmware cannot re-arm.
- `setpoint_velocity` closes the horizontal loop with odometry (`odom_topic`,
  Gazebo ground truth in sim), because the firmware only takes stick angles.

Python 3.8 (Foxy); no Foxy-specific APIs.
