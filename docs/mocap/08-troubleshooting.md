# 08. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `make mocap_probe`: `nothing` | packets do not reach our PC | `target_ip` on the lab PC must be one of the IPs the probe prints; same subnet (ping both ways; wired lab LAN vs WiFi differ); `sudo ufw allow 5555/udp`; sender says "sent ... Hz"? |
| Sender prints "No pose received yet on any body topic." | the Qualisys driver publishes no pose | `rostopic list \| grep -i qualisys`, `rostopic hz /qualisys/<body>/pose` |
| Receiver: `NO VELOCITY` for a body | the sender has no `/qualisys/<body>/velocity` for that slot, or the driver does not publish it | `rostopic hz /qualisys/<body>/velocity` on the lab PC |
| Sender warns the velocity "looks like a BODY frame" | that velocity topic is not inertial | fix the topic / the driver before flying |
| Probe shows packets, `unknown format` | different sender version | the size is printed: add it to `protocol.py` or send it to us |
| Probe `body2 --` / receiver "aruco_marker1 not updating" | body 2 empty (NaN or zero quaternion) | mocap lost the plate / the body name in the launch file's `bodies` is wrong |
| Receiver: `PROBLEM: ... IDENTICAL` | two slots carry the same body | check the `bodies` list in `rishabh_inter_iit.launch` (every name different); only one sender may run: `ps aux \| grep udp_sender` |
| The plate is the body near the ceiling | bodies swapped | `MOCAP_NAMES=camera,drone1,drone2,drone3,drone4,aruco_marker1` |
| z does not increase when the plate is lifted | the mocap world is Y-up | `MOCAP_YUP=true` on **every** `make mocap*` command |
| "cannot listen on udp port 5555 ... is another receiver running?" | probe, receiver, recorder already holds the port | `make stop`; stop the other process |
| Receiver: "packets stopped N s ago" | sender stopped or network down | restart the sender; check Wi-Fi/LAN |
| Large `clock offset` | the PCs' clocks differ | normal; corrected by `stamp:=auto` |
| Jittery timing / lag in the comparison | `stamp:=receive`, or `sender` without NTP | use `auto` |
| Several packets with the same stamp | the lab sender re-sends at 100 Hz | `dedup` (default true) drops them |
| `mocap_extrinsics`: WARNING lines, RMS > 1 px | too little coverage | more area, more heights, tilt +-20-30 degrees, full yaw turn, slow, record again |
| `mocap_extrinsics`: not enough frames | marker lost, or moved faster than 0.6 m/s | slower, keep the marker visible, check the debug image |
| `make eval`: a large mean error, or `make report` says look for a frame problem | `make aruco` / `make ekf_fusion` ran with another cameras file than the extrinsics (the profile gives both the same one) | check `calibration/output/cameras_mocap.yaml` exists (the steps warn when it does not), redo `make mocap_extrinsics` |
| `/droneK/odom` missing on a real drone | `drone_odom_publisher` has no input | `ros2 topic hz /vrpn_mocap/drone1/pose` (or your `input_topic`); the log shows `"drone1: no pose input"` |
| `odom` very noisy | velocity from differencing | lower `velocity_lpf_hz` |
| `drone_odom_publisher` odometry rotated | rigid body axes not FLU, or mocap world not z-up | redefine the body: x forward, y left, z up; fix the world frame in the mocap software |
| Test packets arrive but the sender's do not | sender waiting for a topic, or other `target_ip` | `rosparam get /ros1_udp_sender/target_ip` |

Quick isolation order: `udp_test_send.py` (network + format) -> `make mocap_probe` (our sender's packets) -> `make mocap`
(ROS 2 receiver) -> topics in `rqt_plot`.

