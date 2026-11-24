# 08. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `make mocap_probe`: `nothing` | packets do not reach our PC | `target_ip` on the lab PC must be one of the IPs the probe prints; same subnet (ping both ways; wired lab LAN vs WiFi differ); `sudo ufw allow 5555/udp`; sender says "sent ... Hz"? |
| Lab sender prints "Waiting for all 4 body topics before sending." | it needs pose **and** velocity of both bodies | publish all four topics (`rostopic hz /qualisys/marker_1/velocity`) or use `ros1_udp_sender_mocap.py` |
| Our sender prints "NO messages on ..." | wrong topic name, or the mocap lost the body | `rostopic list \| grep -i pose`, `rostopic echo -n 1 <topic>` |
| Probe shows packets, `unknown format` | different sender version | the size is printed: add it to `protocol.py` or send it to us |
| Probe `body2 --` / receiver "plate pose not updating" | body 2 empty (NaN or zero quaternion) | mocap lost the plate / sender has no plate topic |
| Receiver: `PROBLEM: body 1 and body 2 are IDENTICAL` | the sender reads the same topic twice (stale ROS parameters `_mf_pose_topic`, `_ship_pose_topic` on the parameter server) | on the lab PC `rosparam delete /ros1_udp_sender`, restart without arguments or use the launch file (`clear_params`); check `rosnode info /ros1_udp_sender` |
| The plate is the body near the ceiling | bodies swapped | `MOCAP_PLATE=1 MOCAP_CAMERA=2` |
| z does not increase when the plate is lifted | the mocap world is Y-up | `MOCAP_YUP=true` on **every** `make mocap*` command |
| "cannot listen on udp port 5555 ... is another receiver running?" | probe, receiver, recorder or the lab `ros2_udp_receiver.py` already holds the port | `make stop`; stop the other process |
| Receiver: "packets stopped N s ago" | sender stopped or network down | restart the sender; check Wi-Fi/LAN |
| Large `clock offset` | the PCs' clocks differ | normal; corrected by `stamp:=auto` |
| Jittery timing / lag in the comparison | `stamp:=receive`, or `sender` without NTP | use `auto` |
| Several packets with the same stamp | the lab sender re-sends at 100 Hz | `dedup` (default true) drops them |
| `mocap_extrinsics`: WARNING lines, RMS > 1 px | too little coverage | more area, more heights, tilt +-20-30 degrees, full yaw turn, slow, record again |
| `mocap_extrinsics`: not enough frames | marker lost, or moved faster than 0.6 m/s | slower, keep the marker visible, check the debug image |
| `mocap_compare`: frame warnings | `make aruco` ran with a different cameras file | fine: it converts with `cameras_runtime.yaml`; do not shift the origin |
| `/droneK/odom` missing on a real drone | `magis_mocap` has no input | `ros2 topic hz /vrpn_mocap/drone1/pose` (or your `input_topic`); the log shows `"drone1: no pose input"` |
| `odom` very noisy | velocity from differencing | lower `velocity_lpf_hz` |
| `magis_mocap` odometry rotated | rigid body axes not FLU, or mocap world not z-up | redefine the body: x forward, y left, z up; fix the world frame in the mocap software |
| Test packets arrive but the sender's do not | sender waiting for a topic, or other `target_ip` | `rosparam get /ros1_udp_sender/target_ip` |

Quick isolation order: `udp_test_send.py` (network + format) -> `make mocap_probe` (our sender's packets) -> `make mocap`
(ROS 2 receiver) -> topics in `rqt_plot`.

Note: `run_all_checks.sh` step 8 sends its test packets to **port 5556** (`make mocap_probe MOCAP_PORT=5556` shows body 1 at
(1, 2, 3) and body 2 moving); `udp_test_send.py <ip> 5555 10` tests the real port.
