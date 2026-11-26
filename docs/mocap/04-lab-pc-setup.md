# 04. Lab PC setup (ROS 1 side)

Everything in this page runs on the lab PC (ROS 1 Melodic or Noetic, Python 2 or 3, QTM / Qualisys). The files are
`src/magis_mocap_udp/lab_pc/ros1_udp_sender_pose_velocity.py` and `rishabh_inter_iit.launch` (repo root); copy them with a USB stick.

## Requirements

* roscore, the Qualisys driver and the bodies visible: `rostopic list | grep -i qualisys` shows `pose`, `velocity` for each body
* both PCs on the same subnet (wired lab network vs WiFi are often different subnets); `ping` works both ways
* our PC's IP: run `hostname -I` there; on our PC `sudo ufw allow 5555/udp` if ufw is on
* the rigid bodies defined in QTM with x forward, y left, z up, and different bodies for the camera, the plate and the drone

## Install and start

```bash
cd ~/QROS2/src/motion_capture_system/mocap_qualisys
cp rishabh_inter_iit.launch launch/
cp ros1_udp_sender_pose_velocity.py scripts/ && chmod +x scripts/ros1_udp_sender_pose_velocity.py
source ~/QROS2/devel/setup.bash
roslaunch mocap_qualisys rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<OUR PC IP>
```

* `server_address` is the QTM PC. `target_ip` is the PC the packets go to (our PC); **it has no default**, without it `roslaunch`
  stops with a missing-argument error.
* The launch file starts the Qualisys driver and the sender (node `ros1_udp_sender`, `clear_params="true"`, so old parameters on
  the parameter server never override the launch file). Make sure only one sender runs: `ps aux | grep udp_sender`.
* The sender sends the pose and the **inertial velocity** (`/qualisys/<body>/velocity`) of the bodies `[cam, pluto_1, pluto_2, pluto_3, pluto_4, marker_1]` as
  packet slot 1 to 6 (our PC: camera, drone1 to drone4, aruco_marker1; the same order as `body_names`). Which drones you fly is a launch argument: `drones:=1,2,3` (1 to 4; the six slots stay fixed and an unlisted drone is an empty slot, so the names on our PC never shift; also `camera:=false`, `marker:=false`). The QTM names are `camera_body`, `drone_prefix` and `marker_body` in the launch file. It does NOT use
  `/qualisys/<body>/odom`: that twist is in the body frame.
* At start the sender logs one line per slot and the `frame_id` of every velocity. A warning "looks like a BODY frame" means the
  velocity is not inertial: stop and fix it before flying.

## Check

On the lab PC: `rostopic hz /qualisys/pluto_1/pose /qualisys/pluto_1/velocity` (both must publish), and
`rostopic echo -n 1 /qualisys/pluto_1/velocity` (move the drone along a room axis: the velocity stays on that axis whatever the
drone's heading).

On our PC: `make stop; make mocap_probe` shows the raw packets; `make mocap` shows per body `pose ... Hz, velocity ... Hz`.

## The test kit

`lab_pc/udp_test_send.py <ip> <port> <seconds>` sends known test packets (body 1 fixed at 1,2,3; body 2 circling) with no ROS: it
tests the network and the packet format only (on our PC: `make mocap_probe`).

## Nothing arrives on our PC

1. On our PC: `make stop; make mocap_probe`. On the lab PC: `python udp_test_send.py <our IP> 5555 10`.
2. Test packets arrive: the network is fine; the sender waits for a pose topic or targets another IP (`rosparam get /ros1_udp_sender/target_ip`).
3. Nothing arrives: check the same subnet, `sudo ufw status` / `sudo ufw allow 5555/udp`, and that `target_ip` is one of the IPs the probe prints.

More in [08-troubleshooting.md](08-troubleshooting.md).
