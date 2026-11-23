# 04. Lab PC setup (ROS 1 side)

Everything in this page runs on the lab PC (ROS 1 Melodic or Noetic, Python 2 or 3, QTM / Qualisys). The files are in
`src/magis_mocap_udp/lab_pc/` (copy that whole folder, or only the one sender you need, with a USB stick) and in the repo root.

## Requirements

* roscore, the Qualisys driver and the poses visible: `rostopic list | grep -i qualisys`
* both PCs on the same subnet (wired lab network vs WiFi are often different subnets); `ping` works both ways
* our PC's IP: run `hostname -I` there (e.g. `192.168.1.219`); on our PC `sudo ufw allow 5555/udp` if ufw is on
* two different rigid bodies: the **camera** body and the **plate / drone** body

## Option 1: the lab's sender with its roslaunch file

```bash
source /opt/ros/<distro>/setup.bash
roslaunch rishabh_inter_iit.launch          # Qualisys driver + sender; edit target_ip inside first
```

or just the sender, without launch arguments:

```bash
rosparam delete /ros1_udp_sender            # remove stale _param:= values
python rishabh_ros1_udp_sender.py _target_ip:=192.168.1.219
rosnode info /ros1_udp_sender               # Subscriptions must list /qualisys/cam/... AND /qualisys/marker_1/...
```

Defaults: body 1 = `/qualisys/cam`, body 2 = `/qualisys/marker_1`. To use other topics:

```bash
python rishabh_ros1_udp_sender.py _target_ip:=192.168.1.219 \
   _mf_pose_topic:=/qualisys/cam/pose _mf_vel_topic:=/qualisys/cam/velocity \
   _ship_pose_topic:=/qualisys/marker_1/pose _ship_vel_topic:=/qualisys/marker_1/velocity
```

**Stale parameters.** The node is always called `/ros1_udp_sender`. Topic names given once as `_param:=` stay on the ROS
parameter server and override the defaults in the `.py` file on every later start, until roscore restarts. That is the usual
reason for "both bodies show the same pose". Fix with `rosparam delete /ros1_udp_sender` (the launch file does it with
`clear_params="true"`). Make sure only one sender runs: `ps aux | grep udp_sender`.

**It sends nothing until all four topics publish** (pose and velocity of both bodies). Check: `rostopic hz /qualisys/marker_1/velocity`.

## Option 2: our sender (needs only the pose topics)

```bash
rostopic list | grep -i pose
rostopic echo -n 1 /qualisys/marker_1/pose        # the plate and the camera must show DIFFERENT positions
python ros1_udp_sender_mocap.py _target_ip:=192.168.1.219 \
       _plate_pose:=/qualisys/marker_1/pose _camera_pose:=/qualisys/cam/pose
```

Optional: `_plate_vel:=...`, `_camera_vel:=...`, `_port:=5555`. It puts the camera in body 1 and the plate in body 2 and sends
one packet per new pose. Every 5 s it prints, for example:
`sent 120 Hz to 192.168.1.219:5555 (/qualisys/marker_1/pose 120 Hz, at 0.143 -0.479 1.000)`. **"NO messages on ..."** means
a wrong topic name or the mocap is not tracking that body.

## The debug kit

| File | Use |
|---|---|
| `run_all_checks.sh [OUR_PC_IP]` | **Start here.** With roscore, driver and sender running (move the plate during step 3) it runs every check and writes `lab_check_report.txt`: time/host, topic rates of the 4 topics, are the two bodies different, sender processes, parameters. Send the report back. |
| `check_bodies.py <topic1> <topic2>` | Shows whether two pose topics differ and what the sender reads. |
| `udp_test_send.py <ip> <port> <seconds>` | Sends known test packets (body 1 fixed at 1,2,3; body 2 circling) with no ROS: tests the network and the packet format only. |
| `ros1_udp_sender_mocap.py` | our sender (above) |
| `ros1_udp_sender2.py` | old single-topic pose-only sender (68 B), not used any more |
| `rishabh_ros1_udp_sender.py` | the lab sender, unchanged |

## Nothing arrives on our PC

1. On our PC: `make stop; make mocap_probe`. On the lab PC: `python udp_test_send.py <our IP> 5555 10`.
2. Test packets arrive: the network is fine. The sender is waiting for a topic or targets another IP (`rosparam get /ros1_udp_sender/target_ip`).
3. Nothing arrives: check same subnet, `sudo ufw status` / `sudo ufw allow 5555/udp`, and that `target_ip` is one of the IPs the probe prints.

More in [08-troubleshooting.md](08-troubleshooting.md).
