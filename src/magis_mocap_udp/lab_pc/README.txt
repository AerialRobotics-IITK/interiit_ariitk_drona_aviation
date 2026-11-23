LAB PC DEBUG KIT  (ROS 1; Python 2 or 3; copy this whole folder to the lab PC)
================

Files
  run_all_checks.sh         runs every check below and writes lab_check_report.txt  <- START HERE, send the report back
  check_bodies.py           are /qualisys/cam/pose and /qualisys/marker_1/pose different? what does the sender read?
  udp_test_send.py          sends known test packets to our PC (no ROS): tests network + packet format only
  ros1_udp_sender_mocap.py  our sender (alternative to the lab's): needs only the two pose topics
  ros1_udp_sender2.py       the old single-topic sender (not used any more)
  rishabh_ros1_udp_sender.py  the lab's sender, unchanged (camera = /qualisys/cam, plate = /qualisys/marker_1)

1. Everything at once (roscore, the mocap driver and the sender running; move the plate during step 3):
     source /opt/ros/<distro>/setup.bash
     bash run_all_checks.sh 192.168.1.219

2. Bodies identical on our PC although rostopic echo shows them different?
   The sender reads the same topic twice. The lab sender's node is always called /ros1_udp_sender, and topic names
   given once as _mf_pose_topic:=... / _ship_pose_topic:=... STAY on the parameter server and override the defaults
   in the .py file on every later start. Fix:
     (stop the sender: Ctrl-C)
     rosparam get /ros1_udp_sender            # shows the leftovers
     rosparam delete /ros1_udp_sender
     python rishabh_ros1_udp_sender.py        # no arguments: camera = /qualisys/cam, plate = /qualisys/marker_1
     rosnode info /ros1_udp_sender            # Subscriptions must list /qualisys/cam/... AND /qualisys/marker_1/...
   Or start it with explicit, correct names (this also overwrites the leftovers):
     python rishabh_ros1_udp_sender.py _target_ip:=192.168.1.219 \
        _mf_pose_topic:=/qualisys/cam/pose _mf_vel_topic:=/qualisys/cam/velocity \
        _ship_pose_topic:=/qualisys/marker_1/pose _ship_vel_topic:=/qualisys/marker_1/velocity
   Also check only ONE sender runs:  ps aux | grep udp_sender

3. Nothing arrives on our PC?
     python udp_test_send.py 192.168.1.219 5555 10     (our PC: make stop; make mocap_probe)
   Test packets arrive -> the network is fine; the sender is waiting for a topic (it needs all 4, incl. velocity:
   rostopic hz /qualisys/marker_1/velocity) or sends to another IP (rosparam get /ros1_udp_sender/target_ip).
   Nothing arrives -> network: same subnet? firewall on our PC (sudo ufw allow 5555/udp)?

4. Simplest alternative sender (pose topics only, plate + camera, one packet per new plate pose):
     python ros1_udp_sender_mocap.py _target_ip:=192.168.1.219 \
        _plate_pose:=/qualisys/marker_1/pose _camera_pose:=/qualisys/cam/pose
