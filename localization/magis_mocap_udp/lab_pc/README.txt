LAB PC FILES  (ROS 1; Python 2 or 3)
============

  ros1_udp_sender_pose_velocity.py   THE SENDER: pose + INERTIAL velocity of up to 6 bodies -> UDP :5555 (packet !I45d up to 3 bodies, !I90d for 4 to 6)
  udp_test_send.py                   sends known test packets to our PC (no ROS): tests the network + the packet format only

Start (the launch file is localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch, repo root):
  cd ~/QROS2/src/motion_capture_system/mocap_qualisys
  cp localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch launch/
  cp ros1_udp_sender_pose_velocity.py scripts/ && chmod +x scripts/ros1_udp_sender_pose_velocity.py
  source ~/QROS2/devel/setup.bash
  roslaunch mocap_qualisys localization/magis_mocap_udp/lab_pc/rishabh_inter_iit.launch server_address:=<QTM PC IP> udp_port:=-1 target_ip:=<OUR PC IP> drones:=1,2,3

  target_ip has no default: it is the IP of the PC that runs  make mocap  (hostname -I there).
  drones:=1,2,3 says which drones you fly in THIS experiment (1 to 4; default 1,2,3,4); camera:=false / marker:=false switch those bodies off.
  The packet has six FIXED slots: 1 cam, 2 to 5 drone1 to drone4, 6 marker_1 = on our PC camera, drone1..drone4, charuco
  (body_names in config/real.yaml). A drone that is not listed is an empty slot, so the names never shift.
  The QTM names are camera_body / drone_prefix / marker_body in the launch file. The sender reads
  /qualisys/<body>/pose and /qualisys/<body>/velocity, NOT /odom (its twist is in the body frame).

Nothing arrives on our PC?
  our PC:  make stop; make mocap_probe
  lab PC:  python udp_test_send.py <OUR PC IP> 5555 10
  Test packets arrive -> the network is fine, the sender waits for a pose topic (rostopic hz /qualisys/<body>/pose) or
  targets another IP. Nothing arrives -> same subnet? firewall on our PC (sudo ufw allow 5555/udp)?
