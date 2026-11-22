#!/bin/bash
# LAB PC (ROS 1, roscore + mocap driver + sender running): collect everything needed to debug the mocap -> UDP link.
#   bash run_all_checks.sh [OUR_PC_IP]          (default 192.168.1.219)
# Prints the report and saves it to lab_check_report.txt: send that file back.
OUR_IP=${1:-192.168.1.219}
CAM=/qualisys/cam
PLATE=/qualisys/marker_1
HERE=$(cd "$(dirname "$0")" && pwd)
exec > >(tee lab_check_report.txt) 2>&1

section() { echo; echo "================ $1"; }

section "time / host"
date; hostname; hostname -I 2>/dev/null
echo "ROS_MASTER_URI=$ROS_MASTER_URI  ROS_DISTRO=$ROS_DISTRO"
command -v rostopic >/dev/null || { echo "ROS 1 is not sourced: source /opt/ros/<distro>/setup.bash first"; exit 1; }

section "1. mocap topics"
rostopic list 2>&1 | grep -i qualisys

section "2. rates of the 4 topics the lab sender needs (it sends NOTHING until all 4 publish)"
for t in $CAM/pose $CAM/velocity $PLATE/pose $PLATE/velocity; do
    r=$(timeout 4 rostopic hz -w 50 $t 2>&1 | grep "average rate" | tail -1)
    echo "  $t: ${r:-NO MESSAGES}"
done

section "3. are the two bodies different? (move the plate now)"
python "$HERE/check_bodies.py" $CAM/pose $PLATE/pose 2>&1 | sed -n '1,6p'

section "4. sender processes running (more than one = trouble)"
ps -eo pid,etime,args | grep -i "udp_sender\|udp_send" | grep -v grep
for pid in $(pgrep -f "udp_sender"); do echo "  pid $pid runs in: $(readlink /proc/$pid/cwd 2>/dev/null)"; done
rosnode list 2>/dev/null | grep -i udp

section "5. what /ros1_udp_sender actually subscribes to"
rosnode info /ros1_udp_sender 2>&1 | sed -n '/Subscriptions:/,/Services:/p'

section "6. leftover parameters of the sender (these OVERRIDE the defaults in the .py file)"
rosparam get /ros1_udp_sender 2>&1
echo "  -> if this lists *_topic or target_ip values you did not intend: rosparam delete /ros1_udp_sender, restart the sender"

section "7. network to our PC $OUR_IP"
ip route get $OUR_IP 2>&1 | head -1
ping -c 2 -W 1 $OUR_IP 2>&1 | tail -2
echo "  (no ping reply is OK if the PC's firewall drops ping; the UDP test below is what matters)"

section "8. UDP test packets to $OUR_IP:5556 (our PC: make mocap_probe MOCAP_PORT=5556 shows body1 (1,2,3) body2 moving)"
python "$HERE/udp_test_send.py" $OUR_IP 5556 3

section "done - report saved to $(pwd)/lab_check_report.txt"
