#!/usr/bin/env python
"""LAB PC (ROS 1): are the camera and plate mocap topics really two different bodies, and what does the sender read?

  python check_bodies.py [/qualisys/cam/pose] [/qualisys/marker_1/pose]

For 5 s it prints both positions side by side, says whether they are identical, how much each moved (move the plate
while it runs!), and which topics the running /ros1_udp_sender node actually subscribes to, and its parameters.
"""
import subprocess
import sys
import time

import rospy
from geometry_msgs.msg import PoseStamped


def main():
    cam = sys.argv[1] if len(sys.argv) > 1 else "/qualisys/cam/pose"
    plate = sys.argv[2] if len(sys.argv) > 2 else "/qualisys/marker_1/pose"
    rospy.init_node("check_bodies", anonymous=True)
    got = {cam: [], plate: []}
    for t in got:
        rospy.Subscriber(t, PoseStamped, lambda m, t=t: got[t].append(m), queue_size=100)
    print("listening 5 s to %s and %s  -- MOVE THE PLATE NOW" % (cam, plate))
    t0 = time.time()
    while time.time() - t0 < 5 and not rospy.is_shutdown():
        time.sleep(0.05)
    for t in (cam, plate):
        ms = got[t]
        if not ms:
            print("%-30s NO MESSAGES (topic name? is the body tracked?)" % t)
            continue
        xs = [(m.pose.position.x, m.pose.position.y, m.pose.position.z) for m in ms]
        rng = [max(v[i] for v in xs) - min(v[i] for v in xs) for i in range(3)]
        p = xs[-1]
        print("%-30s %4d msgs  last (%.4f, %.4f, %.4f)  moved (%.3f, %.3f, %.3f) m" % (t, len(ms), p[0], p[1], p[2], rng[0],
                                                                                    rng[1], rng[2]))
    if got[cam] and got[plate]:
        a, b = got[cam][-1].pose, got[plate][-1].pose
        same = (a.position.x, a.position.y, a.position.z, a.orientation.w) == (b.position.x, b.position.y, b.position.z,
                                                                                b.orientation.w)
        print("\n==> the two bodies are %s" % ("IDENTICAL: the mocap publishes one body under both names. In QTM give "
                                               "each rigid body its own markers / check the body names."
                                               if same else "DIFFERENT: good. If the PC still receives identical "
                                               "bodies, the sender reads the wrong topics: see below."))
    print("\n--- what the running sender subscribes to (rosnode info) ---")
    for node in ("/ros1_udp_sender",):
        try:
            out = subprocess.check_output(["rosnode", "info", node], stderr=subprocess.STDOUT).decode()
            sub = out.split("Subscriptions:")[1].split("Services:")[0] if "Subscriptions:" in out else out
            print(node + sub.rstrip())
        except Exception as ex:
            print("%s: not running? (%s)" % (node, ex))
    print("\n--- its parameters (old _param:= values override the code; clear with: rosparam delete /ros1_udp_sender) ---")
    try:
        print(subprocess.check_output(["rosparam", "get", "/ros1_udp_sender"], stderr=subprocess.STDOUT).decode().rstrip())
    except Exception:
        print("(none set)")


if __name__ == "__main__":
    main()
