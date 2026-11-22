"""Record Gazebo truth, the raw camera detections and the EKF output of a simulation run (python3, inside the workspace container).

  /droneK/gz/odom        Gazebo ground truth
  /droneK/odom_in        DETECTED: the raw per-frame PnP pose of the marker (before the EKF)
  /droneK/odom_filtered  EKF output

aruco_sim_check.sh starts it when RECORD=<file.npz> is set (make sim_aruco_check 4 RECORD=...). Stop it with SIGTERM / Ctrl-C: it then writes
  <name>.npz  with, per drone K, three arrays  gz_K / det_K / ekf_K  of rows (t [s, sim time], x, y, z, yaw [rad])
Plots and statistics: evaluations/<run>/analyze.py"""
import argparse
import math
import signal

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as QOS


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--drones", type=int, default=4)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    rclpy.init()
    n = Node("record_run", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
    rec = {}

    def row(m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = m.pose.pose.position
        return [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, yaw]

    for d in range(1, a.drones + 1):
        for key, topic in (("gz", "gz/odom"), ("det", "odom_in"), ("ekf", "odom_filtered")):
            rec["%s_%d" % (key, d)] = r = []
            n.create_subscription(Odometry, "/drone%d/%s" % (d, topic), lambda m, r=r: r.append(row(m)), QOS)
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(n, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    np.savez(a.out, **{k: np.array(v) for k, v in rec.items()})
    print("saved %s: %s" % (a.out, ", ".join("%s %d" % (k, len(v)) for k, v in rec.items())), flush=True)


if __name__ == "__main__":
    main()
