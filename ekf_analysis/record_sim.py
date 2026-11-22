"""Record what the camera chain and Gazebo did, for ekf_analysis/analyze_sim_run.py (run inside the workspace container next to a simulation).

  make sim_aruco_real_check 4 ODOM=gazebo      # drones fly on Gazebo truth, the real-camera chain runs open loop (any speed, no control feedback)
  (second terminal)  make run CMD="python3 ekf_analysis/record_sim.py --seconds 130 --out /tmp/rec.npz"   (inside the container: --out under the repo, e.g. ekf_analysis/results/rec.npz)

Saves: markers (stamp, id, 8 corner px; id 0 = a frame without any marker), truth (stamp, drone, x, y, z, vx, vy, vz from /droneK/gz/odom),
filtered (stamp, drone, x, y, z, vx, vy, vz of /droneK/odom_filtered), diag (stamp, drone, updates, rejected, reinits, tracking).
"""
import argparse
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from magis_aruco_msgs.msg import MarkerDetections
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as QOS


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=130.0)
    ap.add_argument("--drones", type=int, default=4)
    ap.add_argument("--out", default="ekf_analysis/results/rec.npz")
    a = ap.parse_args()
    rclpy.init()
    n = Node("record_sim", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", rclpy.Parameter.Type.BOOL, True)])
    mk, tr, filt, dg = [], [], [], []
    st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9
    n.create_subscription(MarkerDetections, "/cam1/markers", lambda m: mk.extend(
        [[st(m.header), k.id, *k.corners] for k in m.markers] or [[st(m.header), 0] + [0.0] * 8]), QOS)
    row = lambda m, d: [st(m.header), d, m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z,
                        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z]

    def diag(m, d):
        kv = {k.key: k.value for k in m.status[0].values}
        num = lambda key: float(kv[key]) if key in kv and kv[key].replace(".", "").isdigit() else 0.0
        dg.append([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, d, num("updates"), num("rejected"), num("reinits"),
                   1.0 if kv.get("tracking") == "True" else 0.0])
    for d in range(1, a.drones + 1):
        n.create_subscription(Odometry, "/drone%d/gz/odom" % d, lambda m, d=d: tr.append(row(m, d)), QOS)
        n.create_subscription(Odometry, "/drone%d/odom_filtered" % d, lambda m, d=d: filt.append(row(m, d)), QOS)
        n.create_subscription(DiagnosticArray, "/drone%d/aruco_ekf/diag" % d, lambda m, d=d: diag(m, d), QOS)
    t0 = time.time()
    while time.time() - t0 < a.seconds and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
    np.savez(a.out, mk=np.array(mk), tr=np.array(tr), filt=np.array(filt), dg=np.array(dg))
    print("saved %s: %d marker rows, %d truth, %d filtered, %d diag" % (a.out, len(mk), len(tr), len(filt), len(dg)))


if __name__ == "__main__":
    main()
