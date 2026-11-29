"""Drone K moved by hand: EKF vs its mocap body, matched by arrival time, a line every 2 s + summary.
Usage: python3 ekf_vs_mocap_live.py K [seconds]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped

K = sys.argv[1]
T = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
B2B = np.array([0.0039, -0.0097, -0.0422])  # body_to_base_m of eval.yaml (drone1)


def rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rp(q):
    x, y, z, w = q
    return np.degrees([math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                       math.asin(max(-1, min(1, 2 * (w * y - z * x)))),
                       math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))])


last_mocap = None
rows = []  # t, ekf xyz, mocap xyz, ekf rpy, mocap rpy


def mo(m):
    global last_mocap
    p, q = m.pose.position, m.pose.orientation
    qq = (q.x, q.y, q.z, q.w)
    last_mocap = (time.time(), np.array([p.x, p.y, p.z]) + rot(qq) @ B2B, rp(qq))


def ek(m):
    if last_mocap is None or time.time() - last_mocap[0] > 0.05:
        return
    p, q = m.pose.pose.position, m.pose.pose.orientation
    rows.append((time.time(), np.array([p.x, p.y, p.z]), last_mocap[1], rp((q.x, q.y, q.z, q.w)), last_mocap[2]))


rclpy.init()
n = rclpy.create_node("ekf_vs_mocap_live")
n.create_subscription(Odometry, f"/ekf2/drone{K}/odom", ek, qos_profile_sensor_data)
n.create_subscription(PoseStamped, f"/real/mocap/drone{K}/pose", mo, qos_profile_sensor_data)
t0 = time.time(); nxt = t0 + 2
print("   t   mocap x     y     z  |  EKF-mocap  dx    dy    dz cm |xy| cm  droll dpitch dyaw deg", flush=True)
while time.time() < t0 + T:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() >= nxt and rows:
        nxt += 2
        r = [x for x in rows if x[0] > time.time() - 2] or rows[-1:]
        e = np.mean([x[1] - x[2] for x in r], 0) * 100
        a = np.mean([x[3] - x[4] for x in r], 0); a[2] = (a[2] + 180) % 360 - 180
        m = r[-1][2]
        print(f"{time.time()-t0:5.0f}  {m[0]:+.2f} {m[1]:+.2f} {m[2]:+.2f}  |  {e[0]:+5.1f} {e[1]:+5.1f} {e[2]:+5.1f}  {math.hypot(e[0], e[1]):5.1f}"
              f"   {a[0]:+5.1f} {a[1]:+5.1f} {a[2]:+5.1f}", flush=True)
E = np.array([x[1] - x[2] for x in rows]) * 100
A = np.array([x[3] - x[4] for x in rows]); A[:, 2] = (A[:, 2] + 180) % 360 - 180
print(f"\nsamples {len(rows)}; rms error x {np.sqrt((E[:,0]**2).mean()):.1f} y {np.sqrt((E[:,1]**2).mean()):.1f} z {np.sqrt((E[:,2]**2).mean()):.1f} cm,"
      f" max |xy| {np.hypot(E[:,0], E[:,1]).max():.1f} cm; mean x {E[:,0].mean():+.1f} y {E[:,1].mean():+.1f} z {E[:,2].mean():+.1f} cm")
print(f"rms roll {np.sqrt((A[:,0]**2).mean()):.1f} pitch {np.sqrt((A[:,1]**2).mean()):.1f} yaw {np.sqrt((A[:,2]**2).mean()):.1f} deg;"
      f" mean roll {A[:,0].mean():+.1f} pitch {A[:,1].mean():+.1f} yaw {A[:,2].mean():+.1f} deg")
