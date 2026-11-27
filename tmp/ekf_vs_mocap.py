"""Static check: drone K at rest, EKF / raw PnP / FC attitude vs its mocap body. Usage: python3 ekf_vs_mocap.py K [seconds]"""
import math, sys, time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Vector3Stamped

K = sys.argv[1]
T = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
B2B = np.array([0.0039, -0.0097, -0.0422])  # body_to_base_m of eval.yaml (measured on drone1)


def rpy(q):
    x, y, z, w = q
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(max(-1, min(1, 2 * (w * y - z * x))))
    yw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return np.degrees([r, p, yw])


def rot(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


data = {"ekf": [], "raw": [], "mocap": [], "fc": []}


def od(key):
    def cb(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        data[key].append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    return cb


def mo(m):
    p, q = m.pose.position, m.pose.orientation
    data["mocap"].append((p.x, p.y, p.z, q.x, q.y, q.z, q.w))


rclpy.init()
n = rclpy.create_node("ekf_vs_mocap_check")
n.create_subscription(Odometry, f"/ekf2/drone{K}/odom", od("ekf"), qos_profile_sensor_data)
n.create_subscription(Odometry, f"/raw_aruco_detection/drone{K}/odom", od("raw"), qos_profile_sensor_data)
n.create_subscription(PoseStamped, f"/real/mocap/drone{K}/pose", mo, qos_profile_sensor_data)
n.create_subscription(Vector3Stamped, f"/drone{K}/magisros/attitude",
                      lambda m: data["fc"].append((m.vector.x, m.vector.y, m.vector.z)), qos_profile_sensor_data)
end = time.time() + T
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)

print(f"samples: " + ", ".join(f"{k} {len(v)}" for k, v in data.items()))
res = {}
for k in ("ekf", "raw", "mocap"):
    a = np.array(data[k])
    if len(a) == 0:
        print(f"{k}: NO DATA"); continue
    pos = a[:, :3]
    q = a[-1, 3:]
    if k == "mocap":
        pos = pos + np.array([rot(r[3:]) @ B2B for r in a])
    res[k] = (pos.mean(0), pos.std(0), np.array([rpy(r[3:]) for r in a]).mean(0))
    m, s, e = res[k]
    print(f"{k:6s} pos {m[0]:+.3f} {m[1]:+.3f} {m[2]:+.3f} m  (std {s[0]*1000:.1f} {s[1]*1000:.1f} {s[2]*1000:.1f} mm)"
          f"  roll {e[0]:+.2f} pitch {e[1]:+.2f} yaw {e[2]:+.2f} deg")
if data["fc"]:
    f = np.degrees(np.array(data["fc"]).mean(0))
    print(f"fc     roll {f[0]:+.2f} pitch {f[1]:+.2f} deg (FC attitude, magisros)")
for k in ("ekf", "raw"):
    if k in res and "mocap" in res:
        d = res[k][0] - res["mocap"][0]
        de = res[k][2] - res["mocap"][2]
        de[2] = (de[2] + 180) % 360 - 180
        print(f"{k} - mocap: pos {d[0]*100:+.1f} {d[1]*100:+.1f} {d[2]*100:+.1f} cm (|xy| {math.hypot(d[0], d[1])*100:.1f} cm)"
              f"  roll {de[0]:+.2f} pitch {de[1]:+.2f} yaw {de[2]:+.2f} deg")
