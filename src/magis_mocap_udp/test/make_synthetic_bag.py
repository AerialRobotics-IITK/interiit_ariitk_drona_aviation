"""Write a synthetic bag like make mocap_record would (/real/mocap/aruco_marker1/pose, /real/camera/markers, /drone1/ekf2/px4/odom) to try the tools
end to end without hardware:

  python3 test/make_synthetic_bag.py /tmp/synth_bag
  ros2 run magis_mocap_udp mocap_extrinsics /tmp/synth_bag --out /tmp/cameras_mocap.yaml
  ros2 run magis_mocap_udp mocap_compare /tmp/synth_bag --extrinsics /tmp/cameras_mocap.yaml
The truth (camera pose, T_BM, dt) is printed and saved as truth.yaml in the bag folder.
"""
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def main(out):
    import sqlite3
    from aruco_detection_msgs.msg import MarkerCorners, MarkerDetections
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.serialization import serialize_message

    from magis_mocap_udp.common import body_to_drone
    from magis_mocap_udp.se3 import R_to_quat, quat_to_R
    from test_extrinsics import K, SIZE, synth

    d = synth(n=1500)
    T0 = 1.8e9
    os.makedirs(out, exist_ok=True)                    # the same sqlite layout ros2 bag record (Foxy) writes
    db = sqlite3.connect(os.path.join(out, os.path.basename(out.rstrip("/")) + "_0.db3"))
    db.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, "
               "serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)")
    db.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, timestamp INTEGER NOT NULL, data BLOB NOT NULL)")
    ids = {}
    for k, (name, typ) in enumerate((("/real/mocap/aruco_marker1/pose", "geometry_msgs/msg/PoseStamped"),
                                     ("/real/camera/markers", "aruco_detection_msgs/msg/MarkerDetections"),
                                     ("/drone1/ekf2/px4/odom", "nav_msgs/msg/Odometry")), start=1):
        db.execute("INSERT INTO topics VALUES (?, ?, ?, 'cdr', '')", (k, name, typ))
        ids[name] = k

    def st(h, t):
        h.stamp.sec = int(t); h.stamp.nanosec = int((t - int(t)) * 1e9)

    events = []
    for t, p, q in zip(d["tm"], d["pB"], d["qB"]):
        m = PoseStamped(); st(m.header, T0 + t); m.header.frame_id = "mocap"
        m.pose.position.x, m.pose.position.y, m.pose.position.z = p
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        events.append((t + 0.002, "/real/mocap/aruco_marker1/pose", m))
    for t, uv, sols in zip(d["tc"], d["uv"], d["sols"]):
        m = MarkerDetections(); st(m.header, T0 + t); m.header.frame_id = "cam1_optical"
        m.camera_index = 1; m.k = [K[0, 0], K[1, 1], K[0, 2], K[1, 2]]
        c = MarkerCorners(); c.id = 1; c.corners = [float(v) for v in uv.ravel()]
        m.markers = [c]
        events.append((t + 0.03, "/real/camera/markers", m))
        # an "ekf2_px4" estimate = the true drone pose + 5 mm noise (published in the mocap frame, as with cameras_mocap.yaml)
        i = np.searchsorted(d["tm"], t + d["dt"])
        Rb, pb = body_to_drone(quat_to_R(d["qB"][i]), d["pB"][i], d["R_BM"], d["t_BM"])
        o = Odometry(); st(o.header, T0 + t); o.header.frame_id = "world"
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = pb + np.random.normal(0, 0.005, 3)
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w) = R_to_quat(Rb)
        events.append((t + 0.035, "/drone1/ekf2/px4/odom", o))
    for t, topic, m in sorted(events, key=lambda e: e[0]):
        db.execute("INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)",
                   (ids[topic], int((T0 + t) * 1e9), serialize_message(m)))
    db.commit(); db.close()
    truth = dict(camera_position=d["t_WC"].tolist(), R_wc=d["R_WC"].ravel().tolist(), t_BM_mm=(1e3 * d["t_BM"]).tolist(),
                 dt_ms=1e3 * d["dt"])
    with open(os.path.join(out, "truth.yaml"), "w") as f:
        yaml.safe_dump(truth, f)
    with open(os.path.join(out, "cameras_runtime.yaml"), "w") as f:      # the odom above is already in the mocap frame
        yaml.safe_dump({"cameras": [{"index": 1, "name": "cam1", "position": d["t_WC"].tolist(),
                                     "R_wc": d["R_WC"].ravel().tolist(),
                                     "intrinsics": {"fx": 1360.0, "fy": 1360.0, "cx": 960.0, "cy": 540.0,
                                                    "width": 1920, "height": 1080}}]}, f)
    print("wrote", out, "\ntruth:", truth)


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "/tmp/synth_bag")
