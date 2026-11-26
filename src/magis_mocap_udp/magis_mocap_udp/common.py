"""Bag reading and the mocap-extrinsics file (used by mocap_extrinsics and localization_eval)."""
import os

import numpy as np
import yaml

from .se3 import quat_to_R

# marker frame -> drone base_link (same as aruco_detection.geometry): marker +y = nose (+x), marker +x = -y, z = z;
# the marker plane is MARKER_DZ above base_link
R_BM_DRONE = np.array([[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
MARKER_DZ = 0.032


def bag_files(path):
    """The .db3 file(s) of a ROS 2 bag given as its folder or one .db3."""
    import glob
    if path.endswith(".db3"):
        return [path]
    files = sorted(glob.glob(os.path.join(path, "*.db3")))
    if not files:
        raise RuntimeError("no .db3 in %s (is it a ROS 2 bag folder?)" % path)
    return files


def read_bag(path, topics):
    """{topic: [(bag_time_s, msg), ...]} for the topics present in a ROS 2 (Foxy, sqlite3) bag, plus {topic: type}.
    Reads the SQLite file directly (Foxy has no rosbag2_py)."""
    import sqlite3
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    out, types = {}, {}
    for f in bag_files(path):
        db = sqlite3.connect(f)
        rows = db.execute("SELECT id, name, type FROM topics").fetchall()
        types.update({name: typ for _, name, typ in rows})
        for tid, name, typ in rows:
            if name not in topics:
                continue
            cls = get_message(typ)
            lst = out.setdefault(name, [])
            for ts, data in db.execute("SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp", (tid,)):
                lst.append((ts * 1e-9, deserialize_message(bytes(data), cls)))
        db.close()
    return out, types


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def mocap_series(msgs):
    """Odometry (or PoseStamped, older bags) list -> t (N,), p (N,3), q (N,4) sorted, duplicates dropped."""
    t = np.array([stamp(m.header) for _, m in msgs])
    poses = [m.pose.pose if hasattr(m.pose, "pose") else m.pose for _, m in msgs]
    p = np.array([[x.position.x, x.position.y, x.position.z] for x in poses])
    q = np.array([[x.orientation.x, x.orientation.y, x.orientation.z, x.orientation.w] for x in poses])
    o = np.argsort(t, kind="stable")
    t, p, q = t[o], p[o], q[o]
    keep = np.r_[True, np.diff(t) > 0]
    return t[keep], p[keep], q[keep]


def odom_observations(msgs, R_wc, c, scale=1.0):
    """/raw_aruco_detection/droneK/odom (the POSE part only: the drone base_link in the world frame of the camera pose file that
    make aruco used, from raw_pose_node) -> t (N,), sols: per frame [(R_CM, t_CM, 0.0)], the MARKER pose in the camera.
    R_wc, c = that camera pose file's pose of the camera (optical frame -> world, camera centre): the world pose is converted back to the
    camera frame, undoing exactly what raw_pose_node did. One solution per frame (raw_pose_node has already chosen between the two
    IPPE solutions). scale = true marker size / the size make aruco used: a PnP with a wrong model size scales every camera-frame
    translation by size_used / size_true (the rotation is unchanged), so multiplying t_CM by scale puts it right."""
    from aruco_detection.pnp import marker_in_camera
    from .se3 import quat_to_R
    R_wc, c = np.asarray(R_wc, float), np.asarray(c, float)
    ts, sols = [], []
    for _, m in msgs:
        q, p = m.pose.pose.orientation, m.pose.pose.position
        R_wb = quat_to_R(np.array([q.x, q.y, q.z, q.w]))
        R_cm, t_cm = marker_in_camera(R_wc.T @ R_wb, R_wc.T @ (np.array([p.x, p.y, p.z]) - c))
        ts.append(stamp(m.header))
        sols.append([(R_cm, scale * t_cm, 0.0)])
    order = np.argsort(ts, kind="stable")
    t = np.array(ts)[order]
    sols = [sols[i] for i in order]
    keep = np.r_[True, np.diff(t) > 0]                     # drop repeated stamps
    return t[keep], [s_ for s_, k in zip(sols, keep) if k]


# ---------------------------------------------------------------------------------- extrinsics file


def load_extrinsics(path):
    """cameras_mocap.yaml -> dict(R_WC, t_WC, R_BM, t_BM, dt, doc)."""
    with open(os.path.expanduser(path)) as f:
        doc = yaml.safe_load(f)
    cam = doc["cameras"][0]
    mo = doc.get("mocap", {})
    bm = mo.get("body_to_marker", {"t": [0, 0, 0], "q_xyzw": [0, 0, 0, 1]})
    return dict(R_WC=np.array(cam["R_wc"], float).reshape(3, 3), t_WC=np.array(cam["position"], float),
                R_BM=quat_to_R(np.array(bm["q_xyzw"], float)), t_BM=np.array(bm["t"], float),
                dt=float(mo.get("time_offset_s", 0.0)), doc=doc)


def camera_pose_from_cameras_file(path, index=1):
    """(R_wc, c) of camera `index` of any cameras_*.yaml (via aruco_detection's loader, which understands every pose format)."""
    from aruco_detection.geometry import load_cameras
    for c in load_cameras(path)["cameras"]:
        if c["index"] == index:
            return np.asarray(c["R_wc"], float), np.asarray(c["c"], float)
    raise RuntimeError("camera %d not in %s" % (index, path))


def body_to_drone(R_WB, p_WB, R_BM, t_BM, dz=MARKER_DZ):
    """Mocap rigid body pose -> the pose aruco_detection publishes for the drone (base_link: marker centre - dz along its z,
    axes FLU with the nose toward the marker's top edge). Batched over N."""
    R_WM = R_WB @ R_BM
    p_WM = p_WB + R_WB @ t_BM if p_WB.ndim == 1 else p_WB + np.einsum("nij,j->ni", R_WB, t_BM)
    R_Wb = R_WM @ R_BM_DRONE.T
    z_axis = R_WM[..., :, 2]
    return R_Wb, p_WM - dz * z_axis
