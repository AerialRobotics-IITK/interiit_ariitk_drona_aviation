"""mocap_board_align.py: synthetic placements + a fake ROS 2 bag (sqlite, CDR PoseStamped), no ROS or camera needed.

    cd localization/calibration && python3 -I -m pytest -q tests/test_mocap_board_align.py
"""
import math
import os
import sqlite3
import struct
import sys

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import mocap_board_align as mba  # noqa: E402

# the truth: QTM frame turned 63 deg, shifted, slightly tilted; the body's balls 12 mm above the print, off the grid centre
T_WM_TRUE = mba.T(Rotation.from_euler("xyz", [0.4, -0.3, 63.0], degrees=True).as_matrix(), [0.82, -1.47, 0.006])
G_B_TRUE = mba.T(Rotation.from_euler("z", 7.0, degrees=True).as_matrix(), [0.21, -0.13, 0.012])   # body in the grid frame
T_BG_TRUE = mba.inv(G_B_TRUE)
PLACEMENTS = [("p1", 0.0, 0.0, 0.0), ("p2", 0.9, -0.6, 90.0), ("p3", -0.8, 0.7, 180.0), ("p4", 0.7, 0.8, -90.0),
              ("p5", -0.9, -0.8, 45.0)]


def placement(name, x, y, yaw, t0=None):
    return {"name": name, "board_xy": [x, y], "board_z": 0.005, "board_yaw_deg": yaw, "reference": name == "p1",
            "free": name != "p1", "capture_time": None if t0 is None else [t0, t0 + 3.0]}


def body_in_mocap(pl):
    return mba.inv(T_WM_TRUE) @ mba.grid_in_world(pl) @ mba.inv(T_BG_TRUE)


def noisy(M, rng, pos=0.0005, rot_deg=0.05):
    dR = Rotation.from_rotvec(np.radians(rot_deg) * rng.standard_normal(3)).as_matrix()
    return mba.T(dR @ M[:3, :3], M[:3, 3] + pos * rng.standard_normal(3))


def test_solve_recovers_the_frames():
    rng = np.random.default_rng(1)
    pls = [placement(*p) for p in PLACEMENTS]
    T_WG = [noisy(mba.grid_in_world(pl), rng, 0.001, 0.05) for pl in pls]
    T_MB = [noisy(body_in_mocap(pl), rng) for pl in pls]
    r = mba.solve(T_WG, T_MB, 0.012)
    assert np.linalg.norm(r["T_WM"][:3, 3] - T_WM_TRUE[:3, 3]) < 0.003
    dR = Rotation.from_matrix(r["T_WM"][:3, :3].T @ T_WM_TRUE[:3, :3]).magnitude()
    assert math.degrees(dR) < 0.15
    assert np.linalg.norm(mba.inv(r["T_BG"])[:3, 3] - G_B_TRUE[:3, 3]) < 0.003
    assert r["res_mm"].max() < 4.0


def test_wrong_body_height_shifts_only_z():
    pls = [placement(*p) for p in PLACEMENTS]
    r = mba.solve([mba.grid_in_world(pl) for pl in pls], [body_in_mocap(pl) for pl in pls], 0.012 + 0.010)
    d = r["T_WM"][:3, 3] - T_WM_TRUE[:3, 3]
    assert abs(abs(d[2]) - 0.010) < 0.001 and np.linalg.norm(d[:2]) < 0.001   # the 1 dof the floor placements cannot see


def test_spread_warnings():
    same = [mba.grid_in_world(placement(n, x, y, 0.0)) for n, x, y, _ in PLACEMENTS]
    assert any("headings" in w for w in mba.check_spread(same))
    assert not mba.check_spread([mba.grid_in_world(placement(*p)) for p in PLACEMENTS])


# ------------------------------------------------------------------------------------------------ end to end with a fake bag
def cdr_pose(t, p, q):
    frame = b"mocap\x00"
    b = struct.pack("<iII", int(t), int(round((t - int(t)) * 1e9)), len(frame)) + frame
    b += b"\x00" * ((-len(b)) % 8)
    return b"\x00\x01\x00\x00" + b + struct.pack("<7d", *p, *q)


def write_bag(path, series):
    os.makedirs(path)
    db = sqlite3.connect(os.path.join(path, "bag_0.db3"))
    db.execute("CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT, offered_qos_profiles TEXT)")
    db.execute("CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)")
    for i, (topic, rows) in enumerate(series.items(), 1):
        db.execute("INSERT INTO topics VALUES (?, ?, 'geometry_msgs/msg/PoseStamped', 'cdr', '')", (i, topic))
        for t, M in rows:
            q = Rotation.from_matrix(M[:3, :3]).as_quat()
            db.execute("INSERT INTO messages(topic_id, timestamp, data) VALUES (?, ?, ?)", (i, int(t * 1e9), cdr_pose(t, M[:3, 3], q)))
    db.commit()
    db.close()


def test_cdr_roundtrip():
    t, p, q = mba._pose_cdr(cdr_pose(1795892148.25, [1.0, -2.0, 3.0], [0.0, 0.0, 0.6, 0.8]))
    assert abs(t - 1795892148.25) < 1e-6 and np.allclose(p, [1, -2, 3]) and np.allclose(q, [0, 0, 0.6, 0.8])


def test_end_to_end(tmp_path):
    rng = np.random.default_rng(2)
    t0 = 1.7959e9
    pls = [placement(n, x, y, yaw, t0 + 10.0 * i) for i, (n, x, y, yaw) in enumerate(PLACEMENTS)]
    board, camera = [], []
    T_WC = mba.T(Rotation.from_euler("xyz", [180.0, 10.0, 2.0], degrees=True).as_matrix(), [0.14, -0.53, 3.15])
    T_MK = mba.inv(T_WM_TRUE) @ T_WC @ mba.T(np.eye(3), [0.05, 0.02, -0.03])
    for i, pl in enumerate(pls):
        for k in range(300):                       # 3 s at 100 Hz inside the window, then the board is carried (moving)
            board.append((t0 + 10.0 * i + 0.01 * k, noisy(body_in_mocap(pl), rng, 0.0002, 0.02)))
        for k in range(200):
            board.append((t0 + 10.0 * i + 3.5 + 0.01 * k, mba.T(np.eye(3), rng.uniform(-2, 2, 3))))
    for k in range(500):
        camera.append((t0 + 0.1 * k, noisy(T_MK, rng, 0.0002, 0.02)))
    bag = str(tmp_path / "bag")
    write_bag(bag, {"/real/mocap/charuco/pose": board, "/real/mocap/camera/pose": camera})
    cal = tmp_path / "cameras_calibrated.yaml"
    cal.write_text(yaml.safe_dump({"cameras": [{"index": 1, "name": "cam1", "position": T_WC[:3, 3].tolist(),
                                                "R_wc": T_WC[:3, :3].ravel().tolist()}],
                                   "calibration": {"session": "synthetic"}, "placements": pls}))
    out = tmp_path / "cameras_mocap.yaml"
    assert mba.main(["--bag", bag, "--body-height", "0.012", "--calibrated", str(cal), "--out", str(out)]) == 0
    doc = yaml.safe_load(out.read_text())
    T_MC = mba.T(np.array(doc["cameras"][0]["R_wc"]).reshape(3, 3), doc["cameras"][0]["position"])
    T_MC_true = mba.inv(T_WM_TRUE) @ T_WC
    assert np.linalg.norm(T_MC[:3, 3] - T_MC_true[:3, 3]) < 0.003
    assert len(doc["mocap"]["placements"]) == 5
    assert np.linalg.norm(np.array(doc["mocap"]["camera_body_in_optical"]["t"]) - [0.05, 0.02, -0.03]) < 0.003
    # what analyze.py does with it: world = T_W_C * T_M_C^-1 -> the true T_W_M
    T_WM = T_WC @ mba.inv(T_MC)
    assert np.linalg.norm(T_WM[:3, 3] - T_WM_TRUE[:3, 3]) < 0.003


def test_old_session_without_capture_time_is_reported(tmp_path):
    pls = [placement(*p) for p in PLACEMENTS]
    out = mba.windows(pls, (0, 1), np.array([0.0]), np.zeros((1, 3)), np.array([[0, 0, 0, 1.0]]), print)
    assert all(T is None and "capture_time" in why for _, T, why in out)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-q"]))
