"""Synthetic check of the hand-eye solve: known camera pose, known marker offset on the body, pixel noise, time offset."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from magis_mocap_udp.extrinsics import calibrate  # noqa: E402
from magis_mocap_udp.se3 import R_to_quat, exp_so3, log_so3, marker_object_points, pnp_both, quat_to_R  # noqa: E402

K = np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1]])
SIZE = 0.05


def synth(seed=0, dt_true=0.035, n=900):
    rng = np.random.default_rng(seed)
    R_WC = exp_so3([np.pi, 0, 0]) @ exp_so3([0.01, -0.02, 0.4])          # looking down, a bit rotated
    t_WC = np.array([0.12, -0.08, 2.95])
    R_BM = exp_so3([0.03, -0.02, 1.2]); t_BM = np.array([0.015, -0.01, 0.02])
    pos = lambda t: np.array([0.8 * np.sin(0.21 * t), 0.5 * np.sin(0.37 * t + 1), 0.6 + 0.5 * np.sin(0.13 * t)])
    rot = lambda t: exp_so3([0.35 * np.sin(0.5 * t), 0.3 * np.cos(0.43 * t), 0.9 * np.sin(0.2 * t)])
    tm = np.arange(0, 60, 1 / 120.0)                                      # mocap 120 Hz
    pB = np.array([pos(t) for t in tm]); RB = np.array([rot(t) for t in tm])
    qB = np.array([R_to_quat(R) for R in RB])
    tc = np.sort(rng.uniform(1, 59, n))
    obs_t, sols, uvs = [], [], []
    for t in tc:
        Rb, pb = rot(t + dt_true), pos(t + dt_true)                         # camera stamp + dt = mocap stamp
        R_WM = Rb @ R_BM; p_WM = pb + Rb @ t_BM
        R_CM = R_WC.T @ R_WM; p_CM = R_WC.T @ (p_WM - t_WC)
        pc = marker_object_points(SIZE) @ R_CM.T + p_CM
        uv = (pc[:, :2] / pc[:, 2:]) * 1360.0 + [960, 540] + rng.normal(0, 0.3, (4, 2))
        s = pnp_both(uv, K, SIZE)
        if s:
            obs_t.append(t); sols.append(s); uvs.append(uv)
    return dict(R_WC=R_WC, t_WC=t_WC, R_BM=R_BM, t_BM=t_BM, tm=tm, pB=pB, qB=qB, tc=np.array(obs_t), sols=sols, uv=np.array(uvs), dt=dt_true)


def test_time_offset_and_extrinsics():
    d = synth()
    res, dt, idx, _, _, _ = calibrate(d["tc"], d["uv"], d["sols"], K, SIZE, d["tm"], d["pB"], d["qB"], max_speed=10,
                                      log=lambda *_: None)
    assert abs(dt - d["dt"]) < 0.002, dt
    assert np.linalg.norm(res["t_WC"] - d["t_WC"]) < 0.004, res["t_WC"]
    assert np.degrees(np.linalg.norm(log_so3(res["R_WC"].T @ d["R_WC"]))) < 0.2
    assert np.linalg.norm(res["t_BM"] - d["t_BM"]) < 0.004, res["t_BM"]
    assert np.degrees(np.linalg.norm(log_so3(res["R_BM"].T @ d["R_BM"]))) < 1.0


def test_quat_roundtrip():
    R = exp_so3([0.3, -1.2, 2.5])
    assert np.allclose(quat_to_R(R_to_quat(R)), R)


def _pose_only_data(seed, px_noise):
    """synth(), but the detection is only the ONE PnP pose per frame that raw_pose_node publishes (the lower-error IPPE solution)."""
    d = synth(seed=seed)
    return d, [[min(s, key=lambda x: x[2])] for s in d["sols"]]


def test_extrinsics_from_the_raw_detection_poses_only():
    """The path of make mocap_extrinsics: marker 1's raw detection in the camera frame + the mocap pose, no corner pixels."""
    from magis_mocap_udp.extrinsics import calibrate_poses
    d, one = _pose_only_data(3, 0.3)
    res, dt, idx, _, _, _ = calibrate_poses(d["tc"], one, d["tm"], d["pB"], d["qB"], max_speed=10, log=lambda *_: None)
    assert abs(dt - d["dt"]) < 0.004, dt
    assert np.linalg.norm(res["t_WC"] - d["t_WC"]) < 0.008, res["t_WC"]
    assert np.degrees(np.linalg.norm(log_so3(res["R_WC"].T @ d["R_WC"]))) < 0.4
    assert np.linalg.norm(res["t_BM"] - d["t_BM"]) < 0.008, res["t_BM"]
    assert "reproj_px" not in res


def test_flipped_and_edge_on_frames_do_not_spoil_the_pose_only_fit():
    """A fifth of the frames get a flipped PnP rotation and a wrong depth (the two-solution ambiguity), some are seen edge-on."""
    from magis_mocap_udp.extrinsics import calibrate_poses
    d, one = _pose_only_data(4, 0.3)
    rng = np.random.default_rng(9)
    bad = []
    for i, s in enumerate(one):
        R, t, e = s[0]
        if rng.random() < 0.2:                                              # a flip: tilt error of 40-80 deg about a horizontal axis
            ax = rng.normal(size=3); ax[2] = 0; ax /= np.linalg.norm(ax)
            R = exp_so3(ax * np.radians(rng.uniform(40, 80))) @ R
            t = t * rng.uniform(1.1, 1.4)                                   # and a wrong depth
        bad.append([(R, t, e)])
    res, dt, idx, _, _, _ = calibrate_poses(d["tc"], bad, d["tm"], d["pB"], d["qB"], max_speed=10, log=lambda *_: None)
    assert abs(dt - d["dt"]) < 0.006, dt
    assert np.linalg.norm(res["t_WC"] - d["t_WC"]) < 0.012, res["t_WC"]
    assert np.degrees(np.linalg.norm(log_so3(res["R_WC"].T @ d["R_WC"]))) < 0.8
    assert len(idx) < len(d["tc"])                                          # frames were rejected


def test_odom_observations_undo_the_camera_pose_that_raw_pose_node_used():
    """/raw_aruco_detection/drone1/odom (world frame of a camera pose file) -> the marker pose in the camera."""
    import types
    from aruco_detection.pnp import base_link_in_camera
    from magis_mocap_udp.common import odom_observations
    R_wc, c = exp_so3([np.pi, 0, 0]) @ exp_so3([0.01, -0.02, 0.4]), np.array([0.12, -0.08, 2.95])      # the file's camera pose
    R_cm, t_cm = exp_so3([0.2, -0.1, 0.7]) @ exp_so3([np.pi, 0, 0]), np.array([0.1, -0.2, 2.0])         # truth: marker in the camera
    R_cb, p_cb = base_link_in_camera(R_cm, t_cm)
    R_wb, p_wb = R_wc @ R_cb, R_wc @ p_cb + c                                  # what raw_pose_node publishes (world frame)
    q = R_to_quat(R_wb)
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=12, nanosec=500000000)),
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=p_wb[0], y=p_wb[1], z=p_wb[2]),
            orientation=types.SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3]))))
    t, sols = odom_observations([(0.0, msg), (0.1, msg)], R_wc, c)             # the repeated stamp is dropped
    assert len(t) == 1 and abs(t[0] - 12.5) < 1e-9
    R, tt, err = sols[0][0]
    assert np.allclose(R, R_cm, atol=1e-6) and np.allclose(tt, t_cm, atol=1e-9)


def test_a_detection_made_with_the_wrong_marker_size_is_rescaled():
    """make aruco used 5 cm for a 6 cm plate: every translation is 5/6 of the truth; scale = 6/5 puts it right."""
    import types
    from aruco_detection.pnp import base_link_in_camera
    from magis_mocap_udp.common import odom_observations
    R_wc, c = exp_so3([np.pi, 0, 0]), np.array([0.0, 0.0, 3.0])
    R_cm, t_true = exp_so3([0.1, -0.1, 0.3]) @ exp_so3([np.pi, 0, 0]), np.array([0.2, -0.1, 2.4])
    R_cb, p_cb = base_link_in_camera(R_cm, t_true * 5.0 / 6.0)                   # what raw_pose_node published with the wrong size
    R_wb, p_wb = R_wc @ R_cb, R_wc @ p_cb + c
    q = R_to_quat(R_wb)
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=1, nanosec=0)),
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=p_wb[0], y=p_wb[1], z=p_wb[2]),
            orientation=types.SimpleNamespace(x=q[0], y=q[1], z=q[2], w=q[3]))))
    # the 3.2 cm base-link offset is not scaled by the PnP, so undo it exactly: marker_in_camera first, then scale
    _, wrong = odom_observations([(0.0, msg)], R_wc, c)[1][0][0][:2]
    _, right = odom_observations([(0.0, msg)], R_wc, c, 6.0 / 5.0)[1][0][0][:2]
    assert np.allclose(right, 1.2 * wrong) and np.linalg.norm(right - t_true) < 1e-9
