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
