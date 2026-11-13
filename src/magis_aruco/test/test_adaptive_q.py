"""Adaptive process noise: a still marker is much quieter, a manoeuvring one is still tracked as well as with the fixed noise."""
import dataclasses
import math

import numpy as np

from magis_aruco.ekf_core import Ekf, EkfConfig
from magis_aruco.geometry import CameraModel, attitude_from_acc, look_rotation, marker_corners_body

K = np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1]])
CAM = CameraModel(K, look_rotation([0, 0.0087, -1], (0, 1, 0)), np.array([0, 0, 3.0]))


def run(traj, cfg, seconds=14.0, fps=30, sigma=0.4, seed=0, latency=0.1):
    rng = np.random.RandomState(seed)
    f = Ekf(cfg, [CAM])
    cb = marker_corners_body(cfg.marker_size, cfg.marker_dz)
    err = []
    for i in range(int(seconds * fps)):
        t = i / fps
        p, yaw = traj(t)
        uv, _ = CAM.project(p + cb @ attitude_from_acc(np.array([0, 0, 9.81]), yaw).T)
        f.step(t, 0, uv + rng.normal(0, sigma, uv.shape))
        if t > 4 and f.tracking():
            pt, _ = traj(f.t + latency)
            err.append(f.output(f.t + latency)["p"] - pt)
    return np.array(err)


def still(t):
    return np.array([0.3, 0.2, 0.0]), 0.4


def moving(t):
    return np.array([0.4 * math.sin(1.5 * t), 0.3 * math.sin(1.8 * t), 0.6 + 0.15 * math.sin(1.2 * t)]), 0.8 * math.sin(t)


def test_still_marker_is_quieter_and_motion_is_not_worse():
    fixed = EkfConfig(marker_size=0.05, r_px_x=1.5)
    adaptive = dataclasses.replace(fixed, adaptive_q=True)
    e_fixed, e_ad = run(still, fixed), run(still, adaptive)
    assert np.sqrt((e_ad ** 2).mean()) < 0.9 * np.sqrt((e_fixed ** 2).mean())
    m_fixed, m_ad = run(moving, fixed), run(moving, adaptive)
    assert np.sqrt((m_ad ** 2).mean()) < 1.3 * np.sqrt((m_fixed ** 2).mean()) + 0.003
    assert np.abs(m_ad).max() < 0.15           # follows the motion, no runaway
