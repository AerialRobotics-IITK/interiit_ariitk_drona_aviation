"""odom_filtered carries roll / pitch (smoothed PnP tilt, RpSmoother), not just yaw: the constant-velocity EKF has no acceleration state,
so the attitude can no longer come from attitude_from_acc."""
import math

import numpy as np

from magis_aruco.ekf_core import Ekf, EkfConfig, RpSmoother
from magis_aruco.geometry import CameraModel, look_rotation, marker_corners_body, rot_zyx, rpy_from_R


def _project(cam, pw):
    pc = (pw - cam.c) @ cam.R_wc
    return pc[:, :2] / pc[:, 2:3] * cam.K[0, 0] + cam.K[:2, 2]


def test_filtered_attitude_follows_tilt():
    K = np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1]])
    cam = CameraModel(K, look_rotation([0.0, 0.01, -1.0], (0, 1.0, 0)), np.array([0.0, 0.0, 3.0]))
    cfg = EkfConfig()
    f = Ekf(cfg, [cam])
    roll, pitch, yaw = math.radians(8.0), math.radians(-5.0), math.radians(30.0)
    R = rot_zyx(roll, pitch, yaw)
    p = np.array([0.2, -0.1, 1.0])
    cb = marker_corners_body(cfg.marker_size, cfg.marker_dz)
    uv = _project(cam, p + cb @ R.T)
    for k in range(60):
        f.step(k / 30.0, 0, uv)
    o = f.output(f.t)
    r, pt, y = rpy_from_R(o["R"])
    assert abs(math.degrees(r - roll)) < 1.5
    assert abs(math.degrees(pt - pitch)) < 1.5
    assert abs(math.degrees(y - yaw)) < 1.5


def test_smoother_is_calm_at_rest_and_quick_when_moving():
    cfg = EkfConfig(adaptive_q=True)
    s = RpSmoother(cfg)
    rng = np.random.default_rng(0)
    for k in range(300):                              # still: 10 s of 3 deg noise around 0
        s.set_motion(0.0)
        s.update(k / 30.0, rng.normal(0, math.radians(3.0), 2))
    assert np.degrees(np.abs(s.output()[0])).max() < 1.0
    for k in range(300, 310):                         # moving: a 20 deg step is followed within 1/3 s
        s.set_motion(1.0)
        s.update(k / 30.0, np.radians([20.0, -20.0]))
    assert np.allclose(np.degrees(s.output()[0]), [20.0, -20.0], atol=1.0)
