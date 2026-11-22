"""EKF additions for a drone seen by a small, blurred marker: the blur edge-loss correction and the bounded-tilt (level) prior."""
import dataclasses
import math

import numpy as np

from magis_aruco.ekf_core import IRP, Ekf, EkfConfig
from magis_aruco.geometry import CameraModel, attitude_from_acc, look_rotation, marker_corners_body

K = np.array([[1412.0, 0, 959.0], [0, 1412.0, 513.0], [0, 0, 1.0]])
CAM = CameraModel(K, look_rotation([0, 0.0087, -1], (0, 1, 0)), np.array([0, 0, 3.0]))
CB = marker_corners_body(0.05, 0.032)


def corners(p, yaw=0.3):
    return CAM.project(p + CB @ attitude_from_acc(np.array([0, 0, 9.81]), yaw).T)[0]


def test_both_off_by_default():
    c = EkfConfig()
    assert c.blur_edge_gain == 0.0 and c.tilt_prior_deg == 0.0


def test_corners_grow_only_when_the_marker_moves():
    f = Ekf(EkfConfig(marker_size=0.05, blur_edge_gain=1.5), [CAM])
    uv0 = corners(np.array([0.0, 0.0, 1.0]))
    f.step(0.0, 0, uv0)
    still = f._unblur(1 / 30, uv0.copy())
    assert np.allclose(still, uv0)                                        # no image motion: nothing added
    fast = uv0 + np.array([6.0, 0.0])                                      # 6 px in 1/30 s = 180 px/s = 0.9 px of blur at 5 ms
    grown = f._unblur(2 / 30, fast.copy())
    side = lambda c: np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)])
    assert side(grown) - side(fast) == np.float64(side(grown) - side(fast)) and 0.8 < side(grown) - side(fast) < 1.3   # 1.5 * (0.9 - 0.2)


def test_no_correction_after_a_detection_gap():
    f = Ekf(EkfConfig(marker_size=0.05, blur_edge_gain=1.5), [CAM])
    uv0 = corners(np.array([0.0, 0.0, 1.0]))
    f._unblur(0.0, uv0)
    assert np.allclose(f._unblur(1.0, uv0 + 30.0), uv0 + 30.0)            # a second later: no speed can be measured


def _tilt_sigma(cfg, seconds=20):
    f = Ekf(cfg, [CAM])
    rng = np.random.RandomState(0)
    uv = corners(np.array([0.2, -0.1, 0.03]))
    for i in range(int(seconds * 30)):
        f.step(i / 30.0, 0, uv + rng.normal(0, 0.2, uv.shape))
    return math.degrees(math.sqrt(np.diag(f.P[IRP, IRP]).max())), math.sqrt(np.linalg.eigvalsh(f.P[:3, :3]).max()), f


def test_level_prior_bounds_the_tilt_and_the_depth_sigma():
    base = EkfConfig(marker_size=0.05, r_px_x=1.5, adaptive_q=True, estimate_tilt=True)
    free_tilt, free_pos, _ = _tilt_sigma(base)
    prior_tilt, prior_pos, f = _tilt_sigma(dataclasses.replace(base, tilt_prior_deg=8.0))
    assert prior_tilt < free_tilt and prior_tilt < 4.0                    # at rest: held near level
    assert prior_pos < free_pos
    assert abs(f.output(f.t)["p"][2] - 0.03) < 0.02


def test_level_prior_still_follows_a_real_tilt():
    cfg = EkfConfig(marker_size=0.05, r_px_x=1.0, adaptive_q=False, estimate_tilt=True, tilt_prior_deg=8.0)
    f = Ekf(cfg, [CAM])
    R = attitude_from_acc(np.array([2.0, 0.0, 9.81]), 0.3)                  # about 11.5 deg of tilt
    uv = CAM.project(np.array([0.1, 0.1, 1.0]) + CB @ R.T)[0]
    for i in range(90):
        f.step(i / 30.0, 0, uv)
    pitch = f.x[9]
    assert abs(math.degrees(pitch)) > 2.0                                   # it did not flatten the tilt to zero (weakly observable: pulled toward level)
    assert np.abs(f.output(f.t)["p"] - np.array([0.1, 0.1, 1.0])).max() < 0.03   # and the position, which is what matters, stays right


def test_implausible_reinit_is_refused_and_a_persistent_one_accepted():
    cfg = EkfConfig(marker_size=0.05, r_px_x=1.0, reinit_jump_m=0.4, reinit_jump_confirm=10, reinit_after=3)
    f = Ekf(cfg, [CAM])
    good = corners(np.array([0.2, 0.1, 1.0]))
    for i in range(30):
        f.step(i / 30.0, 0, good)
    far = corners(np.array([0.2, 0.7, 0.3]))                                # a "marker" 1.2 m from the drone, 0.3 s after the last good frame
    for i in range(30, 36):
        f.step(i / 30.0, 0, far)
    assert f.n_init_rejected > 0 and np.linalg.norm(f.x[:3] - np.array([0.2, 0.1, 1.0])) < 0.1      # the good track survived
    for i in range(36, 70):
        f.step(i / 30.0, 0, far)
    assert np.linalg.norm(f.x[:3] - np.array([0.2, 0.7, 0.3])) < 0.1                                  # persistent: accepted after the confirmation


def test_reinit_gate_is_off_by_default_and_allows_a_long_gap():
    assert EkfConfig().reinit_jump_m == 0.0
    f = Ekf(EkfConfig(marker_size=0.05, reinit_jump_m=0.4), [CAM])
    for i in range(30):
        f.step(i / 30.0, 0, corners(np.array([0.2, 0.1, 1.0])))
    f.step(3.0, 0, corners(np.array([0.2, 0.7, 0.9])))                       # after 2 s of nothing the drone can be 0.6 m away
    for i in range(1, 8):
        f.step(3.0 + i / 30.0, 0, corners(np.array([0.2, 0.7, 0.9])))
    assert np.linalg.norm(f.x[:3] - np.array([0.2, 0.7, 0.9])) < 0.1
