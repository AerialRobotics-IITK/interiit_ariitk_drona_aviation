"""Phase 1 fixes: non-square pixels (fy), covariance of a predicted output, camera watchdog, clock jump, reset."""
import numpy as np

from magis_aruco.ekf_core import Ekf, EkfConfig, InputWatch, pnp_world
from magis_aruco.geometry import CameraModel, attitude_from_acc, look_rotation, marker_corners_body

K = np.array([[1360.0, 0, 960], [0, 1428.0, 540], [0, 0, 1]])           # fy 5 % above fx
CAM = CameraModel(K, look_rotation([0, 0.0087, -1], (0, 1, 0)), np.array([0, 0, 3.0]))


def _uv(p, yaw=0.3, size=0.06):
    cb = marker_corners_body(size, 0.032)
    return CAM.project(p + cb @ attitude_from_acc(np.array([0, 0, 9.81]), yaw).T)[0]


def test_projection_uses_fy():
    sq = CameraModel(np.array([[1360.0, 0, 960], [0, 1360.0, 540], [0, 0, 1]]), CAM.R_wc, CAM.c)
    pts = np.array([[0.2, 0.5, 1.0], [-0.3, -0.4, 0.5]])
    a, _ = CAM.project(pts)
    b, _ = sq.project(pts)
    assert np.allclose(a[:, 0], b[:, 0])
    assert np.allclose((a[:, 1] - 540) / (b[:, 1] - 540), 1428.0 / 1360.0)


def test_pnp_and_filter_are_unbiased_with_fy_not_fx():
    p = np.array([0.4, -0.3, 0.8])
    uv = _uv(p)
    z, _ = pnp_world(EkfConfig(marker_size=0.06), CAM, uv)
    assert np.abs(z[:3] - p).max() < 0.01, z
    f = Ekf(EkfConfig(marker_size=0.06, r_px_x=1.0), [CAM])
    for i in range(90):
        f.step(i / 30, 0, uv)
    assert np.abs(f.output(f.t)["p"] - p).max() < 0.01


def test_covariance_grows_with_the_prediction_horizon():
    f = Ekf(EkfConfig(marker_size=0.06, r_px_x=1.0), [CAM])
    uv = _uv(np.array([0.2, 0.1, 0.8]))
    for i in range(60):
        f.step(i / 30, 0, uv)
    a = np.sqrt(np.diag(f.output(f.t)["cov_p"]))
    b = np.sqrt(np.diag(f.output(f.t + 0.3)["cov_p"]))
    assert np.all(b > a * 1.05), (a, b)
    assert f.output(f.t + 0.3)["var_yaw"] > f.output(f.t)["var_yaw"]


def test_watchdog():
    w = InputWatch(timeout=0.3, gap=1.0)
    assert not w.fresh(5.0)                      # nothing received yet
    w.seen(5.0)
    assert w.fresh(5.2) and not w.fresh(5.4)     # the camera went quiet
    assert not w.fresh(4.0)                      # the node clock went backwards
    assert w.jumped(3.0, 5.0) and not w.jumped(4.5, 5.0) and not w.jumped(3.0, None)


def test_reset_forgets_the_track_and_reinitialises():
    f = Ekf(EkfConfig(marker_size=0.06), [CAM])
    uv = _uv(np.array([0.2, 0.1, 0.8]))
    for i in range(30):
        f.step(i / 30, 0, uv)
    assert f.tracking()
    f.reset()
    assert not f.initialised() and not f.tracking()
    for i in range(30):                          # a clock that restarted from 0
        f.step(i / 30, 0, uv)
    assert f.tracking() and np.abs(f.output(f.t)["p"] - np.array([0.2, 0.1, 0.8])).max() < 0.02
