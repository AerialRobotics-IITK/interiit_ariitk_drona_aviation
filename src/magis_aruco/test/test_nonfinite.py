"""A perfectly square marker image makes OpenCV 4.2's IPPE return its second solution as NaN (seen on a real run: the raw pose and,
through the roll / pitch smoother, the whole output attitude went NaN until the next re-init). Nothing non-finite may get through."""
import math

import numpy as np

import magis_aruco.ekf_core as core
from magis_aruco.ekf_core import Ekf, EkfConfig, RpSmoother
from magis_aruco.geometry import CameraModel, look_rotation, marker_corners_body, rot_zyx, rpy_from_R

K = np.array([[1360.887, 0, 960.0], [0, 1360.887, 540.0], [0, 0, 1.0]])
REAL_IPPE = core.solve_pnp_generic
CAM = CameraModel(K, look_rotation([0.0, 0.01, -1.0], (0, 1.0, 0)), np.array([0.0, 0.0, 3.0]))


def _corners(p=(0.2, -0.1, 1.0), yaw=0.4):
    cb = marker_corners_body(0.06, 0.032)
    pw = np.asarray(p) + cb @ rot_zyx(0.0, 0.0, yaw).T
    pc = (pw - CAM.c) @ CAM.R_wc
    return pc[:, :2] / pc[:, 2:3] * K[0, 0] + K[:2, 2]


def _ippe_with_nan(first_nan):
    def fake(obj, img, K_, flags):
        n, rv, tv, err = REAL_IPPE(obj, img, K_, flags)
        rv, tv = [np.array(x, dtype=float) for x in rv], [np.array(x, dtype=float) for x in tv]
        err = np.array(err, dtype=float).ravel()
        bad = 0 if first_nan else 1
        rv[bad][:] = np.nan
        err[bad] = np.nan
        return n, rv, tv, err
    return fake


def test_pnp_world_skips_a_nan_ippe_solution(monkeypatch):
    for first_nan in (True, False):
        monkeypatch.setattr(core, "solve_pnp_generic", _ippe_with_nan(first_nan))
        res = core.pnp_world(EkfConfig(marker_size=0.06), CAM, _corners(), full=True)
        assert res is not None
        assert all(np.all(np.isfinite(np.asarray(x))) for x in res)
        assert abs(res[0][2] - 1.0) < 0.05


def test_pnp_world_rejects_nan_corners():
    uv = _corners()
    uv[2, 0] = np.nan
    assert core.pnp_world(EkfConfig(marker_size=0.06), CAM, uv) is None


def test_smoother_ignores_nan():
    s = RpSmoother(EkfConfig())
    s.update(0.0, [0.1, -0.1])
    s.update(0.033, [np.nan, np.nan])
    s.update(0.066, [0.1, -0.1])
    assert np.all(np.isfinite(s.output()[0]))


def test_filter_output_stays_finite_through_a_nan_frame(monkeypatch):
    f = Ekf(EkfConfig(marker_size=0.06), [CAM])
    for k in range(90):
        monkeypatch.setattr(core, "solve_pnp_generic", _ippe_with_nan(True) if k == 45 else REAL_IPPE)
        f.step(k / 30.0, 0, _corners())
        if f.tracking():
            o = f.output(f.t)
            assert np.all(np.isfinite(o["R"])) and np.all(np.isfinite(o["p"]))
    assert abs(math.degrees(rpy_from_R(f.output(f.t)["R"])[2]) - math.degrees(0.4)) < 1.5
