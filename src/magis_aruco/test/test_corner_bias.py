"""The optional shared corner-bias state of ekf_core (EkfConfig.estimate_corner_bias).

A detector that returns marker edges g px too short makes a camera see the marker at the wrong range (depth error
Z^2 g / (f S)). Both cameras share g, so with two cameras that see the marker from different directions the filter can
estimate it and remove the depth bias. Off by default: test_ekf_core proves the default is identical to ekf_sim.
"""
import math

import numpy as np

from magis_aruco.ekf_core import NX, Ekf, EkfConfig
from magis_aruco.geometry import CameraModel, attitude_from_acc, camera_from_spec, marker_corners_body, intrinsics_matrix, fx_from_hfov

K = intrinsics_matrix(dict(fx=fx_from_hfov(1920, 70.4), width=1920, height=1080, cx=959.5, cy=539.5))


def two_cameras(d=1.0, tilt_in=6.0, h=4.0):
    specs = [dict(position=[0.0, -d, h], nadir_tilt_deg=tilt_in, tilt_toward=[0.0, 1.0], up_hint=[0.0, 1.0, 0.0]),
             dict(position=[0.0, d, h], nadir_tilt_deg=tilt_in, tilt_toward=[0.0, -1.0], up_hint=[0.0, 1.0, 0.0])]
    return [CameraModel(K, *camera_from_spec(s)) for s in specs]


def traj(t):
    A, w1, w2, w3 = 1.3, 0.35, 0.27, 0.5
    p = np.array([A * math.sin(w1 * t), A * math.sin(w2 * t + 1.0), 1.0 + 0.55 * math.sin(w3 * t)])
    a = np.array([-A * w1 ** 2 * math.sin(w1 * t), -A * w2 ** 2 * math.sin(w2 * t + 1.0), -0.55 * w3 ** 2 * math.sin(w3 * t)])
    return p, a, 0.6 * math.sin(0.2 * t)


def fly(estimate, g_true, seed=0, T=45.0, sigma=0.7):
    rng = np.random.RandomState(seed)
    cams = two_cameras()
    cb = marker_corners_body(0.05, 0.032)
    f = Ekf(EkfConfig(r_px_x=1.0, estimate_corner_bias=estimate), cams)
    err, t, k = [], 0.0, 0
    while t < T:
        ci = k % 2
        k += 1
        t += 1 / 60.0
        p, a, yaw = traj(t)
        uv, z = cams[ci].project(p + cb @ attitude_from_acc(a, yaw).T)
        edges = np.linalg.norm(uv - np.roll(uv, -1, axis=0), axis=1)
        ray = cams[ci].c - p
        ray /= np.linalg.norm(ray)
        ok = (z > 0.1).all() and (uv > 4).all() and (uv[:, 0] < 1916).all() and (uv[:, 1] < 1076).all() \
            and edges.min() >= 16 and ray[2] >= math.sin(math.radians(25))
        meas = None
        if ok:
            d = uv - uv.mean(axis=0)
            d /= np.linalg.norm(d, axis=1, keepdims=True)
            meas = uv - d * (g_true / math.sqrt(2.0)) + rng.normal(0, sigma, uv.shape)
        f.step(t, ci, meas)
        if t > 5 and f.initialised() and f.tracking():
            err.append(f.output(t)["p"] - p)
    return f, np.array(err)


def test_off_by_default_has_no_extra_state():
    f = Ekf(EkfConfig(), two_cameras())
    assert f.ig is None and f.nx == NX + 6 and f.corner_bias_px() is None


def test_bias_state_removes_the_depth_bias():
    f0, e0 = fly(False, 0.5)
    f1, e1 = fly(True, 0.5)
    assert len(e0) > 500 and len(e1) > 500
    z0, z1 = np.sqrt(np.mean(e0[:, 2] ** 2)), np.sqrt(np.mean(e1[:, 2] ** 2))
    assert z1 < 0.6 * z0, (z0, z1)
    g, sg = f1.corner_bias_px()
    assert 0.3 < g < 0.7 and sg < 0.2                       # learned most of the 0.5 px, with a smaller sigma than the prior 0.3


def test_bias_state_costs_nothing_without_a_bias():
    _, e0 = fly(False, 0.0)
    f1, e1 = fly(True, 0.0)
    assert np.sqrt(np.mean(e1[:, 2] ** 2)) < 1.25 * np.sqrt(np.mean(e0[:, 2] ** 2)) + 0.003
    assert abs(f1.corner_bias_px()[0]) < 0.15


def test_bias_is_held_when_only_one_camera_sees_the_marker():
    """Single-camera updates must not move g (it cannot be told from depth)."""
    f = Ekf(EkfConfig(r_px_x=1.0, estimate_corner_bias=True), two_cameras())
    cams, cb = f.cams, marker_corners_body(0.05, 0.032)
    t = 0.0
    p, a, yaw = traj(1.0)
    uv, _ = cams[0].project(p + cb @ attitude_from_acc(a, yaw).T)
    for i in range(80):                                     # camera 0 only, at 30 Hz: never "stereo"
        t += 1 / 30.0
        f.step(t, 0, uv + np.random.RandomState(i).normal(0, 0.7, uv.shape))
    assert f.initialised()
    assert f.x[f.ig] == 0.0 and abs(f.P[f.ig, f.ig] - 0.3 ** 2) < 1e-3
