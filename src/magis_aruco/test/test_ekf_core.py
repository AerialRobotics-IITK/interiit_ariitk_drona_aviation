"""ekf_core.Ekf must reproduce ekf_sim.EKF(mode="tight_x") on the same measurement stream."""
import importlib.util
import math
import os
import sys

import numpy as np
import pytest

from magis_aruco import ekf_core
from magis_aruco.ekf_core import Ekf, EkfConfig
from magis_aruco.geometry import CameraModel

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.abspath(os.path.join(HERE, "..", "..", "..", "external_tracking_ekf", "ekf_sim.py"))


def _load_sim():
    if not os.path.isfile(SIM):
        pytest.skip("external_tracking_ekf/ekf_sim.py not found")
    spec = importlib.util.spec_from_file_location("ekf_sim", SIM)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["ekf_sim"] = mod      # dataclasses (py3.8) look the module up by name
    spec.loader.exec_module(mod)
    return mod


def test_replay_matches_ekf_sim():
    sim = _load_sim()
    cfg = sim.Config(marker_size=0.05, duration=25.0, plots=False, layout="wall")
    rng = np.random.default_rng(3)
    cams = sim.make_cameras(cfg, math.radians(65), rng)
    frames = sim.simulate_measurements(cfg, cams, rng)
    ref = sim.EKF(cfg, cams, "tight_x")
    mine = Ekf(EkfConfig(marker_size=cfg.marker_size, marker_dz=cfg.marker_dz),
               [CameraModel(c.K, c.R_wc_est, c_est, c.name) for c, c_est in ((c, c.c_est) for c in cams)])
    worst, n_tracked = 0.0, 0
    for fr in frames:
        ref.step(fr)
        mine.step(fr.t, fr.cam, fr.uv)
        assert ref.initialised() == mine.initialised()
        if ref.initialised():
            worst = max(worst, float(np.abs(ref.x - mine.x).max()), float(np.abs(ref.P - mine.P).max()))
            assert ref.tracking() == mine.tracking()
            n_tracked += ref.tracking()
    assert n_tracked > 100, "the replay never tracked: the test would prove nothing"
    assert worst <= 1e-9, "ekf_core differs from ekf_sim by %g" % worst
    assert (ref.n_upd, ref.n_rej, ref.n_reinit) == (mine.n_upd, mine.n_rej, mine.n_reinit)


def test_output_prediction_is_forward_only():
    sim = _load_sim()
    cfg = sim.Config(marker_size=0.05, duration=8.0, plots=False, layout="wall")
    rng = np.random.default_rng(1)
    cams = sim.make_cameras(cfg, math.radians(65), rng)
    e = Ekf(EkfConfig(), [CameraModel(c.K, c.R_wc_est, c.c_est) for c in cams])
    for fr in sim.simulate_measurements(cfg, cams, rng):
        e.step(fr.t, fr.cam, fr.uv)
    x0 = e.x.copy()
    o = e.output(e.t + 0.1)
    assert np.allclose(o["p"], x0[:3] + x0[3:6] * 0.1 + 0.5 * x0[6:9] * 0.01)
    assert np.array_equal(e.x, x0)                       # output() does not touch the state
    assert np.allclose(e.output(e.t - 1.0)["p"], x0[:3])  # never extrapolates backwards


def test_ceiling_yaml_matches_ekf_sim_layout():
    """cameras_sim.yaml is the ceiling layout of ekf_sim (room corner origin: world = sim - (b/2, w/2, 0))."""
    from magis_aruco.geometry import load_cameras
    sim = _load_sim()
    cfg = sim.Config()
    assert cfg.layout == "ceiling"
    sc = sim.make_cameras(cfg, math.radians(float(cfg.angle)))
    yc = load_cameras(os.path.join(HERE, "..", "config", "cameras_sim.yaml"))["cameras"]
    for a, b in zip(sc, yc):
        assert np.allclose(a.c - [cfg.b / 2, cfg.w / 2, 0.0], b["c"], atol=1e-9)
        assert np.allclose(a.R_wc, b["R_wc"], atol=1e-9)
