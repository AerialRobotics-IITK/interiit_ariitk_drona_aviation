import json
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from magis_apriltag import evaluation as ev  # noqa: E402


def _path(t):
    """A circle of 0.4 m radius at 0.3 rad/s with a slow climb 0..1.2 m; the drone looks along its direction of travel."""
    w = 0.3
    return (0.4 * np.cos(w * t), 0.4 * np.sin(w * t), np.clip(0.06 * t, 0.0, 1.2), wrap_(w * t + np.pi / 2))


def wrap_(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def _synthetic(tmp_path, lag=0.05, bias_z=0.05, sx=0.003, sz=0.010, seed=1, drones=("drone1",)):
    rng = np.random.default_rng(seed)
    tt = np.arange(0.0, 30.0, 0.01)                                    # truth 100 Hz
    te = np.arange(0.2, 30.0, 1 / 30.0)                                # camera 30 Hz
    truth_rows, est_rows = [], []
    for d in drones:
        x, y, z, yaw = _path(tt)
        truth_rows += [(d, t, a, b, c, e, 0, 0, 0) for t, a, b, c, e in zip(tt, x, y, z, yaw)]
        # the estimate at time t shows the drone at t - lag, plus noise and a z bias
        x, y, z, yaw = _path(te - lag)
        est_rows += [(d, t, a + rng.normal(0, sx), b + rng.normal(0, sx), c + bias_z + rng.normal(0, sz),
                      wrap_(e + rng.normal(0, 0.01)), 0, 0, 0) for t, a, b, c, e in zip(te, x, y, z, yaw)]
    ev.write_csv(str(tmp_path / "truth.csv"), truth_rows)
    ev.write_csv(str(tmp_path / "est.csv"), est_rows)
    (tmp_path / "meta.json").write_text(json.dumps({"camera_xyz": [0.0, 0.0, 4.0], "detector": "synthetic"}))
    return str(tmp_path)


def test_csv_roundtrip_and_sorting(tmp_path):
    ev.write_csv(str(tmp_path / "truth.csv"), [("d", 2.0, 1, 2, 3, 0.1, 0, 0, 0), ("d", 1.0, 0, 0, 0, 0.0, 0, 0, 0)])
    ev.write_csv(str(tmp_path / "est.csv"), [("d", 1.5, 0, 0, 0, 0.0, 0, 0, 0)])
    data, meta = ev.load_run(str(tmp_path))
    assert meta == {} and list(data) == ["d"]
    assert list(data["d"]["truth"]["t"]) == [1.0, 2.0] and data["d"]["truth"]["z"][1] == 3.0   # sorted by time


def test_wrap_and_yaw_interpolation_across_pi():
    assert abs(ev.wrap(3 * np.pi / 2) + np.pi / 2) < 1e-12
    truth = {"t": np.array([0.0, 1.0]), "x": np.zeros(2), "y": np.zeros(2), "z": np.zeros(2), "yaw": np.array([3.1, -3.1])}
    g = ev.truth_at(truth, np.array([0.5]))
    assert abs(abs(g["yaw"][0]) - np.pi) < 0.05                                 # through +-pi, not through 0


def test_metrics_recover_known_noise_bias_and_lag(tmp_path):
    data, meta = ev.load_run(_synthetic(tmp_path))
    p = data["drone1"]
    e = ev.errors(p["est"], p["truth"], lag=-0.05)                              # the right lag: only noise and bias left
    s = ev.stat(e["ez"], 1e3)
    assert abs(s["mean"] - 50.0) < 2.0 and abs(s["std"] - 10.0) < 1.5            # z bias 50 mm, noise 10 mm
    assert abs(ev.stat(e["ex"], 1e3)["std"] - 3.0) < 0.5
    assert abs(math.degrees(ev.stat(e["eyaw"])["std"]) - math.degrees(0.01)) < 0.15
    lag, rms_best, rms0, lags, curve = ev.best_lag(p["est"], p["truth"])
    assert abs(lag + 0.05) < 0.011                                              # found: the estimate is 50 ms late
    assert rms_best < rms0                                                      # and the shift explains part of the error
    e0 = ev.errors(p["est"], p["truth"], 0.0)
    assert e0["eh"].mean() > e["eh"].mean() + 0.002                             # the lag (v * lag = 0.12 m/s * 0.05 s = 6 mm) adds to the noise in quadrature


def test_availability_detects_a_gap():
    t = np.concatenate([np.arange(0, 5, 1 / 30.0), np.arange(7, 10, 1 / 30.0)])      # 2 s without the tag
    a = ev.availability(t)
    assert abs(a["max_gap_s"] - 2.03) < 0.05 and 0.15 < a["lost_fraction"] < 0.25
    assert abs(a["rate_hz"] - 24.0) < 0.5                                         # average over the whole span, gap included


def test_summary_subsets_and_markdown(tmp_path):
    data, meta = ev.load_run(_synthetic(tmp_path, drones=("drone1", "drone2")))
    s = ev.summarize(data, meta)
    assert set(s["drones"]) == {"drone1", "drone2"} and "overall" in s
    assert s["overall"]["airborne"]["n"] < s["overall"]["all"]["n"]              # the first seconds are on the ground (z < 0.5)
    assert abs(s["drones"]["drone1"]["airborne"]["z_mm"]["mean"] - 50.0 - (-0.05 * 0.06 * 1e3)) < 6   # bias + a little lag effect
    md = ev.markdown(s)
    assert "| drone1 |" in md and "**all**" in md and "best lag" in md


def test_acceptance_check_passes_good_data_and_fails_bad(tmp_path):
    (tmp_path / "good").mkdir()
    data, meta = ev.load_run(_synthetic(tmp_path / "good", lag=0.0))
    rows = ev.check(ev.summarize(data, meta))
    assert rows and all(r[4] for r in rows), [r for r in rows if not r[4]]
    (tmp_path / "bad").mkdir()
    data, meta = ev.load_run(_synthetic(tmp_path / "bad", lag=0.0, bias_z=0.15, sx=0.03))        # z bias 150 mm, noise 30 mm
    rows = ev.check(ev.summarize(data, meta))
    failed = {r[1] for r in rows if not r[4]}
    assert "z RMS [mm]" in failed and "horizontal RMS [mm]" in failed
    assert "| drone1 | z RMS [mm] |" in ev.check_markdown(rows) and "**FAIL**" in ev.check_markdown(rows)


def test_report_writes_files_and_graphs(tmp_path):
    run = _synthetic(tmp_path)
    try:
        import matplotlib   # noqa: F401
        matplotlib.use("Agg")
        import matplotlib.pyplot  # noqa: F401
    except Exception:       # noqa: BLE001  (a broken matplotlib build on the host: the graphs are tested in the container)
        pytest.skip("matplotlib not usable here")
    s = ev.report(run)
    for f in ("summary.json", "summary.md", "trajectories.png", "timeseries.png", "error_time.png", "error_dist.png",
              "error_range.png", "lag.png"):
        assert os.path.getsize(os.path.join(run, f)) > 1000, f
    assert json.load(open(os.path.join(run, "summary.json")))["drones"]["drone1"]["all"]["n"] == s["drones"]["drone1"]["all"]["n"]
