import numpy as np

from localization_eval import core, runs
from magis_mocap_udp.se3 import R_to_quat, rpy_from_R, quat_to_R


def series(t, p, yaw=0.0, v=None):
    q = np.tile(R_to_quat(np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])), (len(t), 1))
    return core.Series(t, p, np.full((len(t), 3), np.nan) if v is None else v, q)


def test_errors_interpolate_the_truth_to_the_stamps_of_the_estimate():
    tt = np.arange(0, 10, 0.01)
    truth = series(tt, np.stack([tt, 0 * tt, 1 + 0 * tt], 1), v=np.tile([1.0, 0, 0], (len(tt), 1)))
    te = np.arange(0.5, 9.0, 0.033)
    est = series(te, np.stack([te + 0.004, 0 * te + 0.002, 1.003 + 0 * te], 1), yaw=0.1, v=np.tile([1.0, 0, 0.05], (len(te), 1)))
    e = core.errors(est, truth)
    assert np.allclose(e["ep"], [0.004, 0.002, 0.003], atol=1e-6)
    assert np.allclose(e["ev"], [0, 0, 0.05], atol=1e-6)
    assert np.allclose(e["er"][:, 2], 0.1, atol=1e-6)
    s = core.stats(e["ep"])
    assert abs(s["norm"]["rmse"] - np.linalg.norm([0.004, 0.002, 0.003])) < 1e-6


def test_no_error_where_the_truth_has_a_hole():
    tt = np.r_[np.arange(0, 2, 0.01), np.arange(5, 7, 0.01)]
    truth = series(tt, np.zeros((len(tt), 3)))
    est = series(np.arange(0.5, 6.5, 0.05), np.zeros((120, 3)))
    e = core.errors(est, truth, max_gap=0.1)
    assert not np.any((e["t"] > 2.0) & (e["t"] < 4.9))


def test_the_lag_is_found():
    tt = np.arange(0, 20, 0.005)
    path = np.stack([np.sin(tt), np.cos(0.7 * tt), 1 + 0.1 * np.sin(1.3 * tt)], 1)
    truth = series(tt, path)
    te = np.arange(1, 19, 0.02)
    late = np.stack([np.sin(te - 0.08), np.cos(0.7 * (te - 0.08)), 1 + 0.1 * np.sin(1.3 * (te - 0.08))], 1)   # the estimate is the path 80 ms ago
    shift, best, zero = core.estimate_lag(series(te, late), truth)
    assert abs(shift + 0.08) < 0.011 and best < zero


def test_mocap_body_to_base_link_with_lever_arm_velocity():
    q = R_to_quat(np.eye(3))
    p, qb, v, w = core.base_link_truth([1.0, 2.0, 1.1], q, [0.1, 0.0, 0.0], [0.0, 0.0, 2.0], np.eye(3), [0.0, 0.0, 0.0], dz=0.032)
    # the plate frame = the body frame here, base_link is 0.032 below the plate
    assert np.allclose(p, [1.0, 2.0, 1.1 - 0.032], atol=1e-9)
    # w x r with r = (0, 0, -0.032) and w = (0, 0, 2) is zero: the velocity is the body velocity
    assert np.allclose(v, [0.1, 0.0, 0.0], atol=1e-9)
    p2, _, v2, _ = core.base_link_truth([0, 0, 1.0], R_to_quat(np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])), [0, 0, 0], [0, 0, 0],
                                        np.eye(3), [0, 0, 0], dz=0.1)
    assert np.allclose(p2, [0, 0.1, 1.0], atol=1e-9)


def test_runs_new_resolve_list(tmp_path, monkeypatch, capsys):
    monkeypatch.setenv("MAGIS_VISION_TESTS", str(tmp_path))
    a = runs.new_run("static_01", note="on the floor", meta={"profile": "x"})
    assert runs.resolve("latest") == a and runs.resolve("static_01") == a and runs.resolve("1") == a
    assert runs.new_run("static_01", reuse_minutes=60) == a
    runs.list_runs()
    assert "static_01" in capsys.readouterr().out


def test_report_on_a_synthetic_run(tmp_path):
    from localization_eval import report
    tt = np.arange(0, 20, 0.01)
    path = np.stack([0.3 * np.sin(tt), 0.2 * np.cos(tt), 1 + 0.05 * np.sin(2 * tt)], 1)
    rng = np.random.RandomState(0)

    def write(name, t, p, noise):
        q = np.tile(R_to_quat(np.eye(3)), (len(t), 1))
        v = np.full((len(t), 3), np.nan)
        arr = np.hstack([t[:, None], p + rng.normal(0, noise, p.shape), v, q])
        np.savetxt(str(tmp_path / name), arr, delimiter=",", header=",".join(core.COLUMNS), comments="", fmt="%.6f")
    write("truth_drone1.csv", tt, path, 0.0)
    write("ekf_drone1.csv", tt[::1], path, 0.003)
    te = tt[::3]
    write("raw_drone1.csv", te, path[::3], 0.01)
    doc = report.report_run(str(tmp_path), quiet=True)
    d = doc["drones"]["drone1"]
    assert d["ekf"]["position"]["norm"]["rmse"] < d["raw"]["position"]["norm"]["rmse"]
    assert 0.004 < d["ekf"]["position"]["norm"]["rmse"] < 0.008
    assert d["ekf_coverage"] > 0.95
    assert (tmp_path / "report" / "summary.md").exists() and (tmp_path / "report" / "overview_drone1.png").exists()


def test_drone_body_truth_is_the_body_itself_without_offset():
    from localization_eval.core import drone_body_truth
    q = np.array([0.0, 0.0, np.sin(0.2), np.cos(0.2)])
    p, qb, v, w = drone_body_truth([1.0, 2.0, 3.0], q, [0.1, 0.0, 0.0], [0.0, 0.0, 0.5])
    assert np.allclose(p, [1.0, 2.0, 3.0]) and np.allclose(qb, q) and np.allclose(v, [0.1, 0.0, 0.0])
    assert np.allclose(w, [0.0, 0.0, 0.5])


def test_drone_body_truth_offset_and_lever_arm():
    from localization_eval.core import drone_body_truth
    q = np.array([0.0, 0.0, np.sin(np.pi / 4), np.cos(np.pi / 4)])             # yaw 90 deg: body x points along world y
    p, _, v, _ = drone_body_truth([0.0, 0.0, 1.0], q, [0.0, 0.0, 0.0], [0.0, 0.0, 1.0], offset_b=[0.1, 0.0, 0.0])
    assert np.allclose(p, [0.0, 0.1, 1.0], atol=1e-9)                           # 0.1 m along the body x = world y
    assert np.allclose(v, [-0.1, 0.0, 0.0], atol=1e-9)                          # w x r = (0,0,1) x (0,0.1,0)


def test_window_stats_separate_the_offset_from_the_noise():
    n = 400
    rng = np.random.RandomState(0)
    ep = np.tile([0.0, 0.0, -0.08], (n, 1)) + 0.002 * rng.randn(n, 3)
    ev = np.full((n, 3), np.nan)                       # no velocity known: NaN, not 0
    er = np.zeros((n, 3))
    s = core.window_stats(ep, ev, er)
    assert s["n"] == n
    assert abs(s["mean"][2] + 0.08) < 1e-3 and abs(s["rmse"][2] - 0.08) < 1e-3
    assert abs(s["mean"][0]) < 1e-3
    assert np.all(np.isnan(s["mean"][3:6]))


def test_expected_specific_force_at_rest_is_gravity_in_the_body():
    t = np.arange(0, 2, 0.01)
    v = np.zeros((len(t), 3))
    roll = np.radians(10.0)                            # rolled 10 deg: gravity shows up on body y
    R = np.array([[1, 0, 0], [0, np.cos(roll), -np.sin(roll)], [0, np.sin(roll), np.cos(roll)]])
    q = np.tile(R_to_quat(R), (len(t), 1))
    tt, f = core.expected_specific_force(t, v, q, g=9.81)
    assert len(tt) > 100
    assert np.allclose(f.mean(0), [0, 9.81 * np.sin(roll), 9.81 * np.cos(roll)], atol=1e-6)


def test_expected_specific_force_sees_a_vertical_acceleration():
    t = np.arange(0, 2, 0.01)
    v = np.stack([0 * t, 0 * t, 0.5 * t], 1)           # accelerating up at 0.5 m/s^2
    q = np.tile([0, 0, 0, 1.0], (len(t), 1))
    _, f = core.expected_specific_force(t, v, q, g=9.81)
    assert np.allclose(f[:, 2], 10.31, atol=1e-6)
