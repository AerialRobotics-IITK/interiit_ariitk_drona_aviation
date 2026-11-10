import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from magis_apriltag import controller_report as ec  # noqa: E402


def _second_order(zeta, wn, d=0.5, t_end=10.0, dt=0.01):
    """Unit step of size d through a second order system: a known rise time, overshoot and settling time."""
    t = np.arange(0.0, t_end, dt)
    y = np.zeros_like(t)
    v = 0.0
    for i in range(1, t.size):
        a = wn * wn * (d - y[i - 1]) - 2 * zeta * wn * v
        v += a * dt
        y[i] = y[i - 1] + v * dt
    return t, y


def test_step_metrics_known_response():
    t, y = _second_order(zeta=0.5, wn=3.0)
    m = ec.step_metrics(t, y, 0.5, 0.015)
    assert abs(m["overshoot"] / 0.5 - math.exp(-math.pi * 0.5 / math.sqrt(1 - 0.25))) < 0.02      # 16.3 % overshoot
    assert 0.5 < m["rise_s"] < 0.9                                                                # ~0.65 s to 90 %
    assert 1.0 < m["settle_s"] < 3.5 and abs(m["final_err"]) < 1e-3


def test_step_metrics_never_settles_and_no_overshoot():
    t = np.arange(0.0, 10.0, 0.01)
    m = ec.step_metrics(t, 0.2 * t / 10.0, 0.5, 0.03)                                             # a slow ramp that never arrives
    assert math.isnan(m["settle_s"]) and math.isnan(m["rise_s"]) and m["overshoot"] == 0.0
    m = ec.step_metrics(t, 0.5 * (1 - np.exp(-t)), 0.5, 0.015)                                    # first order: no overshoot
    assert m["overshoot"] == 0.0 and abs(m["rise_s"] - math.log(10)) < 0.05


def test_report_pass_fail_table():
    res = [{"name": "step +x", "kind": "xy", "checks": [("rise 90 %", 1.2, 4.0, "s", True), ("overshoot", 0.2, 0.08, "m", False)]},
           {"name": "settle", "kind": "xy", "checks": [("settling", float("nan"), 8.0, "s", False)]}]
    md = ec.markdown(res, {"odom": "gazebo", "drift": "on"})
    assert "| step +x | rise 90 % | 1.200 s | <= 4.000 s | PASS |" in md
    assert "**FAIL**" in md and "never" in md and "1 of 3 checks passed" in md
