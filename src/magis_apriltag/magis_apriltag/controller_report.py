"""Limits, metrics and report of the controller test (eval_controller). No ROS in here: runs anywhere, unit tested."""
import math

import numpy as np

# Limits for PASS / FAIL (m, s, rad). Generous on purpose: the drone drifts (drift model), the firmware has its own lag,
# the point is to catch a broken controller, not to rank gains. Change them here when you tune.
THRESHOLDS = {
    "rise_xy_s": 4.0, "rise_z_s": 4.0, "rise_yaw_s": 4.0,          # time to 90 % of the step
    "overshoot_xy_m": 0.08, "overshoot_z_m": 0.10, "overshoot_yaw_rad": 0.15,
    "settle_xy_s": 10.0, "settle_band_xy_m": 0.04,           # xy: slow integral convergence under the simulated drift: 8.0-8.5 s measured
    "settle_z_s": 8.0, "settle_yaw_s": 8.0,                        # time after which it stays within the band
    "final_xy_m": 0.05, "final_z_m": 0.05, "final_yaw_rad": 0.06,  # steady state error (mean of the last 2 s)
    "offaxis_m": 0.10,                                             # sideways deviation during a straight step
    "speed_error_ms": 0.07, "speed_cap_factor": 1.25,              # velocity run: mean speed vs commanded; cap on the speed
    "vel_other_axes_m": 0.20, "vel_z_m": 0.08,                     # drift sideways / in z during a velocity run
    "brake_s": 3.5, "brake_distance_m": 0.6, "hold_drift_m": 0.06,
    "takeoff_stray_m": 0.08,                                        # take-off: largest distance from the start x, y while going up (before the fix 98-137 mm)
    "stick_limit_us": 180,                                         # max_tilt_deg 12 * stick_per_deg 14 = 168, + margin
    "wrap_extra_rad": 0.4,                                         # yaw across +-pi: extra rotation beyond the short way
}


# ------------------------------------------------------------------------------------------------- pure functions
def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def step_metrics(t, y, target, band):
    """Response y(t) to a step of size `target` commanded at t = 0 (y starts at 0).
    rise: time to 90 % of the step; overshoot: how far past the target (>= 0); settle: the time after which y stays within
    `band` of the target (NaN = never settled); final: mean error over the last 2 s."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    d = float(target)
    prog = y / d if d != 0 else np.zeros_like(y)
    idx = np.where(prog >= 0.9)[0]
    rise = float(t[idx[0]]) if idx.size else float("nan")
    over = float(max(0.0, (prog.max() - 1.0) * abs(d))) if prog.size else float("nan")
    outside = np.abs(y - d) > band
    settle = float("nan") if (outside.size and outside[-1]) else (float(t[np.where(outside)[0][-1]]) if outside.any() else 0.0)
    tail = y[t > t[-1] - 2.0] if t.size else y
    final = float(tail.mean() - d) if tail.size else float("nan")
    return {"rise_s": rise, "overshoot": over, "settle_s": settle, "final_err": final}


def _nan(x):
    return x is None or (isinstance(x, float) and math.isnan(x))


def _fmt(v, unit):
    if _nan(v):
        return "never"
    return ("%.3f" % v if abs(v) < 100 else "%.0f" % v) + (" " + unit if unit else "")


def markdown(results, meta):
    lines = ["# Controller test (cmd_pos / cmd_vel) on the real firmware in Gazebo", "",
             "Odometry fed to the controller: **%s**. Judged on Gazebo's ground truth. Run: %s" % (
                 meta.get("odom"), ", ".join("%s = %s" % kv for kv in meta.items() if kv[0] != "odom")), "",
             "| test | check | measured | limit | result |", "|---|---|---|---|---|"]
    for r in results:
        for n, v, lim, u, ok in r["checks"]:
            lines.append("| %s | %s | %s | <= %s | %s |" % (r["name"], n, _fmt(v, u), _fmt(lim, u), "PASS" if ok else "**FAIL**"))
    npass = sum(1 for r in results for c in r["checks"] if c[4])
    ntot = sum(len(r["checks"]) for r in results)
    lines += ["", "**%d of %d checks passed.**" % (npass, ntot), ""]
    return "\n".join(lines)


def plot(results, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    sel = [r for r in results if "y" in r]
    if not sel:
        return
    cols = 4
    rows = int(math.ceil(len(sel) / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 2.9 * rows), squeeze=False)
    for ax, r in zip(axes.ravel(), sel):
        ax.plot(r["t"], r["y"], color="#1f77b4", lw=1.6, label="truth")
        if r.get("target") is not None:
            ax.axhline(r["target"], color="#d62728", ls="--", lw=1, label="setpoint")
            ax.axhline(0, color="k", lw=0.4)
        if r["kind"] == "vel":
            ax.axvline(r["t_stop"], color="gray", ls=":", lw=1, label="last command")
        ok = all(c[4] for c in r["checks"])
        ax.set_title(("PASS  " if ok else "FAIL  ") + r["name"], fontsize=8, color="#2ca02c" if ok else "#d62728")
        ax.set_xlabel("time [s]", fontsize=7)
        ax.set_ylabel({"xy": "along the step [m]", "z": "z change [m]", "yaw": "yaw change [rad]", "vel": "speed [m/s]",
                       "wrap": "yaw travelled [rad]"}[r["kind"]], fontsize=7)
        ax.tick_params(labelsize=7)
        ax.grid(alpha=0.3)
    for ax in axes.ravel()[len(sel):]:
        ax.axis("off")
    axes[0][0].legend(fontsize=6)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)
