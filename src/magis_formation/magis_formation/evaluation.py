"""Desired vs actual trajectory: accuracy metrics and plots. No ROS.

Input: the CSV written by trajectory_recorder (one row per drone per formation tick):

    t, drone, state, rx, ry, rz, rvx, rvy, rvz, ax, ay, az, avx, avy, avz

  r*  desired position / velocity (/droneK/formation/reference, the ideal position and the velocity setpoint sent)
  a*  actual position / velocity  (/droneK/gz/odom, Gazebo ground truth, interpolated to t)
  state  'wave' while the drone flies a planned move, 'hold' while it holds a point

Metrics per drone (all in metres unless stated):
  err_3d / err_xy / err_z   |actual - desired| at the same time      (all airborne samples)
  path_dev                  distance from the actual position to the desired path of the move
                            (the drone may lag along the line; this is the formation_makin.md e_track)
  along / cross             error split along / across the direction of motion (moving samples)
  lag_s                     time shift that best aligns actual with desired (whole flight)
  hold_drift                |actual - hold point| while holding (the e_drift of formation_makin.md)
  final_err                 error at the last sample
and for the swarm: the smallest actual and desired centre distance between any two drones.

    python3 -m magis_formation.evaluation results/<run>            # report + plots
"""
import csv
import os
import sys
from collections import OrderedDict

import numpy as np

COLS = ("t", "drone", "state", "rx", "ry", "rz", "rvx", "rvy", "rvz", "ax", "ay", "az", "avx", "avy", "avz")
MOVING_SPEED = 0.02          # m/s: desired speed above which along/cross-track errors are computed


# ---- loading ---------------------------------------------------------------------------------
def load(path):
    """{drone: dict of numpy arrays t, state, ref (n,3), ref_v, act, act_v}, drones in file order."""
    rows = OrderedDict()
    with open(path) as f:
        for r in csv.DictReader(f):
            rows.setdefault(r["drone"], []).append(r)
    out = OrderedDict()
    for name, rs in rows.items():
        rs.sort(key=lambda r: float(r["t"]))
        g = lambda *k: np.array([[float(r[c]) for c in k] for r in rs])   # noqa: E731
        out[name] = {"t": g("t")[:, 0], "state": np.array([r["state"] for r in rs]),
                     "ref": g("rx", "ry", "rz"), "ref_v": g("rvx", "rvy", "rvz"),
                     "act": g("ax", "ay", "az"), "act_v": g("avx", "avy", "avz")}
    return out


def segments(state):
    """[(start, stop)] index ranges (stop exclusive) of consecutive 'wave' samples."""
    segs, start = [], None
    for i, s in enumerate(state):
        if s == "wave" and start is None:
            start = i
        elif s != "wave" and start is not None:
            segs.append((start, i))
            start = None
    if start is not None:
        segs.append((start, len(state)))
    return segs


# ---- metrics ---------------------------------------------------------------------------------
def stats(x):
    x = np.asarray(x, dtype=float)
    if x.size == 0:
        return {"n": 0, "mean": float("nan"), "rms": float("nan"), "p95": float("nan"), "max": float("nan")}
    return {"n": int(x.size), "mean": float(np.mean(x)), "rms": float(np.sqrt(np.mean(x * x))),
            "p95": float(np.percentile(x, 95)), "max": float(np.max(x))}


def path_deviation(act, ref, segs):
    """Per moving sample: distance to the desired path of its move (polyline through the desired
    positions of that move, which for the planner's moves are straight segments)."""
    dev = np.full(len(act), np.nan)
    for a, b in segs:
        poly = ref[a:b]
        if len(poly) < 2:
            dev[a:b] = np.linalg.norm(act[a:b] - poly[0], axis=1) if len(poly) else np.nan
            continue
        p0, p1 = poly[:-1], poly[1:]
        d = p1 - p0
        l2 = np.maximum(np.sum(d * d, axis=1), 1e-12)
        for i in range(a, b):
            u = np.clip(np.sum((act[i] - p0) * d, axis=1) / l2, 0.0, 1.0)
            dev[i] = np.min(np.linalg.norm(p0 + u[:, None] * d - act[i], axis=1))
    return dev


def best_lag(t, ref, act, max_lag=2.0, step=0.02):
    """Delay (s) of the actual trajectory behind the desired one that minimises the RMS error."""
    if len(t) < 10 or t[-1] - t[0] < 2 * max_lag:
        return float("nan")
    best, best_rms = 0.0, float("inf")
    for lag in np.arange(0.0, max_lag + 1e-9, step):
        tt = t[t >= t[0] + lag]
        shifted = np.column_stack([np.interp(tt - lag, t, ref[:, k]) for k in range(3)])
        rms = np.sqrt(np.mean(np.sum((np.column_stack([np.interp(tt, t, act[:, k]) for k in range(3)])
                                      - shifted) ** 2, axis=1)))
        if rms < best_rms:
            best, best_rms = float(lag), rms
    return best


def drone_metrics(d):
    e = d["act"] - d["ref"]
    moving = d["state"] == "wave"
    segs = segments(d["state"])
    dev = path_deviation(d["act"], d["ref"], segs)
    speed = np.linalg.norm(d["ref_v"], axis=1)
    fast = moving & (speed > MOVING_SPEED)
    along = cross = np.array([])
    if np.any(fast):
        u = d["ref_v"][fast] / speed[fast, None]
        along = np.sum(e[fast] * u, axis=1)
        cross = np.linalg.norm(e[fast] - along[:, None] * u, axis=1)
    hold = ~moving
    return OrderedDict([
        ("samples", int(len(d["t"]))), ("duration_s", float(d["t"][-1] - d["t"][0]) if len(d["t"]) else 0.0),
        ("moves", len(segs)),
        ("err_3d", stats(np.linalg.norm(e, axis=1))),
        ("err_xy", stats(np.linalg.norm(e[:, :2], axis=1))),
        ("err_z", stats(np.abs(e[:, 2]))),
        ("err_3d_moving", stats(np.linalg.norm(e[moving], axis=1))),
        ("path_dev", stats(dev[moving])),
        ("along", stats(np.abs(along))), ("along_mean_signed", float(np.mean(along)) if along.size else float("nan")),
        ("cross", stats(cross)),
        ("hold_drift", stats(np.linalg.norm(e[hold], axis=1))),
        ("lag_s", best_lag(d["t"], d["ref"], d["act"])),
        ("final_err", float(np.linalg.norm(e[-1])) if len(e) else float("nan")),
    ])


def pair_distances(data):
    """(t, min actual centre distance, min desired centre distance) over the common time base."""
    names = list(data)
    if len(names) < 2:
        return np.array([]), np.array([]), np.array([])
    t0 = max(data[n]["t"][0] for n in names)
    t1 = min(data[n]["t"][-1] for n in names)
    if t1 <= t0:
        return np.array([]), np.array([]), np.array([])
    t = np.arange(t0, t1, 0.05)
    at = {n: np.column_stack([np.interp(t, data[n]["t"], data[n]["act"][:, k]) for k in range(3)]) for n in names}
    rt = {n: np.column_stack([np.interp(t, data[n]["t"], data[n]["ref"][:, k]) for k in range(3)]) for n in names}
    amin = np.full(len(t), np.inf)
    rmin = np.full(len(t), np.inf)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            amin = np.minimum(amin, np.linalg.norm(at[names[i]] - at[names[j]], axis=1))
            rmin = np.minimum(rmin, np.linalg.norm(rt[names[i]] - rt[names[j]], axis=1))
    return t, amin, rmin


def evaluate(data):
    per = OrderedDict((n, drone_metrics(d)) for n, d in data.items())
    t, amin, rmin = pair_distances(data)
    swarm = {"min_pair_actual": float(np.min(amin)) if amin.size else float("nan"),
             "min_pair_desired": float(np.min(rmin)) if rmin.size else float("nan")}
    return per, swarm


# ---- report ----------------------------------------------------------------------------------
def report(per, swarm, d_safe=0.35, d_stop=0.28):
    f = lambda v: "   -  " if v != v else "%6.3f" % v   # noqa: E731
    lines = ["Desired vs actual trajectory (actual = Gazebo ground truth). Errors in metres.", "",
             "%-8s %5s %5s | %6s %6s %6s | %6s %6s | %6s %6s | %6s %6s | %6s | %5s | %6s" % (
                 "drone", "time", "moves", "3D rms", "p95", "max", "xy rms", "max", "z rms", "max",
                 "path95", "max", "drift", "lag", "final")]
    lines.append("-" * len(lines[-1]))
    for n, m in per.items():
        lines.append("%-8s %5.0f %5d | %s %s %s | %s %s | %s %s | %s %s | %s | %5s | %s" % (
            n, m["duration_s"], m["moves"], f(m["err_3d"]["rms"]), f(m["err_3d"]["p95"]), f(m["err_3d"]["max"]),
            f(m["err_xy"]["rms"]), f(m["err_xy"]["max"]), f(m["err_z"]["rms"]), f(m["err_z"]["max"]),
            f(m["path_dev"]["p95"]), f(m["path_dev"]["max"]), f(m["hold_drift"]["max"]),
            "  -  " if m["lag_s"] != m["lag_s"] else "%5.2f" % m["lag_s"], f(m["final_err"])))
    allm = list(per.values())
    worst = lambda key, s: max((m[key][s] for m in allm if m[key]["n"]), default=float("nan"))   # noqa: E731
    lines += ["", "Swarm:",
              "  worst tracking error (3D, max)        %s m" % f(worst("err_3d", "max")),
              "  worst error while moving (3D, max)    %s m" % f(worst("err_3d_moving", "max")),
              "  worst cross-track error (max)         %s m" % f(worst("cross", "max")),
              "  worst along-track error (max)         %s m   (lag along the line)" % f(worst("along", "max")),
              "  e_track  = worst path deviation (max) %s m" % f(worst("path_dev", "max")),
              "  e_drift  = worst hold drift (max)     %s m" % f(worst("hold_drift", "max")),
              "  final error (worst)                   %s m" % f(max((m["final_err"] for m in allm), default=float("nan"))),
              "  min centre distance  desired %s m, actual %s m   (d_safe %.2f, freeze below %.2f)" % (
                  f(swarm["min_pair_desired"]), f(swarm["min_pair_actual"]), d_safe, d_stop)]
    a = swarm["min_pair_actual"]
    if a == a:
        lines.append("  -> " + ("OK: actual gap never below d_safe" if a >= d_safe else
                                "below d_safe (gap eaten by tracking error)" if a >= d_stop else
                                "BELOW d_stop: the freeze rule should have fired"))
    return "\n".join(lines)


# ---- plots -----------------------------------------------------------------------------------
def plot(data, out_dir):
    """top_view.png, xyz_vs_time.png, error_vs_time.png, pair_distance.png in out_dir."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    names = list(data)
    colors = plt.cm.tab10(np.linspace(0, 1, 10))
    files = []

    fig, ax = plt.subplots(figsize=(8, 8))
    for k, n in enumerate(names):
        d, c = data[n], colors[k % 10]
        ax.plot(d["ref"][:, 0], d["ref"][:, 1], "--", color=c, lw=1.5, label="%s desired" % n)
        ax.plot(d["act"][:, 0], d["act"][:, 1], "-", color=c, lw=1.0, alpha=0.8, label="%s actual" % n)
        ax.plot(d["act"][0, 0], d["act"][0, 1], "o", color=c)
        ax.plot(d["ref"][-1, 0], d["ref"][-1, 1], "x", color=c, ms=10, mew=2)
        ax.add_patch(plt.Circle(tuple(d["ref"][-1, :2]), 0.10, color=c, fill=False, lw=0.5, ls=":"))
    ax.set_aspect("equal")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("Top view: desired (dashed) vs actual (solid); o start, x slot, dotted = tol_goal")
    ax.legend(fontsize=7, ncol=2, loc="best")
    files.append(os.path.join(out_dir, "top_view.png"))
    fig.savefig(files[-1], dpi=130, bbox_inches="tight")
    plt.close(fig)

    t0 = min(data[n]["t"][0] for n in names)
    fig, axs = plt.subplots(len(names), 3, figsize=(14, 2.2 * len(names)), sharex=True, squeeze=False)
    for k, n in enumerate(names):
        d = data[n]
        t = d["t"] - t0
        for j, lab in enumerate("xyz"):
            a = axs[k][j]
            for s, e in segments(d["state"]):
                a.axvspan(t[s], t[e - 1], color="0.9")
            a.plot(t, d["ref"][:, j], "--", color="C0", lw=1.3, label="desired")
            a.plot(t, d["act"][:, j], "-", color="C3", lw=1.0, label="actual")
            a.set_ylabel("%s %s (m)" % (n, lab))
            a.grid(True, alpha=0.3)
    axs[0][0].legend(fontsize=7)
    for j in range(3):
        axs[-1][j].set_xlabel("time (s)  (grey = moving)")
    fig.tight_layout()
    files.append(os.path.join(out_dir, "xyz_vs_time.png"))
    fig.savefig(files[-1], dpi=110)
    plt.close(fig)

    fig, axs = plt.subplots(len(names), 1, figsize=(10, 1.9 * len(names)), sharex=True, squeeze=False)
    for k, n in enumerate(names):
        d, a = data[n], axs[k][0]
        t = d["t"] - t0
        e = d["act"] - d["ref"]
        for s, en in segments(d["state"]):
            a.axvspan(t[s], t[en - 1], color="0.9")
        a.plot(t, np.linalg.norm(e[:, :2], axis=1), color="C0", lw=1, label="|xy error|")
        a.plot(t, np.abs(e[:, 2]), color="C2", lw=1, label="|z error|")
        a.plot(t, path_deviation(d["act"], d["ref"], segments(d["state"])), color="C3", lw=1, label="path deviation")
        a.set_ylabel("%s (m)" % n)
        a.grid(True, alpha=0.3)
    axs[0][0].legend(fontsize=7, ncol=3)
    axs[-1][0].set_xlabel("time (s)  (grey = moving)")
    fig.tight_layout()
    files.append(os.path.join(out_dir, "error_vs_time.png"))
    fig.savefig(files[-1], dpi=110)
    plt.close(fig)

    t, amin, rmin = pair_distances(data)
    if t.size:
        fig, a = plt.subplots(figsize=(10, 3.5))
        a.plot(t - t0, rmin, "--", color="C0", label="desired")
        a.plot(t - t0, amin, "-", color="C3", label="actual")
        a.axhline(0.35, color="k", lw=0.8, ls=":", label="d_safe 0.35")
        a.axhline(0.28, color="r", lw=0.8, ls=":", label="d_stop 0.28")
        a.set_xlabel("time (s)")
        a.set_ylabel("min centre distance (m)")
        a.grid(True, alpha=0.3)
        a.legend(fontsize=8)
        files.append(os.path.join(out_dir, "pair_distance.png"))
        fig.savefig(files[-1], dpi=110, bbox_inches="tight")
        plt.close(fig)
    return files


def run(run_dir, plots=True):
    """Evaluate run_dir/trajectory.csv; writes report.txt (+ plots). Returns the report text."""
    data = load(os.path.join(run_dir, "trajectory.csv"))
    if not data:
        return "no samples in %s (were the drones airborne under formation control?)" % run_dir
    per, swarm = evaluate(data)
    text = report(per, swarm)
    with open(os.path.join(run_dir, "report.txt"), "w") as f:
        f.write(text + "\n")
    if plots:
        try:
            plot(data, run_dir)
        except ImportError as e:
            text += "\n(no plots: %s)" % e
    return text


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit("usage: python3 -m magis_formation.evaluation <run dir with trajectory.csv>")
    print(run(sys.argv[1]))
