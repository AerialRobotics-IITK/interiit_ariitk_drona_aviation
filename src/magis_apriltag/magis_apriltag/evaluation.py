"""Evaluation of the camera odometry against Gazebo's ground truth: metrics and graphs. No ROS in here (numpy, and
matplotlib only when plotting), so it runs on recorded data anywhere:  ros2 run magis_apriltag eval_report <run dir>

A run directory (written by eval_record / eval_run) holds
  truth.csv   Gazebo ground truth, /droneK/gz/odom   (the p3d plugin: the exact pose of the drone body)
  est.csv     the estimate under test, /droneK/odom  (camera -> AprilTag detector (Isaac ROS) -> tag_bridge -> magis_mocap)
  meta.json   how it was recorded (camera height / position, detector, tag size, ...)
both with the columns  drone,t,x,y,z,yaw,vx,vy,vz  (t = ROS time of the message header, sim time in Gazebo; metres, radians,
world frame, the pose of the drone's base_link).

The estimate is compared at ITS OWN time stamps: the truth is linearly interpolated there (yaw unwrapped), so the
different rates (camera ~30 Hz, truth 100 Hz) do not matter. error = estimate - truth.

Outputs of report(): summary.json, summary.md, and
  trajectories.png  top view, truth and estimate        timeseries.png   x y z yaw against time
  error_time.png    error against time                  error_dist.png   histogram and cumulative distribution
  error_range.png   error against the distance from the camera axis and against the altitude (where the error grows)
  lag.png           error against a time shift of the truth: is the estimate late?
"""
import csv
import json
import math
import os

import numpy as np

COLUMNS = ["drone", "t", "x", "y", "z", "yaw", "vx", "vy", "vz"]


# ------------------------------------------------------------------------------------------------------ data
def write_csv(path, rows):
    """rows: iterable of (drone, t, x, y, z, yaw, vx, vy, vz)."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        for r in rows:
            w.writerow([r[0]] + ["%.6f" % v for v in r[1:]])


def _read(path):
    out = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            out.setdefault(row["drone"], []).append([float(row[c]) for c in COLUMNS[1:]])
    return {d: {c: np.array(v)[:, i] for i, c in enumerate(COLUMNS[1:])} for d, v in ((d, rows) for d, rows in out.items())}


def load_run(path):
    """-> (data, meta); data[drone] = {"est": {t,x,y,z,yaw,vx,vy,vz arrays}, "truth": {...}}, both sorted by time."""
    est, truth = _read(os.path.join(path, "est.csv")), _read(os.path.join(path, "truth.csv"))
    meta = {}
    mp = os.path.join(path, "meta.json")
    if os.path.isfile(mp):
        with open(mp) as f:
            meta = json.load(f)
    data = {}
    for d in sorted(set(est) & set(truth)):
        pair = {}
        for name, src in (("est", est[d]), ("truth", truth[d])):
            order = np.argsort(src["t"], kind="stable")
            pair[name] = {k: v[order] for k, v in src.items()}
        data[d] = pair
    return data, meta


# ------------------------------------------------------------------------------------------------------ errors
def wrap(a):
    """Angle(s) to (-pi, pi]."""
    with np.errstate(invalid="ignore"):                    # NaN (outside the truth's time range) stays NaN, quietly
        return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def truth_at(truth, t):
    """Truth x, y, z, yaw interpolated at times t (NaN outside the truth's time range)."""
    tt = truth["t"]
    out = {}
    for k in ("x", "y", "z"):
        out[k] = np.interp(t, tt, truth[k], left=np.nan, right=np.nan)
    out["yaw"] = wrap(np.interp(t, tt, np.unwrap(truth["yaw"]), left=np.nan, right=np.nan))
    return out


def errors(est, truth, lag=0.0):
    """Error of the estimate with the truth taken at t + lag (lag < 0: the estimate is LATE, it shows the past).
    Returns arrays t, ex, ey, ez, eyaw, eh (horizontal), e3 (3D) and the truth x, y, z at those times, NaNs removed."""
    t = est["t"]
    g = truth_at(truth, t + lag)
    ex, ey, ez = est["x"] - g["x"], est["y"] - g["y"], est["z"] - g["z"]
    eyaw = wrap(est["yaw"] - g["yaw"])
    ok = np.isfinite(ex) & np.isfinite(ey) & np.isfinite(ez) & np.isfinite(eyaw)
    e = {"t": t[ok], "ex": ex[ok], "ey": ey[ok], "ez": ez[ok], "eyaw": eyaw[ok], "tx": g["x"][ok], "ty": g["y"][ok],
         "tz": g["z"][ok]}
    e["eh"] = np.hypot(e["ex"], e["ey"])
    e["e3"] = np.sqrt(e["ex"] ** 2 + e["ey"] ** 2 + e["ez"] ** 2)
    return e


def stat(a, scale=1.0):
    """bias (mean), std, RMS, 95th percentile and maximum of |a|, times scale. NaN for no data."""
    a = np.asarray(a, dtype=float) * scale
    if a.size == 0:
        return {k: float("nan") for k in ("mean", "std", "rms", "p95", "max")}
    return {"mean": float(a.mean()), "std": float(a.std()), "rms": float(math.sqrt(np.mean(a ** 2))),
            "p95": float(np.percentile(np.abs(a), 95)), "max": float(np.abs(a).max())}


def best_lag(est, truth, span=0.3, step=0.01, min_z=None):
    """Time shift (s) of the truth that minimises the horizontal RMS error. est(t) ~ truth(t + lag): a NEGATIVE lag
    means the estimate lags (is late). min_z: use only samples with the truth above this altitude (flying): a drone
    sitting still cannot show a lag. Returns (lag, rms at that lag, rms at 0, lags, rms curve)."""
    lags = np.arange(-span, span + step / 2, step)
    curve = []
    for lg in lags:
        e = errors(est, truth, lg)
        eh = e["eh"] if min_z is None else e["eh"][e["tz"] > min_z]
        curve.append(math.sqrt(np.mean(eh ** 2)) if eh.size else float("nan"))
    curve = np.array(curve)
    i = int(np.nanargmin(curve)) if np.any(np.isfinite(curve)) else len(lags) // 2
    zero = curve[int(np.argmin(np.abs(lags)))]
    return float(lags[i]), float(curve[i]), float(zero), lags, curve


def availability(t, max_gap_ok=0.2):
    """Rate (Hz), longest gap (s) and the fraction of the time with a gap above max_gap_ok (the camera did not see the tag)."""
    if t.size < 2:
        return {"n": int(t.size), "rate_hz": 0.0, "max_gap_s": float("nan"), "lost_fraction": float("nan")}
    dt = np.diff(t)
    span = float(t[-1] - t[0])
    return {"n": int(t.size), "rate_hz": float((t.size - 1) / span) if span > 0 else 0.0, "max_gap_s": float(dt.max()),
            "lost_fraction": float(dt[dt > max_gap_ok].sum() / span) if span > 0 else float("nan")}


# ------------------------------------------------------------------------------------------------------ summary
def _block(e):
    return {"n": int(e["t"].size), "x_mm": stat(e["ex"], 1e3), "y_mm": stat(e["ey"], 1e3), "z_mm": stat(e["ez"], 1e3),
            "horizontal_mm": stat(e["eh"], 1e3), "3d_mm": stat(e["e3"], 1e3), "yaw_deg": stat(np.degrees(e["eyaw"]))}


def _subset(e, mask):
    return {k: v[mask] for k, v in e.items()}


def summarize(data, meta, airborne_z=0.5):
    """Per drone and over all drones: availability, error statistics (all samples, and only while the truth is above
    airborne_z metres: flying, not on the ground), best time shift."""
    cam = np.array(meta.get("camera_xyz", [0.0, 0.0, 4.0]), dtype=float)
    out = {"meta": meta, "airborne_z_m": airborne_z, "drones": {}}
    pooled, pooled_air = [], []
    for d, pair in data.items():
        e = errors(pair["est"], pair["truth"])
        air = _subset(e, e["tz"] > airborne_z)
        lag, rms_best, rms0, _, _ = best_lag(pair["est"], pair["truth"], min_z=airborne_z)
        rad = np.hypot(e["tx"] - cam[0], e["ty"] - cam[1])
        out["drones"][d] = {"availability": availability(pair["est"]["t"]), "all": _block(e), "airborne": _block(air),
                            "best_lag_s": lag, "rms_h_at_best_lag_mm": rms_best * 1e3, "rms_h_at_zero_lag_mm": rms0 * 1e3,
                            "max_radial_offset_m": float(rad.max()) if rad.size else float("nan")}
        pooled.append(e)
        pooled_air.append(air)
    if pooled:
        cat = lambda lst: {k: np.concatenate([x[k] for x in lst]) for k in lst[0]}   # noqa: E731
        out["overall"] = {"all": _block(cat(pooled)), "airborne": _block(cat(pooled_air))}
    return out


# Acceptance limits for `make check` (flying samples, simulation: an ideal camera, so these are generous but real: a broken
# pipeline, a wrong frame or a lost tag fails them). Horizontal / z RMS in mm, yaw RMS in degrees, rate in Hz, gap in s.
ACCEPT = {"horizontal_rms_mm": 30.0, "z_rms_mm": 80.0, "yaw_rms_deg": 3.0, "rate_hz": 15.0, "max_gap_s": 0.6,
          "horizontal_max_mm": 100.0, "min_flying_samples": 100}


def check(summary, limits=None):
    """Judge a summary against ACCEPT: [(drone, what, value, limit, ok)]. Flying samples only."""
    lim = dict(ACCEPT, **(limits or {}))
    rows = []
    for d, r in summary["drones"].items():
        b, av = r["airborne"], r["availability"]
        n = b["n"]
        rows.append((d, "flying samples", float(n), lim["min_flying_samples"], n >= lim["min_flying_samples"], ">="))
        if n == 0:
            continue
        for what, v, key in (("horizontal RMS [mm]", b["horizontal_mm"]["rms"], "horizontal_rms_mm"), ("horizontal max [mm]", b["horizontal_mm"]["max"], "horizontal_max_mm"),
                             ("z RMS [mm]", b["z_mm"]["rms"], "z_rms_mm"), ("yaw RMS [deg]", b["yaw_deg"]["rms"], "yaw_rms_deg"),
                             ("max gap [s]", av["max_gap_s"], "max_gap_s")):
            rows.append((d, what, v, lim[key], bool(v == v and v <= lim[key]), "<="))
        rows.append((d, "estimate rate [Hz]", av["rate_hz"], lim["rate_hz"], av["rate_hz"] >= lim["rate_hz"], ">="))
    return rows


def check_markdown(rows):
    out = ["| drone | check | measured | limit | result |", "|---|---|---|---|---|"]
    for d, what, v, lim, ok, op in rows:
        out.append("| %s | %s | %s | %s %s | %s |" % (d, what, _fmt(v, 2 if abs(v) < 10 else 1), op, _fmt(lim, 2 if abs(lim) < 10 else 1), "PASS" if ok else "**FAIL**"))
    return "\n".join(out) + "\n"


def _fmt(v, nd=1):
    return "n/a" if v is None or (isinstance(v, float) and not math.isfinite(v)) else ("%.*f" % (nd, v))


def markdown(summary):
    m = summary["meta"]
    lines = ["# Camera odometry vs Gazebo ground truth", ""]
    if m:
        lines += ["Run: " + ", ".join("%s = %s" % (k, v) for k, v in m.items() if k not in ("camera_xyz",)) + "; camera at %s" % m.get("camera_xyz"), ""]
    lines += ["error = estimate - truth, in millimetres (yaw in degrees). *Airborne* = truth altitude above %.2f m. A flat tag seen "
              "from far away has its worst error in z; height comes from the apparent size of the tag." % summary["airborne_z_m"], ""]
    for scope, title in (("airborne", "Flying"), ("all", "All samples (includes drones on the ground, the worst case)")):
        lines += ["## %s" % title, "", "| drone | n | rate Hz | max gap s | x RMS | y RMS | z RMS | horiz RMS | horiz p95 | horiz max | z bias | yaw RMS deg | best lag ms |",
                  "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        rows = list(summary["drones"].items()) + ([("**all**", None)] if "overall" in summary else [])
        for d, r in rows:
            b = summary["overall"][scope] if r is None else r[scope]
            av = ("", "") if r is None else (_fmt(r["availability"]["rate_hz"]), _fmt(r["availability"]["max_gap_s"], 2))
            lag = "" if r is None else _fmt(r["best_lag_s"] * 1e3, 0)
            lines.append("| %s | %d | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |" % (
                d, b["n"], av[0], av[1], _fmt(b["x_mm"]["rms"]), _fmt(b["y_mm"]["rms"]), _fmt(b["z_mm"]["rms"]),
                _fmt(b["horizontal_mm"]["rms"]), _fmt(b["horizontal_mm"]["p95"]), _fmt(b["horizontal_mm"]["max"]),
                _fmt(b["z_mm"]["mean"]), _fmt(b["yaw_deg"]["rms"], 2), lag))
        lines.append("")
    lines += ["`best lag` (flying samples only): the time shift of the truth that fits the estimate best; negative = the estimate is late (shows the past)."]
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------------------------------------------ plots
def _plt():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def _colors(n):
    base = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#17becf", "#8c564b", "#e377c2", "#7f7f7f", "#bcbd22"]
    return [base[i % len(base)] for i in range(n)]


def plot_trajectories(data, meta, path):
    plt = _plt()
    fig, ax = plt.subplots(figsize=(7, 7))
    for (d, p), c in zip(data.items(), _colors(len(data))):
        ax.plot(p["truth"]["x"], p["truth"]["y"], "-", color=c, lw=2, alpha=0.45, label="%s truth (Gazebo)" % d)
        ax.plot(p["est"]["x"], p["est"]["y"], ".", color=c, ms=2.5, label="%s camera" % d)
    cam = meta.get("camera_xyz")
    if cam:
        ax.plot([cam[0]], [cam[1]], "k+", ms=14, mew=2, label="camera axis (z = %.1f m)" % cam[2])
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_title("Top view: ground truth vs camera odometry")
    ax.legend(fontsize=7, loc="best")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_timeseries(data, path):
    plt = _plt()
    names = [("x", "x [m]"), ("y", "y [m]"), ("z", "z [m]"), ("yaw", "yaw [rad]")]
    fig, axes = plt.subplots(len(names), 1, figsize=(10, 9), sharex=True)
    for (d, p), c in zip(data.items(), _colors(len(data))):
        for ax, (k, lab) in zip(axes, names):
            ax.plot(p["truth"]["t"], p["truth"][k], "-", color=c, lw=2, alpha=0.45, label="%s truth" % d if k == "x" else None)
            ax.plot(p["est"]["t"], p["est"][k], ".", color=c, ms=2, label="%s camera" % d if k == "x" else None)
            ax.set_ylabel(lab)
            ax.grid(alpha=0.3)
    axes[-1].set_xlabel("time [s]")
    axes[0].legend(fontsize=7, ncol=2)
    axes[0].set_title("Ground truth (line) and camera estimate (dots)")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_position(data, path, title="AprilTag camera vs Gazebo ground truth"):
    """x, y, z over time (Gazebo line, camera dots) and the 3D position error below: one picture of how far off the camera is."""
    plt = _plt()
    fig, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True, gridspec_kw={"height_ratios": [2, 2, 2, 1.6]})
    for (d, p), c in zip(data.items(), _colors(len(data))):
        for ax, (k, lab) in zip(axes[:3], (("x", "x [m]"), ("y", "y [m]"), ("z", "z [m]"))):
            ax.plot(p["truth"]["t"], p["truth"][k], "-", color="k", lw=2, alpha=0.35, label="Gazebo truth" if d == next(iter(data)) else None)
            ax.plot(p["est"]["t"], p["est"][k], ".", color=c, ms=2.5, label="AprilTag camera (%s)" % d)
            ax.set_ylabel(lab)
            ax.grid(alpha=0.3)
        e = errors(p["est"], p["truth"])
        axes[3].plot(e["t"], 1e3 * np.sqrt(e["ex"] ** 2 + e["ey"] ** 2 + e["ez"] ** 2), "-", color=c, lw=0.9, label="%s 3D error" % d)
        axes[3].plot(e["t"], 1e3 * np.hypot(e["ex"], e["ey"]), "--", color=c, lw=0.9, alpha=0.5, label="%s horizontal error" % d)
    axes[3].set_ylabel("position error [mm]")
    axes[3].set_xlabel("time [s]")
    axes[3].set_ylim(bottom=0)
    axes[3].grid(alpha=0.3)
    axes[0].legend(fontsize=7, ncol=2, loc="upper right")
    axes[3].legend(fontsize=7, ncol=2, loc="upper right")
    axes[0].set_title(title)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_error_time(data, path):
    plt = _plt()
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    for (d, p), c in zip(data.items(), _colors(len(data))):
        e = errors(p["est"], p["truth"])
        for ax, (k, s, lab) in zip(axes, (("ex", 1e3, "x error [mm]"), ("ey", 1e3, "y error [mm]"), ("ez", 1e3, "z error [mm]"),
                                          ("eyaw", 180 / np.pi, "yaw error [deg]"))):
            ax.plot(e["t"], e[k] * s, "-", color=c, lw=0.8, label=d if k == "ex" else None)
            ax.set_ylabel(lab)
            ax.axhline(0, color="k", lw=0.5)
            ax.grid(alpha=0.3)
    axes[-1].set_xlabel("time [s]")
    axes[0].legend(fontsize=7, ncol=3)
    axes[0].set_title("Error = camera estimate - ground truth")
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_error_dist(data, path, min_z=None):
    plt = _plt()
    fig, axes = plt.subplots(1, 3, figsize=(14, 4.2))
    for (d, p), c in zip(data.items(), _colors(len(data))):
        e = errors(p["est"], p["truth"])
        if min_z is not None:                              # flying only: a drone sitting still repeats one error hundreds of times
            e = _subset(e, e["tz"] > min_z)
        if not e["t"].size:
            continue
        axes[0].hist(e["eh"] * 1e3, bins=40, alpha=0.5, color=c, label=d)
        for ax, v in ((axes[1], e["eh"] * 1e3), (axes[2], np.abs(e["ez"]) * 1e3)):
            s = np.sort(v)
            ax.plot(s, np.arange(1, s.size + 1) / s.size, color=c, label=d)
    axes[0].set_xlabel("horizontal error [mm]")
    axes[0].set_ylabel("samples")
    axes[0].set_title("Horizontal error%s" % ("" if min_z is None else " (flying, z > %.2f m)" % min_z))
    axes[1].set_xlabel("horizontal error [mm]")
    axes[1].set_title("Cumulative distribution (horizontal)")
    axes[2].set_xlabel("|z error| [mm]")
    axes[2].set_title("Cumulative distribution (z)")
    for ax in axes[1:]:
        ax.set_ylabel("fraction of samples below")
        ax.axhline(0.95, color="k", ls=":", lw=0.8)
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def _binned(x, y, bins):
    idx = np.digitize(x, bins)
    xs, ys = [], []
    for i in range(1, len(bins)):
        m = idx == i
        if m.sum() >= 5:
            xs.append(x[m].mean())
            ys.append(math.sqrt(np.mean(y[m] ** 2)))
    return xs, ys


def plot_error_range(data, meta, path):
    plt = _plt()
    cam = np.array(meta.get("camera_xyz", [0.0, 0.0, 4.0]), dtype=float)
    fig, axes = plt.subplots(2, 2, figsize=(11, 8))
    for (d, p), c in zip(data.items(), _colors(len(data))):
        e = errors(p["est"], p["truth"])
        if not e["t"].size:
            continue
        rad = np.hypot(e["tx"] - cam[0], e["ty"] - cam[1])
        for col, (x, xlab, bins) in enumerate(((rad, "distance from the camera axis [m]", np.linspace(0, max(rad.max(), 0.1), 9)),
                                               (e["tz"], "drone altitude [m]", np.linspace(e["tz"].min(), max(e["tz"].max(), e["tz"].min() + 0.1), 9)))):
            for row, (y, ylab) in enumerate(((e["eh"] * 1e3, "horizontal error [mm]"), (e["ez"] * 1e3, "z error [mm]"))):
                ax = axes[row][col]
                ax.plot(x, y, ".", color=c, ms=2, alpha=0.25)
                bx, by = _binned(x, y, bins)
                ax.plot(bx, by, "-o", color=c, lw=2, ms=4, label="%s RMS per bin" % d)
                ax.set_xlabel(xlab)
                ax.set_ylabel(ylab)
                ax.grid(alpha=0.3)
    axes[0][0].legend(fontsize=7)
    fig.suptitle("Where the error grows (camera at z = %.1f m)" % cam[2])
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def plot_lag(data, path, min_z=None):
    plt = _plt()
    fig, ax = plt.subplots(figsize=(7, 4.2))
    for (d, p), c in zip(data.items(), _colors(len(data))):
        lag, rms, rms0, lags, curve = best_lag(p["est"], p["truth"], min_z=min_z)
        ax.plot(lags * 1e3, curve * 1e3, color=c, label="%s (best %+.0f ms)" % (d, lag * 1e3))
        ax.plot([lag * 1e3], [rms * 1e3], "o", color=c)
    ax.axvline(0, color="k", lw=0.6)
    ax.set_xlabel("time shift of the truth [ms]   (negative: the estimate is late)")
    ax.set_ylabel("horizontal RMS error [mm]")
    ax.set_title("Is the camera estimate late?%s" % ("" if min_z is None else " (flying only)"))
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def report(run_dir, out_dir=None, airborne_z=0.5, plots=True):
    """Analyse a recorded run: summary.json, summary.md and the graphs. Returns the summary dict."""
    out_dir = out_dir or run_dir
    os.makedirs(out_dir, exist_ok=True)
    data, meta = load_run(run_dir)
    if not data:
        raise SystemExit("no drone with both est.csv and truth.csv data in %s" % run_dir)
    summary = summarize(data, meta, airborne_z)
    with open(os.path.join(out_dir, "summary.json"), "w") as f:
        json.dump(summary, f, indent=2, default=lambda o: None)
    with open(os.path.join(out_dir, "summary.md"), "w") as f:
        f.write(markdown(summary))
    if plots:
        plot_trajectories(data, meta, os.path.join(out_dir, "trajectories.png"))
        plot_timeseries(data, os.path.join(out_dir, "timeseries.png"))
        plot_position(data, os.path.join(out_dir, "position.png"))
        plot_error_time(data, os.path.join(out_dir, "error_time.png"))
        plot_error_dist(data, os.path.join(out_dir, "error_dist.png"), airborne_z)
        plot_error_range(data, meta, os.path.join(out_dir, "error_range.png"))
        plot_lag(data, os.path.join(out_dir, "lag.png"), airborne_z)
    return summary


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", help="folder with est.csv, truth.csv, meta.json")
    ap.add_argument("-o", "--out", help="where to write the report (default: the run folder)")
    ap.add_argument("--airborne-z", type=float, default=0.5, help="truth altitude above which a drone counts as flying, m")
    ap.add_argument("--no-plots", action="store_true")
    a = ap.parse_args(argv)
    s = report(a.run_dir, a.out, a.airborne_z, not a.no_plots)
    print(markdown(s))
    print("report in %s" % (a.out or a.run_dir))


if __name__ == "__main__":
    main()
