"""The figure of the evaluation (live window and report): 3 x 3 time graphs (position x y z, velocity x y z, roll pitch yaw) and a top view
x-y, each with three curves (mocap truth, raw detection, EKF). No ROS."""
import numpy as np

# source -> (legend, colour, line style, line width, marker size)
STYLE = {
    "truth": ("mocap (truth)", "#111111", "--", 1.1, 0),
    "raw": ("raw detection", "#e0891b", "-", 0.8, 2.5),
    "ekf": ("EKF", "#1f6fd1", "-", 1.3, 0),
}
ORDER = ("truth", "raw", "ekf")
# the IMU rows: source -> (legend, colour, line style, line width)
STYLE_IMU = {
    "imu": ("IMU (magisros)", "#7b3fb5", "-", 0.9),
    "expect": ("expected from mocap", "#111111", "--", 1.1),
    "fc": ("FC attitude", "#2ca02c", "-", 1.0),
}
GRAVITY = 9.80665                  # = magisros imu.py
TITLES = ["position x [m]", "position y [m]", "position z [m]", "velocity x [m/s]", "velocity y [m/s]", "velocity z [m/s]",
          "roll [deg]", "pitch [deg]", "yaw [deg]"]


def curves(series):
    """Series -> nine (N,) arrays in the order of TITLES (angles in degrees, a NaN where an angle wraps)."""
    n = len(series)
    if n == 0:
        return [np.zeros(0)] * 9
    out = [series.p[:, k] for k in range(3)] + [series.v[:, k] for k in range(3)]
    rpy = np.degrees(series.rpy())
    for k in range(3):
        out.append(rpy[:, k])
    return out


def _with_wrap_gaps(t, y, jump=180.0):
    if len(y) < 2:
        return t, y
    j = np.where(np.abs(np.diff(y)) > jump)[0]
    if len(j) == 0:
        return t, y
    return np.insert(t, j + 1, np.nan), np.insert(y, j + 1, np.nan)


def new_figure(title, size=None, fc=False, table=False):
    """3 x 3 time graphs (axes, a 3 x 3 array) plus, on the right, the top view x-y of the same sources (fig.xy_axis).
    fc=True also draws the flight controller's own roll and pitch in the roll and pitch graphs (update_imu).
    table=True adds a text panel at the bottom (fig.text_axis) for the error table (set_table)."""
    import matplotlib.pyplot as plt
    heights = [1, 1, 1] + ([0.75] if table else [])
    size = size or (19, 9 + 2.0 * bool(table))
    fig = plt.figure(figsize=size)
    grid = fig.add_gridspec(len(heights), 4, width_ratios=(1, 1, 1, 1.3), height_ratios=heights)
    axes = np.empty((3, 3), dtype=object)
    for r in range(3):
        for c in range(3):
            axes[r, c] = fig.add_subplot(grid[r, c], sharex=axes[0, 0] if (r or c) else None)
            if r < 2:
                plt.setp(axes[r, c].get_xticklabels(), visible=False)
    fig.suptitle(title, fontsize=11)
    lines = {}
    xy = fig.add_subplot(grid[0:3, 3])
    xy.set_title("top view: x-y [m] (dot = newest position)", fontsize=9, loc="left")
    xy.set_xlabel("x [m]", fontsize=8)
    xy.set_ylabel("y [m]", fontsize=8)
    xy.grid(True, alpha=0.3)
    xy.tick_params(labelsize=8)
    xy.set_aspect("equal", adjustable="box")
    for src in ORDER:
        label, colour, ls, lw, ms = STYLE[src]
        (ln,) = xy.plot([], [], ls, color=colour, lw=lw, label=label, marker="." if ms else None, ms=ms)
        (now,) = xy.plot([], [], "o", color=colour, ms=7, mec="white", mew=0.8)
        ln.set_zorder({"truth": 5, "ekf": 4, "raw": 3}[src])
        now.set_zorder(6)
        lines[(src, "xy")], lines[(src, "now")] = ln, now
    xy.legend(fontsize=8, loc="upper right")
    fig.xy_axis = xy
    for i, ax in enumerate(axes.ravel()):
        ax.set_title(TITLES[i], fontsize=9, loc="left")
        ax.grid(True, alpha=0.3)
        ax.tick_params(labelsize=8)
        for src in ORDER:
            label, colour, ls, lw, ms = STYLE[src]
            (ln,) = ax.plot([], [], ls, color=colour, lw=lw, label=label if i == 0 else None,
                            marker="." if ms else None, ms=ms)
            ln.set_zorder({"truth": 5, "ekf": 4, "raw": 3}[src])      # the dashed truth on top of the EKF
            lines[(src, i)] = ln
    if fc:      # the FC's own roll / pitch (its yaw is magnetic, with an unknown offset indoors: not drawn)
        for i in (6, 7):
            label, colour, ls, lw = STYLE_IMU["fc"]
            (ln,) = axes.ravel()[i].plot([], [], ls, color=colour, lw=lw, label=label)
            ln.set_zorder(2)
            lines[("fc", i)] = ln
        axes.ravel()[6].legend(fontsize=7, loc="upper right")
    for ax in axes[2]:
        ax.set_xlabel("time [s]", fontsize=8)
    fig.text_axis = None
    if table:
        tx = fig.add_subplot(grid[3, :])
        tx.axis("off")
        fig.text_axis = tx
        fig.table_text = tx.text(0.0, 1.0, "", family="monospace", fontsize=8.5, va="top", ha="left", transform=tx.transAxes)
    axes[0, 0].legend(fontsize=8, loc="upper right")
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    return fig, axes, lines


def new_imu_figure(title, size=(17, 8.5), table=True):
    """The IMU window: the drone's own accelerometer x y z and gyro x y z (magisros, body FLU) with what they should read according to
    the mocap, |a| against g, and the EKF's learned accelerometer bias; a text panel (set_table) at the bottom. -> fig, lines."""
    import matplotlib.pyplot as plt
    heights = [1, 1] + ([0.32] if table else [])
    fig = plt.figure(figsize=size)
    grid = fig.add_gridspec(len(heights), 4, height_ratios=heights)
    fig.suptitle(title, fontsize=11)
    lines, ia, first = {}, {}, None
    for r, (kind, unit) in enumerate((("acc", "m/s^2"), ("gyro", "deg/s"))):
        for c, a in enumerate("xyz"):
            ax = fig.add_subplot(grid[r, c], sharex=first)
            first = first or ax
            ax.set_title("%s %s [%s] (body FLU)" % ("accelerometer" if kind == "acc" else "gyro", a, unit), fontsize=9, loc="left")
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            if r == 0:
                plt.setp(ax.get_xticklabels(), visible=False)
            else:
                ax.set_xlabel("time [s]", fontsize=8)
            for src in ("imu", "expect"):
                label, colour, ls, lw = STYLE_IMU[src]
                (ln,) = ax.plot([], [], ls, color=colour, lw=lw, label=label if c == 0 else None)
                ln.set_zorder(3 if src == "expect" else 2)
                lines[(src, kind, c)] = ln
            if c == 0:
                ax.legend(fontsize=7, loc="upper right")
            ia[(kind, c)] = ax
    ax = fig.add_subplot(grid[0, 3], sharex=first)
    ax.set_title("|accelerometer| [m/s^2]: at rest = g (gray)", fontsize=9, loc="left")
    ax.grid(True, alpha=0.3)
    ax.tick_params(labelsize=8)
    plt.setp(ax.get_xticklabels(), visible=False)
    (lines[("amag", "imu")],) = ax.plot([], [], "-", color=STYLE_IMU["imu"][1], lw=0.9, label="IMU")
    (lines[("amag", "expect")],) = ax.plot([], [], "--", color=STYLE_IMU["expect"][1], lw=1.1, label="mocap")
    ax.axhline(GRAVITY, color="#888888", lw=1.0, ls=":")
    ax.legend(fontsize=7, loc="upper right")
    ia["amag"] = ax
    ax = fig.add_subplot(grid[1, 3], sharex=first)
    ax.set_title("EKF accel bias [m/s^2] (limit imu.accel_bias_limit)", fontsize=9, loc="left")
    ax.grid(True, alpha=0.3)
    ax.tick_params(labelsize=8)
    ax.set_xlabel("time [s]", fontsize=8)
    for c, (a, colour) in enumerate(zip("xyz", ("#d62728", "#2ca02c", "#1f6fd1"))):
        (lines[("abias", c)],) = ax.plot([], [], ".-", color=colour, lw=1.0, ms=3, label=a)
    ax.legend(fontsize=7, loc="upper right", ncol=3)
    ia["abias"] = ax
    fig.imu_axes = ia
    fig.text_axis = None
    if table:
        tx = fig.add_subplot(grid[2, :])
        tx.axis("off")
        fig.text_axis = tx
        fig.table_text = tx.text(0.0, 1.0, "", family="monospace", fontsize=8.5, va="top", ha="left", transform=tx.transAxes)
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    return fig, lines


def set_table(fig, text):
    """The text panel under the graphs (new_figure(table=True))."""
    if getattr(fig, "text_axis", None) is not None:
        fig.table_text.set_text(text)


def update_imu(fig, lines, imu, t0, t_from=None, t_to=None):
    """imu = dict of arrays (all optional): t, acc (N,3) [m/s^2], gyro (N,3) [rad/s]   the magisros IMU
                                            exp_t, exp_acc (N,3)                      expected specific force from the mocap
                                            w_t, w (N,3) [rad/s]                      the mocap body rates
                                            bias_t, accel_bias (N,3)                  the EKF diag"""
    ia = getattr(fig, "imu_axes", None)
    if ia is None or imu is None:
        return

    def seg(t, y):
        t, y = np.asarray(t, float), np.asarray(y, float)
        if len(t) and t_from is not None:
            m = (t >= t_from) & (t <= (t_to if t_to is not None else np.inf))
            t, y = t[m], y[m]
        return t - t0, y

    def put(key, t, y):
        if t is None or y is None or len(t) == 0:
            lines[key].set_data([], [])
        else:
            lines[key].set_data(*seg(t, y))

    acc, gyro, ex, w = imu.get("acc"), imu.get("gyro"), imu.get("exp_acc"), imu.get("w")
    for c in range(3):
        put(("imu", "acc", c), imu.get("t"), None if acc is None else acc[:, c])
        put(("imu", "gyro", c), imu.get("t"), None if gyro is None else np.degrees(gyro[:, c]))
        put(("expect", "acc", c), imu.get("exp_t"), None if ex is None else ex[:, c])
        put(("expect", "gyro", c), imu.get("w_t"), None if w is None else np.degrees(w[:, c]))
    put(("amag", "imu"), imu.get("t"), None if acc is None else np.linalg.norm(acc, axis=1))
    put(("amag", "expect"), imu.get("exp_t"), None if ex is None else np.linalg.norm(ex, axis=1))
    ab = imu.get("accel_bias")
    for c in range(3):
        put(("abias", c), imu.get("bias_t"), None if ab is None else ab[:, c])
    for ax in ia.values():
        ax.relim()
        ax.autoscale_view()
    for c in range(3):                     # the accelerometer graphs: a range of at least 0.6 m/s^2, so a bias is readable
        _min_span(ia[("acc", c)], 0.6)
        _min_span(ia[("gyro", c)], 5.0)
    _min_span(ia["amag"], 0.6)
    _min_span(ia["abias"], 0.2)
    if t_from is not None:                 # the axes share x: one call sets all
        ia["amag"].set_xlim(t_from - t0, (t_to if t_to is not None else t_from + 1) - t0)


def update_fc(lines, fc_t, fc, t0, t_from=None, t_to=None):
    """The FC's own roll and pitch (fc (N,3) [rad], roll pitch yaw) into the roll / pitch graphs of new_figure(fc=True)."""
    for i, c in ((6, 0), (7, 1)):
        ln = lines.get(("fc", i))
        if ln is None:
            continue
        if fc_t is None or len(fc_t) == 0:
            ln.set_data([], [])
            continue
        t, y = np.asarray(fc_t, float), np.degrees(np.asarray(fc, float)[:, c])
        if t_from is not None:
            m = (t >= t_from) & (t <= (t_to if t_to is not None else np.inf))
            t, y = t[m], y[m]
        ln.set_data(t - t0, y)


def _min_span(ax, span):
    lo, hi = ax.get_ylim()
    if hi - lo < span:
        mid = 0.5 * (lo + hi)
        ax.set_ylim(mid - 0.5 * span, mid + 0.5 * span)


def _fmt(v, scale, width=8, prec=1):
    return ("%*.*f" % (width, prec, v * scale)) if np.isfinite(v) else "%*s" % (width, "-")


def table_text(window_s, stats, run_rmse=None, imu=None, ekf=None):
    """The error table under the graphs.
    stats    {source: core.window_stats(...) or None} for "ekf" and "raw" over the last window_s seconds
    run_rmse {source: (pos (3,) m, 3D m, vel (3,) m/s, rpy (3,) deg) or None}: the whole run
    stats=None leaves the error rows out (the IMU window).
    imu      dict of window means: acc (3,), amag, exp_acc (3,), gyro (3,) [rad/s], fc_rp (2,) [rad], truth_rp (2,) [rad]
    ekf      dict: status, accel_bias (3,), gyro_bias (3,) [rad/s], cam_z_bias"""
    scales = [1e3] * 3 + [1e2] * 3 + [np.degrees(1.0)] * 3
    head = "%-24s" % ("last %.0f s: est - mocap" % window_s) + "".join("%8s" % h for h in ("x", "y", "z")) + "  |" + \
        "".join("%8s" % h for h in ("vx", "vy", "vz")) + "  |" + "".join("%8s" % h for h in ("roll", "pitch", "yaw"))
    L = [head + "      units: mm | cm/s | deg"] if stats is not None else []
    for src, name in (("ekf", "EKF"), ("raw", "raw")) if stats is not None else ():
        s = stats.get(src)
        for kind, label in (("mean", "mean (offset)"), ("rmse", "rmse")):
            row = "%-4s %-19s" % (name if kind == "mean" else "", label)
            if s is None or s["n"] == 0:
                L.append(row + "   no samples")
                continue
            vals = [_fmt(s[kind][i], scales[i], 8, 1 if i < 6 else 2) for i in range(9)]
            L.append(row + "".join(vals[:3]) + "  |" + "".join(vals[3:6]) + "  |" + "".join(vals[6:]) + ("    n %d" % s["n"] if kind == "mean" else ""))
    parts = []
    for src, name in (("ekf", "EKF"), ("raw", "raw")):
        r = (run_rmse or {}).get(src)
        if r is not None:
            pos, p3, vel, rpy = r
            parts.append("%s pos %.1f/%.1f/%.1f (3D %.1f) mm  vel %.1f/%.1f/%.1f cm/s  rpy %.2f/%.2f/%.2f deg" % (
                name, 1e3 * pos[0], 1e3 * pos[1], 1e3 * pos[2], 1e3 * p3, 100 * vel[0], 100 * vel[1], 100 * vel[2], rpy[0], rpy[1], rpy[2]))
    if parts:
        L.append("whole run rmse:  " + "    ".join(parts))
    if imu and imu.get("acc") is not None:
        a, ea = np.asarray(imu["acc"]), imu.get("exp_acc")
        L.append("IMU accelerometer, mean of the window (body):  x %+.3f  y %+.3f  z %+.3f m/s^2    |a| %.3f   (g %.3f: %+.3f)" % (
            a[0], a[1], a[2], imu["amag"], GRAVITY, imu["amag"] - GRAVITY))
        if ea is not None:
            d = a - np.asarray(ea)
            L.append("IMU - what the mocap says it should read:      x %+.3f  y %+.3f  z %+.3f m/s^2    (= the accelerometer's own error)" % (
                d[0], d[1], d[2]))
        if imu.get("gyro") is not None:
            gy = np.degrees(imu["gyro"])
            L.append("IMU gyro, mean of the window (at rest = its bias):  x %+.2f  y %+.2f  z %+.2f deg/s" % (gy[0], gy[1], gy[2]))
    if imu and imu.get("fc_rp") is not None and imu.get("truth_rp") is not None:
        d = np.degrees(np.asarray(imu["fc_rp"]) - np.asarray(imu["truth_rp"]))
        L.append("FC attitude - mocap, mean of the window:  roll %+.2f  pitch %+.2f deg" % (d[0], d[1]))
    if ekf:
        line = "EKF %s:" % ekf.get("status", "?")
        if ekf.get("accel_bias") is not None:
            line += "   learned accel bias %+.3f %+.3f %+.3f m/s^2" % tuple(ekf["accel_bias"])
        if ekf.get("gyro_bias") is not None:
            line += "   gyro bias %+.2f %+.2f %+.2f deg/s" % tuple(np.degrees(ekf["gyro_bias"]))
        if ekf.get("cam_z_bias") is not None and np.isfinite(ekf["cam_z_bias"]):
            line += "   camera z bias %+.1f mm" % (1e3 * ekf["cam_z_bias"])
        L.append(line)
    return "\n".join(L)


def update(fig, axes, lines, data, t0, t_from=None, t_to=None):
    """data = {source: Series}. Sets every line, then rescales the axes to what is shown."""
    for src in ORDER:
        s = data.get(src)
        if s is None or len(s) == 0:
            for i in range(9):
                lines[(src, i)].set_data([], [])
            continue
        if t_from is not None:
            s = s.clip(t_from, t_to if t_to is not None else np.inf)
        cs = curves(s)
        for i in range(9):
            t, y = s.t - t0, cs[i]
            if i >= 6:
                t, y = _with_wrap_gaps(t, y)
            lines[(src, i)].set_data(t, y)
    for i, ax in enumerate(axes.ravel()):
        ax.relim()
        ax.autoscale_view()
        if i >= 3:
            _fit_to_reference(ax, [data.get(src) for src in ("truth", "ekf")], i, t_from, t_to)
        if t_from is not None:
            ax.set_xlim(t_from - t0, (t_to if t_to is not None else t_from + 1) - t0)
    _update_top_view(fig, lines, data, t_from, t_to)


def _update_top_view(fig, lines, data, t_from, t_to, margin=0.15, min_span=0.4):
    """The x-y track of every source in the shown time span, a dot on its newest point. The view follows the mocap + EKF (the noisy
    raw detection does not stretch it), square, at least min_span m wide."""
    xy = getattr(fig, "xy_axis", None)
    if xy is None:
        return
    ref = []
    for src in ORDER:
        s = data.get(src)
        if s is not None and len(s) and t_from is not None:
            s = s.clip(t_from, t_to if t_to is not None else np.inf)
        if s is None or len(s) == 0:
            lines[(src, "xy")].set_data([], [])
            lines[(src, "now")].set_data([], [])
            continue
        x, y = s.p[:, 0], s.p[:, 1]
        lines[(src, "xy")].set_data(x, y)
        lines[(src, "now")].set_data([x[-1]], [y[-1]])
        if src in ("truth", "ekf"):
            ref.append(s.p[:, :2])
    if not ref:
        for src in ("raw",):                     # only the raw detection arrives: follow it
            s = data.get(src)
            if s is not None and len(s):
                ref.append(s.p[:, :2])
    if not ref:
        return
    pts = np.concatenate(ref)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) == 0:
        return
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    mid = 0.5 * (lo + hi)
    half = 0.5 * max(float(np.max(hi - lo)) * (1 + 2 * margin), min_span)
    xy.set_xlim(mid[0] - half, mid[0] + half)
    xy.set_ylim(mid[1] - half, mid[1] + half)


def _fit_to_reference(ax, series, i, t_from, t_to, spread=2.5, min_span=(0.1, 1.0)):
    """Velocity and angle graphs: the raw detection is much noisier than the EKF and the mocap and would flatten them, so the y range
    follows the mocap + EKF values (plus a margin of `spread` times their span); the raw points that are further out leave the graph."""
    vals = []
    for s in series:
        if s is None or len(s) == 0:
            continue
        if t_from is not None:
            s = s.clip(t_from, t_to if t_to is not None else np.inf)
        if len(s):
            y = curves(s)[i]
            vals.append(y[np.isfinite(y)])
    vals = np.concatenate(vals) if vals else np.zeros(0)
    if len(vals) < 5:
        return
    lo, hi = np.percentile(vals, 1), np.percentile(vals, 99)
    span = max(hi - lo, min_span[0] if i < 6 else min_span[1])
    mid = 0.5 * (lo + hi)
    ax.set_ylim(mid - 0.5 * span * (1 + spread), mid + 0.5 * span * (1 + spread))
