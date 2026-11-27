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


def new_figure(title, size=(19, 9)):
    """3 x 3 time graphs (axes, a 3 x 3 array) plus, on the right, the top view x-y of the same sources (fig.xy_axis)."""
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=size)
    grid = fig.add_gridspec(3, 4, width_ratios=(1, 1, 1, 1.3))
    axes = np.empty((3, 3), dtype=object)
    for r in range(3):
        for c in range(3):
            axes[r, c] = fig.add_subplot(grid[r, c], sharex=axes[0, 0] if (r or c) else None)
            if r < 2:
                plt.setp(axes[r, c].get_xticklabels(), visible=False)
    fig.suptitle(title, fontsize=11)
    lines = {}
    xy = fig.add_subplot(grid[:, 3])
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
    for ax in axes[2]:
        ax.set_xlabel("time [s]", fontsize=8)
    axes[0, 0].legend(fontsize=8, loc="upper right")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    return fig, axes, lines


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
