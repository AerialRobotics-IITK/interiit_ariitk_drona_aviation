"""The 3 x 3 figure of the evaluation (live window and report): position x y z, velocity x y z, roll pitch yaw, each with three curves
(mocap truth, raw detection, EKF). No ROS."""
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


def new_figure(title, size=(15, 9)):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 3, figsize=size, sharex=True)
    fig.suptitle(title, fontsize=11)
    lines = {}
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
