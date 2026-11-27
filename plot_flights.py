#!/usr/bin/env python3
"""Plot EVERY column of the flight logs (flight_logs/<run>/drone<K>.csv) into PNG figures, inside the run folder.

  python3 plot_flights.py                      every run in flight_logs/ that has no (or old) figures
  python3 plot_flights.py flight_logs/20261126_213458        one run (a folder), or a drone<K>.csv file
  python3 plot_flights.py --force              redo all figures
  python3 plot_flights.py --since 1795728800   only runs newer than that unix time (used by the controller, see below)

Run it from the repo root. In Docker: make run CMD="python3 plot_flights.py".  `make controller` / ./swarm_controller.sh run it by itself
for the run that session wrote, as soon as the controller stops (Ctrl-C / ./swarm_up.sh stop): the figures are in the run folder.

Figures per drone K (the shaded background of the time plots = drone_state):
  drone<K>_overview.png   EVERY numeric column of the CSV, one small plot each (the quick look)
  drone<K>_position.png   x y z  against the desired x_d y_d z_d
  drone<K>_velocity.png   vx vy vz  against vx_d vy_d vz_d
  drone<K>_attitude.png   roll pitch yaw (as logged) and yaw_d
  drone<K>_commands.png   cmd_roll_deg, cmd_pitch_deg, cmd_yaw_deg, cmd_yaw_rate_deg_s sent to the drone
  drone<K>_error.png      desired - actual: position, velocity, and the norms
  drone<K>_xy.png         top view: path, desired path, start / end, the arena (geofence) from config/mission.yaml
and, with more than one drone, swarm_xy.png (all paths) and swarm_z.png (all heights).
"""
import argparse
import csv
import glob
import os
import sys
import time

import matplotlib

matplotlib.use("Agg")                       # no display needed (Docker, ssh)
import matplotlib.pyplot as plt             # noqa: E402
import numpy as np                          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_DIR = os.path.join(HERE, "flight_logs")
MISSION = os.path.join(HERE, "src", "magis_swarm_control", "config", "mission.yaml")
TEXT_COLS = ("swarm_state", "drone_state")
DPI = 100
STATE_COLORS = ["#4c78a8", "#f58518", "#54a24b", "#e45756", "#72b7b2", "#b279a2", "#ff9da6", "#9d755d", "#bab0ac"]
GROUPS = {"position": ("x", "y", "z"), "velocity": ("vx", "vy", "vz")}


def arena():
    """(xmin, ymin, zmin), (xmax, ymax, zmax) of the geofence in mission.yaml; the 3 x 3 m room if unreadable."""
    lo, hi = [-1.3, -1.3, 0.3], [1.3, 1.3, 2.5]
    try:
        import yaml
        with open(MISSION) as f:
            swarm = yaml.safe_load(f)["swarm_control_node"]["ros__parameters"]["swarm"]
        lo, hi = list(swarm["arena_min"]), list(swarm["arena_max"])
    except Exception:
        pass
    return lo, hi


def load(path):
    """-> dict column -> numpy array (text columns: array of str). Rows that cannot be read are skipped."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        return None
    data = {}
    for col in rows[0].keys():
        if col in TEXT_COLS:
            data[col] = np.array([r[col] for r in rows])
        else:
            vals = []
            for r in rows:
                try:
                    vals.append(float(r[col]))
                except (TypeError, ValueError):
                    vals.append(np.nan)
            data[col] = np.array(vals)
    return data


def state_spans(t, states):
    """[(t0, t1, state)] runs of equal drone_state."""
    spans, start = [], 0
    for i in range(1, len(states) + 1):
        if i == len(states) or states[i] != states[start]:
            spans.append((t[start], t[min(i, len(t) - 1)], states[start]))
            start = i
    return spans


def shade(ax, spans, colors):
    for t0, t1, s in spans:
        ax.axvspan(t0, t1, color=colors[s], alpha=0.12, lw=0)


def legend_states(fig, colors):
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color=c, alpha=0.4, label=s) for s, c in colors.items()], loc="lower center",
               ncol=min(len(colors), 6), fontsize=8, frameon=False)


def save(fig, path):
    fig.savefig(path, dpi=DPI)
    plt.close(fig)
    return path


def timeplot(d, title, panels, out, spans, colors):
    """panels: [(ylabel, [(column, label, style)])]"""
    t = d["t"]
    fig, axes = plt.subplots(len(panels), 1, figsize=(11, 2.4 * len(panels) + 0.8), sharex=True, squeeze=False)
    for ax, (ylabel, series) in zip(axes[:, 0], panels):
        shade(ax, spans, colors)
        for col, label, style in series:
            if col in d:
                ax.plot(t, d[col], style, lw=1.2, label=label)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, ncol=len(series))
    axes[-1, 0].set_xlabel("t [s]")
    fig.suptitle(title)
    fig.tight_layout(rect=(0, 0.05, 1, 0.97))
    legend_states(fig, colors)
    return save(fig, out)


def plot_drone(d, k, folder, run):
    made = []
    t = d["t"]
    states = d["drone_state"] if "drone_state" in d else np.array(["?"] * len(t))
    colors = {s: STATE_COLORS[i % len(STATE_COLORS)] for i, s in enumerate(dict.fromkeys(states))}
    spans = state_spans(t, list(states))
    name = "drone%d" % k
    head = "%s  %s  (%d rows, %.1f s)" % (run, name, len(t), t[-1] - t[0])

    # position / velocity: actual against desired
    for kind, cols in GROUPS.items():
        panels = [(c + (" [m]" if kind == "position" else " [m/s]"),
                   [(c, c, "C0-"), (c + "_d", c + "_d (desired)", "C1--")]) for c in cols]
        made.append(timeplot(d, "%s: %s" % (head, kind), panels, os.path.join(folder, "%s_%s.png" % (name, kind)), spans, colors))

    # attitude
    panels = [("roll (as logged)", [("roll", "roll", "C0-")]), ("pitch (as logged)", [("pitch", "pitch", "C0-")]),
              ("yaw (as logged)", [("yaw", "yaw", "C0-"), ("yaw_d", "yaw_d (desired)", "C1--")])]
    made.append(timeplot(d, "%s: attitude" % head, panels, os.path.join(folder, "%s_attitude.png" % name), spans, colors))

    # commands sent to the drone
    panels = [("cmd_roll_deg [deg]", [("cmd_roll_deg", "cmd roll", "C3-")]), ("cmd_pitch_deg [deg]", [("cmd_pitch_deg", "cmd pitch", "C3-")]),
              ("cmd_yaw_deg [deg]", [("cmd_yaw_deg", "cmd yaw", "C3-")]), ("cmd_yaw_rate [deg/s]", [("cmd_yaw_rate_deg_s", "cmd yaw rate", "C3-")])]
    made.append(timeplot(d, "%s: commands to the drone" % head, panels, os.path.join(folder, "%s_commands.png" % name), spans, colors))

    # error = desired - actual (the sign of the flight log README)
    e = dict(t=t)
    for c in ("x", "y", "z", "vx", "vy", "vz"):
        e["e" + c] = d[c + "_d"] - d[c]
    e["pos_norm"] = np.sqrt(e["ex"] ** 2 + e["ey"] ** 2 + e["ez"] ** 2)
    e["vel_norm"] = np.sqrt(e["evx"] ** 2 + e["evy"] ** 2 + e["evz"] ** 2)
    panels = [("position error [m]", [("ex", "x_d - x", "C0-"), ("ey", "y_d - y", "C1-"), ("ez", "z_d - z", "C2-"), ("pos_norm", "norm", "k:")]),
              ("velocity error [m/s]", [("evx", "vx_d - vx", "C0-"), ("evy", "vy_d - vy", "C1-"), ("evz", "vz_d - vz", "C2-"), ("vel_norm", "norm", "k:")])]
    made.append(timeplot(e, "%s: error (desired - actual)" % head, panels, os.path.join(folder, "%s_error.png" % name), spans, colors))

    # top view
    lo, hi = arena()
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    ax.add_patch(plt.Rectangle((lo[0], lo[1]), hi[0] - lo[0], hi[1] - lo[1], fill=False, ec="r", ls="--", label="geofence"))
    ax.plot(d["x_d"], d["y_d"], "C1--", lw=1, label="desired")
    sc = ax.scatter(d["x"], d["y"], c=t, s=6, cmap="viridis", label="actual (colour = t)")
    ax.plot(d["x"][0], d["y"][0], "go", ms=9, label="start")
    ax.plot(d["x"][-1], d["y"][-1], "rs", ms=9, label="end")
    fig.colorbar(sc, ax=ax, label="t [s]", shrink=0.8)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper right")
    ax.set_title("%s: top view" % head, fontsize=9)
    fig.tight_layout()
    made.append(save(fig, os.path.join(folder, "%s_xy.png" % name)))

    # overview: EVERY numeric column
    cols = [c for c in d if c not in TEXT_COLS and c != "t"]
    n = len(cols)
    ncol = 4
    nrow = (n + ncol - 1) // ncol
    fig, axes = plt.subplots(nrow, ncol, figsize=(4.2 * ncol, 2.2 * nrow + 0.8), sharex=True, squeeze=False)
    for ax, c in zip(axes.flat, cols):
        shade(ax, spans, colors)
        ax.plot(t, d[c], lw=1)
        ax.set_title(c, fontsize=9)
        ax.grid(alpha=0.3)
    for ax in list(axes.flat)[n:]:
        ax.axis("off")
    for ax in axes[-1]:
        ax.set_xlabel("t [s]")
    fig.suptitle("%s: every column" % head)
    fig.tight_layout(rect=(0, 0.04, 1, 0.97))
    legend_states(fig, colors)
    made.append(save(fig, os.path.join(folder, "%s_overview.png" % name)))
    return made


def plot_swarm(drones, folder, run):
    made = []
    lo, hi = arena()
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    ax.add_patch(plt.Rectangle((lo[0], lo[1]), hi[0] - lo[0], hi[1] - lo[1], fill=False, ec="r", ls="--"))
    for i, (k, d) in enumerate(sorted(drones.items())):
        ax.plot(d["x"], d["y"], "-", color="C%d" % i, label="drone%d" % k)
        ax.plot(d["x"][0], d["y"][0], "o", color="C%d" % i)
        ax.plot(d["x"][-1], d["y"][-1], "s", color="C%d" % i)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right")
    ax.set_title("%s: all drones, top view (o start, s end)" % run, fontsize=9)
    fig.tight_layout()
    made.append(save(fig, os.path.join(folder, "swarm_xy.png")))
    fig, ax = plt.subplots(figsize=(11, 4))
    for i, (k, d) in enumerate(sorted(drones.items())):
        ax.plot(d["t"], d["z"], "-", color="C%d" % i, label="drone%d z" % k)
        ax.plot(d["t"], d["z_d"], "--", color="C%d" % i, alpha=0.6)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("z [m] (dashed: desired)")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper right")
    ax.set_title("%s: heights" % run, fontsize=9)
    fig.tight_layout()
    made.append(save(fig, os.path.join(folder, "swarm_z.png")))
    return made


def csv_files(folder):
    return sorted(glob.glob(os.path.join(folder, "drone*.csv")))


def drone_number(path):
    digits = "".join(ch for ch in os.path.basename(path) if ch.isdigit())
    return int(digits) if digits else 0


def up_to_date(folder):
    files = csv_files(folder)
    figs = glob.glob(os.path.join(folder, "drone*_overview.png"))
    return bool(files) and len(figs) >= len(files) and min(os.path.getmtime(p) for p in figs) >= max(os.path.getmtime(p) for p in files)


def do_run(folder, quiet):
    run = os.path.basename(os.path.normpath(folder))
    drones, made = {}, []
    for path in csv_files(folder):
        try:
            d = load(path)
        except Exception as exc:
            print("%s: cannot read %s: %s" % (run, os.path.basename(path), exc))
            continue
        if d is None or len(d["t"]) < 2:
            if not quiet:
                print("%s: %s has no data rows, skipped" % (run, os.path.basename(path)))
            continue
        k = drone_number(path)
        drones[k] = d
        made += plot_drone(d, k, folder, run)
    if len(drones) > 1:
        made += plot_swarm(drones, folder, run)
    if made:
        print("%s: %d figures for drone(s) %s -> %s" % (run, len(made), ",".join(str(k) for k in sorted(drones)), folder))
    elif not quiet:
        print("%s: nothing to plot (no drone*.csv with data)" % run)
    return len(made)


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("paths", nargs="*", help="run folders or drone<K>.csv files (default: every run in flight_logs/)")
    ap.add_argument("--force", action="store_true", help="redo figures that exist and are newer than the CSV")
    ap.add_argument("--since", type=float, default=None, help="only runs whose folder was created / changed after this unix time")
    ap.add_argument("--quiet", action="store_true", help="print only what was made")
    a = ap.parse_args(argv[1:])
    if a.paths:
        folders = []
        for p in a.paths:
            p = p if os.path.isabs(p) else os.path.join(os.getcwd(), p)
            folders.append(os.path.dirname(p) if p.endswith(".csv") else p)
        folders = list(dict.fromkeys(folders))
    else:
        folders = sorted(p for p in glob.glob(os.path.join(LOG_DIR, "*")) if os.path.isdir(p))
    if a.since is not None:
        folders = [f for f in folders if csv_files(f) and max(os.path.getmtime(p) for p in csv_files(f)) >= a.since]
    total = 0
    for f in folders:
        if not os.path.isdir(f):
            print("not a folder: %s" % f)
            continue
        if not a.force and up_to_date(f):
            if not a.quiet:
                print("%s: figures are up to date (--force to redo)" % os.path.basename(f))
            continue
        total += do_run(f, a.quiet)
    if not folders and not a.quiet:
        print("no flight logs found in %s" % LOG_DIR)
    return 0


if __name__ == "__main__":
    t0 = time.time()
    code = main(sys.argv)
    sys.exit(code)
