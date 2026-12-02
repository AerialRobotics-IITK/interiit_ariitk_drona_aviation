#!/usr/bin/env python3
"""Graphs of one recorded test (logs/<simulation|hardware>/<case>/<run>/bag), the same way for the four experiments.

  analyze.py <run folder> [--case real_mocap|real_camera|gazebo_camera|vision_test] [--drones 1,2] [--window 10:40]
             [--cameras-file config/localization/calibration/cameras_mocap.yaml]
  (use the wrapper:  ./docker/scripts/analyze.sh <case> [run])      it needs rclpy to read the bag: it runs in the container.

Flying experiments (real_mocap = controller tuning, real_camera, gazebo_camera), per drone, two figures:
  drone<K>_setpoint_vs_actual.png   x y z and vx vy vz: the SET POINT of the high level controller against what the drone really did
                                    (real_mocap: the mocap /real/mocap/droneK/{pose,velocity}; real_camera, gazebo_camera: the EKF /ekf2/droneK/odom)
  drone<K>_attitude_command_vs_actual.png
                                    what the LOW level controller COMMANDED (/droneK/rpty, the sticks, turned back into degrees) against what the
                                    drone did (roll pitch yaw from the quaternion): roll, pitch, yaw angle (reference yaw), yaw rate, climb rate
                                    (the throttle stick is a climb-rate request to the firmware altitude hold)
Vision test (no flight), per drone: EKF against the drone's own mocap body, 3 x 3 graphs (position, velocity, roll pitch yaw):
  drone<K>_ekf_vs_mocap_room.png     in the room (mocap) axes
  drone<K>_ekf_vs_mocap_camera.png   in the camera axes (both moved into the camera frame with the saved camera pose)
Every graph has two curves on ONE continuous time axis (0 = ARM). The coloured bands (names on top) are the phases of the WHOLE SWARM
(ARMED, TAKEOFF, HOVER, FORMATION, WAVE, LANDING: "[FSM] OLD -> NEW" of the controller's log); each band shows the rms difference of that
phase (red = the worst phase). The vertical dashed purple lines (names at the bottom) are THIS drone's own phase changes ("[FSM] droneK: ..."),
e.g. when a later take-off wave really lifted off. Commanded curves are DOTTED: green dots = HIGH level (set point x y z, velocity, reference
yaw), magenta dash-dot = LOW level (roll / pitch / yaw-rate sticks, throttle = climb rate); measured curves solid.
drone<K>_phase_errors.png: a table of the difference of every quantity in every swarm phase, the worst one framed.
Also summary.txt in the same folder (plots/): the numbers of every graph.
Every experiment, per drone, its own sensors against the reference (mocap, or the EKF, or both): droneK_imu.png (accelerometer and gyro; the
accelerometer expected from the reference motion), droneK_attitude_altitude.png (flight controller roll / pitch / yaw, barometer altitude and
climb speed), droneK_battery.png, droneK_sensor_phase_errors.png. A drone that never flew (no set points) gets no control graphs: the reason is printed and written in
summary.txt. Flying experiments also: swarm_paths.png and swarm_paths_by_phase.png, all
drones in the XY, XZ, YZ planes, commanded against actual; droneK_wave.png when the drone flew a WAVE: radius, delay, centre shift (circle),
swarm_wave_mean_lap.png for a circular WAVE: the average lap (all whole laps averaged) actual vs commanded in XY, YZ, ZX and unrolled
(height against the position round the ring),
swarm_separation.png (2 drones or more): the body gap (centre distance - planner.drone_diameter) of every two drones over the whole test
against the required planner.min_gap (both from the settings saved with the test), the swarm's phases as bands with the smallest gap of
each, the smallest gap of any two drones (red where below min_gap), the smallest gap per pair and per phase (counted while flying),
how much of the height was reached (up and down), from the steady part of the wave. With the EKF as reference the IMU comparison is not independent (the EKF uses it).
Camera flight with the mocap watching (real_mocap_camera): three curves, set point (or command), EKF and mocap, in room and camera axes; the
error of those graphs is against the MOCAP; EKF vs mocap figures and a second phase table for the estimation error. The mocap is drawn
relative to the camera (its pose in the mocap frame), then placed with the calibrated camera pose the drones flew with.
"""
import argparse
import glob
import math
import os
import re
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, "..", ".."))
CASES = ("real_mocap", "real_camera", "gazebo_camera", "vision_test", "real_mocap_camera")
EVAL_YAML = os.path.join(WS, "config", "localization", "localization_eval", "eval.yaml")
LOW_LEVEL_YAML = os.path.join(WS, "config", "control", "low_level_controller.yaml")
ARENA_YAML = os.path.join(WS, "config", "safety", "arena.yaml")
HIGH_LEVEL_YAML = os.path.join(WS, "config", "swarm", "high_level_controller.yaml")
RAD2DEG = 180.0 / math.pi
COL_CMD = "#2e9e44"                                       # the commanded curve added to graphs that have no command of their own (dashed)
COL_A, COL_B, COL_C = "#111111", "#1f6fd1", "#e8710a"   # first curve (set point / mocap), second (what the drone did / EKF), third (mocap, real_mocap_camera)
# the COMMANDED curves are dotted, one style per source: what the HIGH level controller asked (set point x y z, velocity, reference yaw)
# and what the LOW level controller sent (roll / pitch / yaw-rate sticks, throttle = climb rate). Measured curves stay solid.
STYLE_HIGH = dict(color="#2e7d32", ls=(0, (1, 1.2)), lw=2.0)          # dense dots, green
STYLE_LOW = dict(color="#c2185b", ls=(0, (3, 1.5, 1, 1.5)), lw=1.8)   # dash-dot, magenta
COL_DRONE_MARK = "#6a1b9a"                                            # vertical lines: this drone's own phase changes


def command_style(label):
    """The dotted style of a commanded curve from its label (None: not a command, a measured curve)."""
    lab = (label or "").lower()
    if "high level" in lab:
        return STYLE_HIGH
    if "low level" in lab or "command" in lab:
        return STYLE_LOW
    return None


# ------------------------------------------------------------------------------------------------ maths (no ROS, tested)

def wrap_deg(a):
    return (np.asarray(a, float) + 180.0) % 360.0 - 180.0


def quat_to_R(q):
    """(N,4) xyzw -> (N,3,3)."""
    q = np.asarray(q, float)
    q = q / np.maximum(np.linalg.norm(q, axis=1, keepdims=True), 1e-12)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = 1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)
    R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)
    R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = 2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)
    return R


def rpy_deg(R):
    """(N,3,3) -> (N,3) roll, pitch, yaw in degrees (the ZYX angles; FLU body: roll + = right side down, pitch + = nose down, yaw + = left)."""
    roll = np.arctan2(R[:, 2, 1], R[:, 2, 2])
    pitch = -np.arcsin(np.clip(R[:, 2, 0], -1.0, 1.0))
    yaw = np.arctan2(R[:, 1, 0], R[:, 0, 0])
    return np.degrees(np.stack([roll, pitch, yaw], axis=1))


def quat_rpy_deg(q):
    return rpy_deg(quat_to_R(q)) if len(q) else np.zeros((0, 3))


def stick_to_tilt_deg(us, tilt_map_deg, tilt_map_us, stick_per_deg=14.0):
    """The inverse of Attitude::tiltToStickUs: a roll / pitch stick in us -> the tilt it asks for in degrees (signed)."""
    d = np.asarray(us, float) - 1500.0
    if len(tilt_map_deg) >= 2 and len(tilt_map_deg) == len(tilt_map_us):
        return np.sign(d) * np.interp(np.abs(d), tilt_map_us, tilt_map_deg)
    return d / stick_per_deg


def yaw_rate_deg_s(us, stick_per_rad_s):
    """Yaw stick -> the turn rate it asks for (counter-clockwise positive, like the yaw angle): + stick = clockwise."""
    return -(np.asarray(us, float) - 1500.0) / stick_per_rad_s * RAD2DEG


def climb_m_s(us, stick_per_mps_z):
    """Throttle stick -> the climb rate it asks the firmware altitude hold for."""
    return (np.asarray(us, float) - 1500.0) / stick_per_mps_z


def moving_average(t, y, window):
    """Average of y over the last `window` seconds (t increasing), NaN-safe."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    out = np.full(len(y), np.nan)
    lo = 0
    for i in range(len(y)):
        while t[i] - t[lo] > window:
            lo += 1
        seg = y[lo:i + 1]
        seg = seg[np.isfinite(seg)]
        if len(seg):
            out[i] = seg.mean()
    return out


def derivative(t, y):
    t, y = np.asarray(t, float), np.asarray(y, float)
    if len(t) < 2:
        return np.zeros(len(t))
    d = np.gradient(y, t)
    return d


def resample(t_src, y_src, t_new):
    """y_src at the times t_new (linear), NaN outside the span of t_src."""
    t_src, y_src = np.asarray(t_src, float), np.asarray(y_src, float)
    ok = np.isfinite(y_src)
    if ok.sum() < 2:
        return np.full(len(t_new), np.nan)
    return np.interp(t_new, t_src[ok], y_src[ok], left=np.nan, right=np.nan)


def camera_frame(R_wc, c, p, v, R_wb):
    """World -> camera optical frame: position p (N,3), velocity v (N,3), orientation R_wb (N,3,3). R_wc: optical -> world, c: camera centre."""
    R_cw = np.asarray(R_wc, float).T
    p_c = (np.asarray(p, float) - np.asarray(c, float)) @ R_cw.T
    v_c = np.asarray(v, float) @ R_cw.T
    R_cb = np.einsum("ij,njk->nik", R_cw, R_wb)
    return p_c, v_c, R_cb


def difference(a, b, angle=False):
    """(rms, max abs) of a - b where both exist."""
    d = np.asarray(a, float) - np.asarray(b, float)
    if angle:
        d = wrap_deg(d)
    d = d[np.isfinite(d)]
    if len(d) == 0:
        return None
    return float(np.sqrt(np.mean(d ** 2))), float(np.max(np.abs(d)))


# ------------------------------------------------------------------------------------------------ the graphs

def panel(title, unit, a, b, angle=False, c=None, cmd=None):
    """One graph = two curves (a, b), or three (c). Each = (label, t, y). The error of the graph (bands, table) is between a and the LAST
    curve: with three curves that is the set point / command against the mocap, the real error.
    cmd = (label, t, y): the COMMANDED curve (set point / low level command) of a graph that has none among a, b, c. It is only drawn
    (a wide translucent green ribbon): never part of an error, a band, a table or the summary numbers."""
    return dict(title=title, unit=unit, a=a, b=b, c=c, angle=angle, cmd=cmd)


def error_pair(p):
    return p["a"], (p["c"] if p.get("c") is not None else p["b"])


PHASE_NAMES = {"DISCONNECTED": "disconnected", "NOT_READY": "not ready", "READY_DISARMED": "ready", "READY_ARMED": "ARMED",
               "INIT": "init", "PREFLIGHT": "preflight", "ARMING": "arming", "ARMED": "ARMED",
               "TAKING_OFF": "TAKEOFF", "HOVER": "HOVER", "FORMATION_MAKING_CIRCLE": "FORMATION circle",
               "FORMATION_MAKING_LINEAR": "FORMATION line", "WAVE": "WAVE", "LANDING": "LANDING", "LANDED": "landed"}
PHASE_COLOURS = {"READY_ARMED": "#bdbdbd", "ARMED": "#bdbdbd", "TAKING_OFF": "#ff9800", "HOVER": "#4caf50", "FORMATION_MAKING_CIRCLE": "#9c27b0",
                 "FORMATION_MAKING_LINEAR": "#9c27b0", "WAVE": "#00bcd4", "LANDING": "#f44336"}
FLYING = ("TAKING_OFF", "HOVER", "FORMATION_MAKING_CIRCLE", "FORMATION_MAKING_LINEAR", "WAVE", "LANDING")


def drone_phases(texts, k, t_end):
    """The phases of ONE drone from the controller's log ("[FSM] droneK: OLD -> NEW (why)" on /rosout) -> [dict start, end, state, name].
    A log line can be lost in a recording: when a line's OLD state is not the state we are in, the missing change is placed at the last
    change of the whole swarm in between (else at that line). Repeated phases are numbered: HOVER 1, HOVER 2."""
    mine, swarm = [], []
    for t, kind, text in texts:
        if kind != "log" or not text.startswith("swarm_control_node: [FSM] "):
            continue
        body = text.split("[FSM] ", 1)[1]
        m = re.match(r"drone(\d+): (\w+) -> (\w+)", body)
        if m:
            if int(m.group(1)) == k:
                mine.append((t, m.group(2), m.group(3)))
            continue
        m = re.match(r"(\w+) -> (\w+)", body)
        if m:
            swarm.append((t, m.group(1), m.group(2)))
    changes = []                                            # [(time, new state)]
    for t, old, new in sorted(mine):
        if changes and changes[-1][1] != old:
            between = [x[0] for x in swarm if changes[-1][0] < x[0] < t - 0.05]
            changes.append((between[-1] if between else t, old))
        changes.append((t, new))
    if changes and changes[-1][1] == "LANDING":             # the last line lost: the swarm says when everybody was down
        down = [x[0] for x in swarm if x[2] == "LANDED" and x[0] > changes[-1][0]]
        if down:
            changes.append((down[0], "LANDED"))
    out = []
    for i, (t, state) in enumerate(changes):
        end = changes[i + 1][0] if i + 1 < len(changes) else max(t_end, t)
        if out and out[-1]["state"] == state:
            out[-1]["end"] = end
        elif end - t > 0.2:                      # a state passed through instantly (a queued command starts at once) is not a phase
            out.append(dict(start=t, end=end, state=state, name=PHASE_NAMES.get(state, state)))
    for state in set(p["state"] for p in out if p["state"] in FLYING):
        same = [p for p in out if p["state"] == state]
        if len(same) > 1:
            for n, p in enumerate(same, 1):
                p["name"] = "%s %d" % (p["name"], n)
    return out


def flight_window(phases, before=3.0, after=5.0):
    """From just before the drone was armed / flew to just after it was down (None: it never did)."""
    used = [p for p in phases if p["state"] == "READY_ARMED" or p["state"] in FLYING]
    return (used[0]["start"] - before, used[-1]["end"] + after) if used else None


def phase_difference(panel_, start, end):
    """(rms, max) of the two curves of a graph within one phase, or None (a curve is missing there)."""
    (_, ta, ya), (_, tb, yb) = error_pair(panel_)
    if not len(ta) or not len(tb):
        return None
    ta = np.asarray(ta, float)
    m = (ta >= start) & (ta < end)
    if m.sum() < 3:
        return None
    return difference(np.asarray(ya, float)[m], resample(tb, yb, ta[m]), panel_["angle"])


def phase_table(panels, phases):
    """-> (flying phases, [(panel, [(rms, max) or None per phase], index of the worst phase or None)])."""
    flying = [p for p in phases if p["state"] in FLYING]
    rows = []
    for pn in panels:
        vals = [phase_difference(pn, p["start"], p["end"]) for p in flying]
        have = [(v[0], i) for i, v in enumerate(vals) if v]
        rows.append((pn, vals, max(have)[1] if len(have) > 1 else None))
    return flying, rows


def _gaps(t, y, gap=0.5):
    """Break the line where a curve has no data for a while (so it is not drawn straight across)."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    if len(t) < 2:
        return t, y
    j = np.where(np.diff(t) > gap)[0] + 1
    return np.insert(t, j, t[j - 1] + 1e-3), np.insert(y, j, np.nan)


def draw(path, suptitle, panels, events, phases=None, window=None, xlabel="time [s]", marks=None):
    """One continuous time axis for the whole flight: every graph is a full-width row, the phases (of the whole SWARM) are coloured bands
    with their names on top, and in each band the rms difference of that phase (the worst phase of a graph in red).
    marks = [(t, label)]: THIS drone's own phase changes, drawn as vertical dashed lines (their names in the last graph); events (the swarm
    commands) are drawn only when no marks are given. Commanded curves are dotted: high level and low level in their own style."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    phases = phases or []
    n = len(panels)
    fig, axes = plt.subplots(n, 1, figsize=(18, 2.15 * n + 1.6), squeeze=False, sharex=True)
    axes = axes[:, 0]
    if window is None:
        ends = [x for pn in panels for c in (pn["a"], pn["b"], pn.get("c")) if c is not None and len(c[1]) for x in (c[1][0], c[1][-1])]
        window = (min(ends), max(ends)) if ends else (0.0, 1.0)
    span = max(window[1] - window[0], 1e-3)
    flying, rows = phase_table(panels, phases)
    lines = []
    for r, (ax, pn) in enumerate(zip(axes, panels)):
        (la, ta, ya), (lb, tb, yb) = pn["a"], pn["b"]
        third = pn.get("c")
        for ph in phases:
            if ph["end"] < window[0] or ph["start"] > window[1]:
                continue
            ax.axvspan(ph["start"], ph["end"], color=PHASE_COLOURS.get(ph["state"], "#ffffff"), alpha=0.13, lw=0)
            ax.axvline(ph["start"], color="#777777", lw=0.7)
        sa = command_style(la)                                  # the set point / command: dotted (high level or low level style)
        ax.plot(*_gaps(ta, ya), **(dict(sa, zorder=3) if sa else dict(ls="-", color=COL_A, lw=1.3)), label=la)
        sb = command_style(lb)
        ax.plot(*_gaps(tb, yb), **(dict(sb, zorder=3) if sb else dict(ls="-", color=COL_B, lw=1.0)), label=lb)
        if third is not None:
            ax.plot(*_gaps(third[1], third[2]), "-", color=COL_C, lw=1.0, label=third[0])
        if pn.get("cmd") is not None and len(pn["cmd"][1]):     # the commanded curve of a graph without one: display only (no error from it)
            ax.plot(*_gaps(pn["cmd"][1], pn["cmd"][2]), **dict(command_style(pn["cmd"][0]) or STYLE_LOW, zorder=3), label=pn["cmd"][0])
        (_, te, ye), (_, tf, yf) = error_pair(pn)
        diff = difference(ye, resample(tf, yf, te), pn["angle"]) if len(te) and len(tf) else None
        text = pn["title"] + (" [%s]" % pn["unit"] if pn["unit"] else "")
        if diff:
            text += "      whole recording: rms %.3g  max %.3g" % diff
        line = "%-34s %s" % (pn["title"], ("rms %.4g  max %.4g %s" % (diff + (pn["unit"],))) if diff else "no data on both curves")
        if lb is None:                                          # a graph with one curve (nothing to compare with): what it did
            v = np.asarray(ya, float)
            v = v[np.isfinite(v)]
            line = "%-34s %s" % (pn["title"], "start %.3g  end %.3g  min %.3g  max %.3g %s" % (v[0], v[-1], v.min(), v.max(), pn["unit"])
                                 if len(v) else "no data")
        if third is not None:                                   # three curves: also the error the controller saw, and the estimator's
            for name, (p1, p2) in (("set - EKF", (pn["a"], pn["b"])), ("EKF - mocap", (third, pn["b"]))):
                d = difference(p1[2], resample(p2[1], p2[2], p1[1]), pn["angle"]) if len(p1[1]) and len(p2[1]) else None
                line += "   | %s rms %s" % (name, "%.4g" % d[0] if d else "-")
            if diff:
                text = pn["title"] + (" [%s]" % pn["unit"] if pn["unit"] else "") + "      %s - mocap: rms %.3g  max %.3g" % ((la.split(" (")[0],) + diff)
        lines.append(line)
        ax.set_title(text, fontsize=9, loc="left")
        ax.grid(True, alpha=0.3)
        ax.tick_params(labelsize=8)
        vals, worst = rows[r][1], rows[r][2]
        for i, ph in enumerate(flying):
            if vals[i] and (min(ph["end"], window[1]) - max(ph["start"], window[0])) / span > 0.045:
                ax.text(0.5 * (max(ph["start"], window[0]) + min(ph["end"], window[1])), 0.97, "rms %.3g" % vals[i][0],
                        transform=ax.get_xaxis_transform(), ha="center", va="top", fontsize=7.5,
                        color="#c62828" if i == worst else "#333333", fontweight="bold" if i == worst else "normal")
        ax.margins(y=0.18)
        ax.set_xlim(*window)
        ax.legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=7.5, frameon=False)
        if marks is not None:
            for t, label in marks:
                ax.axvline(t, color=COL_DRONE_MARK, lw=0.9, ls="--", alpha=0.8)
        else:
            for t, label in events:
                ax.axvline(t, color="#222222", lw=0.6, ls=":")
    if marks is not None:                        # this drone's own phase changes, their names at the bottom of the last graph
        for t, label in marks:
            if window[0] <= t <= window[1]:
                axes[-1].text(t, 0.03, " " + label, transform=axes[-1].get_xaxis_transform(), fontsize=6.5, rotation=90, va="bottom",
                              color=COL_DRONE_MARK, fontweight="bold")
    else:
        for t, label in events:                  # the commands that were sent (dotted lines), their names in the first graph
            if window[0] <= t <= window[1]:
                axes[0].text(t, 0.03, " " + label, transform=axes[0].get_xaxis_transform(), fontsize=6.5, rotation=90, va="bottom", color="#222222")
    level = 0
    for ph in phases:                            # phase names above the first graph, alternating height so short phases stay readable
        lo, hi = max(ph["start"], window[0]), min(ph["end"], window[1])
        if hi - lo <= 0:
            continue
        axes[0].text(0.5 * (lo + hi), 1.17 + 0.13 * (level % 2), ph["name"], transform=axes[0].get_xaxis_transform(), ha="center",
                     va="bottom", fontsize=8.5, fontweight="bold",
                     bbox=dict(boxstyle="round,pad=0.25", fc=PHASE_COLOURS.get(ph["state"], "#eeeeee"), alpha=0.35, lw=0))
        level += 1
    axes[-1].set_xlabel(xlabel, fontsize=9)
    height = fig.get_size_inches()[1]
    fig.suptitle(suptitle, fontsize=11, x=0.01, y=1 - 0.12 / height, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.35 / height))
    fig.savefig(path, dpi=100)
    plt.close(fig)
    return lines


def draw_phase_table(path, suptitle, panels, phases):
    """Which phase is worst: one row per quantity, one column per flying phase, the rms (and max) difference in each cell; the darker the cell
    the worse that phase is for that quantity, the worst one framed. -> the same as text lines (empty list: the drone never flew)."""
    flying, rows = phase_table(panels, phases)
    if not flying:
        return []
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    heat = np.full((len(rows), len(flying)), np.nan)
    for r, (_, vals, _) in enumerate(rows):
        top = max([v[0] for v in vals if v] or [0.0])
        for i, v in enumerate(vals):
            if v:
                heat[r, i] = v[0] / top if top > 0 else 0.0
    fig, ax = plt.subplots(figsize=(3.2 + 1.55 * len(flying), 1.6 + 0.5 * len(rows)))
    ax.imshow(np.ma.masked_invalid(heat), cmap="OrRd", vmin=0.0, vmax=1.25, aspect="auto")
    ax.set_xticks(range(len(flying)))
    ax.set_xticklabels(["%s\n%.1f s" % (p["name"], p["end"] - p["start"]) for p in flying], fontsize=8)
    ax.xaxis.tick_top()
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels(["%s [%s]" % (pn["title"], pn["unit"]) for pn, _, _ in rows], fontsize=8)
    for r, (_, vals, worst) in enumerate(rows):
        for i, v in enumerate(vals):
            ax.text(i, r, "%.3g\nmax %.3g" % v if v else "-", ha="center", va="center", fontsize=7.5)
        if worst is not None:
            ax.add_patch(plt.Rectangle((worst - 0.48, r - 0.46), 0.96, 0.92, fill=False, ec="#000000", lw=2))
    fig.suptitle(suptitle + "\nrms difference in each phase (framed = worst phase of that row)", fontsize=10, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(path, dpi=110)
    plt.close(fig)
    out = ["%-34s" % "rms difference per phase" + "".join("%18s" % p["name"] for p in flying) + "   worst"]
    for pn, vals, worst in rows:
        out.append("%-34s" % ("%s [%s]" % (pn["title"], pn["unit"])) + "".join("%18s" % ("%.4g" % v[0] if v else "-") for v in vals) +
                   "   " + (flying[worst]["name"] if worst is not None else "-"))
    return out


# ------------------------------------------------------------------------------------------------ reading what the bag holds

def field(data, topic, name):
    d = data.get(topic)
    if not d or name not in d["f"]:
        return None, None
    return d["t"], d["f"][name]


def series(data, topic, names):
    """(t, (N, len(names)) array) or (None, None)."""
    d = data.get(topic)
    if not d or any(n not in d["f"] for n in names):
        return None, None
    return d["t"], np.stack([d["f"][n] for n in names], axis=1)


def actual_topics(case, k):
    """Where 'what the drone really did' comes from: pose topic, its position / orientation field names, velocity topic and field names."""
    if case in ("real_mocap", "vision_test"):
        return dict(label="mocap", pose="/real/mocap/drone%d/pose" % k, pos=["pose.position.x", "pose.position.y", "pose.position.z"],
                    quat=["pose.orientation.x", "pose.orientation.y", "pose.orientation.z", "pose.orientation.w"],
                    vel_topic="/real/mocap/drone%d/velocity" % k, vel=["twist.linear.x", "twist.linear.y", "twist.linear.z"])
    return dict(label="EKF", pose="/ekf2/drone%d/odom" % k, pos=["pose.pose.position.x", "pose.pose.position.y", "pose.pose.position.z"],
                quat=["pose.pose.orientation.x", "pose.pose.orientation.y", "pose.pose.orientation.z", "pose.pose.orientation.w"],
                vel_topic="/ekf2/drone%d/odom" % k, vel=["twist.twist.linear.x", "twist.twist.linear.y", "twist.twist.linear.z"])


def get_actual(data, case, k):
    """-> dict t_p, p (N,3), q (N,4), t_v, v (N,3), label  (any may be None)."""
    a = actual_topics(case, k)
    t_p, p = series(data, a["pose"], a["pos"])
    _, q = series(data, a["pose"], a["quat"])
    t_v, v = series(data, a["vel_topic"], a["vel"])
    return dict(t_p=t_p, p=p, q=q, t_v=t_v, v=v, label=a["label"])


def _empty():
    return ("no data", np.zeros(0), np.zeros(0))


def flight_figures(data, case, k, low, events):
    """-> [(file name, title, panels)] for a flying experiment."""
    act = get_actual(data, case, k)
    who = act["label"]
    t_sp, sp = series(data, "/drone%d/controller/tracking" % k, ["data[%d]" % i for i in range(15)])
    out = []
    # ---- figure 1: set point of the high level controller against what the drone did
    ps = []
    for i, ax in enumerate("xyz"):
        a = ("set point (high level)", t_sp, sp[:, 1 + i]) if sp is not None else _empty()
        b = (who, act["t_p"], act["p"][:, i]) if act["p"] is not None else _empty()
        ps.append(panel("position " + ax, "m", a, b))
    for i, ax in enumerate("xyz"):
        a = ("set point (high level)", t_sp, sp[:, 7 + i]) if sp is not None else _empty()
        b = (who, act["t_v"], act["v"][:, i]) if act["v"] is not None else _empty()
        ps.append(panel("velocity " + ax, "m/s", a, b))
    out.append(("drone%d_setpoint_vs_actual.png" % k, "drone%d: set point of the high level controller vs %s (%s)" % (k, who, case), ps))
    # ---- figure 2: what the low level controller commanded against what the drone did
    t_r, r = series(data, "/drone%d/rpty" % k, ["roll", "pitch", "throttle", "yaw"])
    ps = []
    if r is not None:
        live = np.any(r > 0, axis=1)                                  # all four 0 = override released
        t_r, r = t_r[live], r[live].astype(float)
    if act["q"] is not None:
        rpy = quat_rpy_deg(act["q"])
    for name, col, idx in (("roll", 0, 0), ("pitch", 1, 1)):
        a = ("commanded (low level)", t_r, stick_to_tilt_deg(r[:, col], low["tilt_map_deg"], low["tilt_map_us"], low["stick_per_deg"])) \
            if r is not None and len(r) else _empty()
        b = (who, act["t_p"], rpy[:, idx]) if act["q"] is not None else _empty()
        ps.append(panel(name, "deg", a, b))
    a = ("reference yaw (high level)", t_sp, np.degrees(sp[:, 13])) if sp is not None else _empty()
    b = (who, act["t_p"], rpy[:, 2]) if act["q"] is not None else _empty()
    ps.append(panel("yaw angle", "deg", a, b, angle=True))
    yaw_rate = None
    if act["q"] is not None and len(act["t_p"]) > 3:
        yaw_rate = moving_average(act["t_p"], derivative(act["t_p"], np.unwrap(np.radians(rpy[:, 2]))) * RAD2DEG, 0.2)
    a = ("commanded (low level)", t_r, yaw_rate_deg_s(r[:, 3], low["stick_per_rad_s"])) if r is not None and len(r) else _empty()
    b = (who + " (from the yaw angle)", act["t_p"], yaw_rate) if yaw_rate is not None else _empty()
    ps.append(panel("yaw rate", "deg/s", a, b))
    if low["z_mode"] == "althold":
        a = ("commanded (throttle, 0.5 s average)", t_r, moving_average(t_r, climb_m_s(r[:, 2], low["stick_per_mps_z"]), 0.5)) \
            if r is not None and len(r) else _empty()
        b = (who, act["t_v"], act["v"][:, 2]) if act["v"] is not None else _empty()
        ps.append(panel("climb rate (thrust request)", "m/s", a, b))
    else:
        a = ("throttle stick", t_r, r[:, 2]) if r is not None and len(r) else _empty()
        ps.append(panel("throttle stick (z_mode direct)", "us", a, _empty()))
    out.append(("drone%d_attitude_command_vs_actual.png" % k,
                "drone%d: commanded by the low level controller vs %s (%s)" % (k, who, case), ps))
    return out


def command_curves(data, k, low, R_cw=None):
    """What drone K was COMMANDED, as curves (label, t, y) by graph title, for graphs that have no commanded line of their own.
    Room axes, or with R_cw (world -> camera optical axes) the camera axes: `data` must then already hold the set point in camera axes
    (to_camera_axes); the commanded attitude (low level roll / pitch sticks + reference yaw) is turned into the camera axes here.
      "position x|y|z", "velocity x|y|z"   set point of the high level controller
      "roll", "pitch"                     low level command: stick -> tilt (the same conversion as the command graphs)
      "yaw"                               reference yaw of the high level controller
      sensor graphs (room axes only):  "barometer altitude" = set point z, "climb speed (barometer + accelerometer)" = commanded climb rate
      (throttle stick, 0.5 s average), "gyro x|y|z" = d/dt of the commanded roll / pitch and the commanded yaw rate, and the set point
      velocity "_sp" = (t, v) from which sensor_figures makes the expected accelerometer."""
    out = {}
    t_sp, sp = series(data, "/drone%d/controller/tracking" % k, ["data[%d]" % i for i in range(15)])
    have_sp = sp is not None and len(t_sp) > 1
    if have_sp:
        label = "commanded: set point (high level)"
        for i, ax in enumerate("xyz"):
            out["position " + ax] = (label, t_sp, sp[:, 1 + i])
            out["velocity " + ax] = (label, t_sp, sp[:, 7 + i])
        out["_sp"] = (t_sp, sp[:, 7:10])
        if R_cw is None:
            out["barometer altitude"] = (label + " z", t_sp, sp[:, 3])
            out["yaw"] = ("commanded: reference yaw (high level)", t_sp, np.degrees(sp[:, 13]))
    t_r, r = series(data, "/drone%d/rpty" % k, ["roll", "pitch", "throttle", "yaw"])
    if r is not None and len(r):
        live = np.any(r > 0, axis=1)                                  # all four 0 = override released
        t_r, r = t_r[live], r[live].astype(float)
    if r is None or len(r) < 3:
        return out
    roll = stick_to_tilt_deg(r[:, 0], low["tilt_map_deg"], low["tilt_map_us"], low["stick_per_deg"])
    pitch = stick_to_tilt_deg(r[:, 1], low["tilt_map_deg"], low["tilt_map_us"], low["stick_per_deg"])
    if R_cw is None:
        out["roll"] = ("commanded (low level)", t_r, roll)
        out["pitch"] = ("commanded (low level)", t_r, pitch)
        out["gyro x"] = ("commanded: d/dt of the commanded roll", t_r, moving_average(t_r, derivative(t_r, roll), 0.2))
        out["gyro y"] = ("commanded: d/dt of the commanded pitch", t_r, moving_average(t_r, derivative(t_r, pitch), 0.2))
        out["gyro z"] = ("commanded yaw rate (low level)", t_r, yaw_rate_deg_s(r[:, 3], low["stick_per_rad_s"]))
        if low.get("z_mode") == "althold":
            out["climb speed (barometer + accelerometer)"] = (
                "commanded climb rate (throttle, 0.5 s average)", t_r, moving_average(t_r, climb_m_s(r[:, 2], low["stick_per_mps_z"]), 0.5))
    elif have_sp:                                                     # commanded attitude R = Rz(yaw) Ry(pitch) Rx(roll), seen from the camera
        yaw = np.interp(t_r, t_sp, np.unwrap(sp[:, 13]))
        cr, sr, cp, spi = np.cos(np.radians(roll)), np.sin(np.radians(roll)), np.cos(np.radians(pitch)), np.sin(np.radians(pitch))
        cy, sy = np.cos(yaw), np.sin(yaw)
        R = np.empty((len(t_r), 3, 3))
        R[:, 0, 0], R[:, 0, 1], R[:, 0, 2] = cy * cp, cy * spi * sr - sy * cr, cy * spi * cr + sy * sr
        R[:, 1, 0], R[:, 1, 1], R[:, 1, 2] = sy * cp, sy * spi * sr + cy * cr, sy * spi * cr - cy * sr
        R[:, 2, 0], R[:, 2, 1], R[:, 2, 2] = -spi, cp * sr, cp * cr
        rpy = rpy_deg(np.einsum("ij,njk->nik", np.asarray(R_cw, float), R))
        for i, name in enumerate(("roll", "pitch", "yaw")):
            out[name] = ("commanded attitude (low level + reference yaw), in camera axes", t_r, rpy[:, i])
    return out


def vision_figures(data, k, cam, events, cmds=None):
    """EKF against the drone's own mocap body: room axes, and camera axes if the camera pose is known.
    cmds = {"room": {panel title: commanded curve}, "camera": {...}} (command_curves): drawn as an extra dashed line, not part of any error."""
    mo = get_actual(data, "vision_test", k)
    ek = get_actual(data, "real_camera", k)
    figs = []
    for frame in ("room", "camera"):
        if frame == "camera" and cam is None:
            continue
        sets = {}
        for key, s in (("mocap", mo), ("EKF", ek)):
            p, v, q = s["p"], s["v"], s["q"]
            rpy = quat_rpy_deg(q) if q is not None else None
            if frame == "camera" and p is not None and q is not None:
                pc, _, Rc = camera_frame(cam[0], cam[1], p, np.zeros_like(p), quat_to_R(q))
                p, rpy = pc, rpy_deg(Rc)
            if frame == "camera" and v is not None:
                v = v @ np.asarray(cam[0], float)                        # R_cw v = (v^T R_wc)^T
            sets[key] = (s, p, v, rpy)
        ps = []
        for group, unit, names in (("position", "m", "xyz"), ("velocity", "m/s", "xyz"), ("", "deg", ("roll", "pitch", "yaw"))):
            for i, nm in enumerate(names):
                a_s, a_p, a_v, a_r = sets["mocap"]
                b_s, b_p, b_v, b_r = sets["EKF"]
                if group == "position":
                    a = ("mocap", a_s["t_p"], a_p[:, i]) if a_p is not None else _empty()
                    b = ("EKF", b_s["t_p"], b_p[:, i]) if b_p is not None else _empty()
                elif group == "velocity":
                    a = ("mocap", a_s["t_v"], a_v[:, i]) if a_v is not None else _empty()
                    b = ("EKF", b_s["t_v"], b_v[:, i]) if b_v is not None else _empty()
                else:
                    a = ("mocap", a_s["t_p"], a_r[:, i]) if a_r is not None else _empty()
                    b = ("EKF", b_s["t_p"], b_r[:, i]) if b_r is not None else _empty()
                title = (group + " " + nm).strip() if group else nm
                ps.append(panel(title, unit, a, b, angle=not group, cmd=((cmds or {}).get(frame) or {}).get(title)))
        figs.append(("drone%d_ekf_vs_mocap_%s.png" % (k, frame),
                     "drone%d: EKF vs mocap, %s axes (vision test)" % (k, "room (mocap)" if frame == "room" else "camera"), ps))
    return figs


# ------------------------------------------------------------------------------------------------ real_mocap_camera: camera flies, mocap watches

def R_to_quat(R):
    """(N,3,3) -> (N,4) xyzw."""
    R = np.asarray(R, float)
    q = np.empty((len(R), 4))
    for i, m in enumerate(R):
        t = np.trace(m)
        if t > 0:
            s = math.sqrt(t + 1.0) * 2.0
            q[i] = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
        else:
            j = int(np.argmax(np.diag(m)))
            k, n = (j + 1) % 3, (j + 2) % 3
            s = math.sqrt(max(1.0 + m[j, j] - m[k, k] - m[n, n], 1e-12)) * 2.0
            v = [0.0, 0.0, 0.0, 0.0]
            v[j] = 0.25 * s
            v[k] = (m[k, j] + m[j, k]) / s
            v[n] = (m[n, j] + m[j, n]) / s
            v[3] = (m[n, k] - m[k, n]) / s
            q[i] = v
    return q


def _put(data, topic, names, values):
    f = dict(data[topic]["f"])
    for i, n in enumerate(names):
        f[n] = values[:, i]
    data[topic] = {"t": data[topic]["t"], "f": f}


def mocap_to_room(data, k, mocap_cam, room_cam, offset=(0.0, 0.0, 0.0)):
    """The mocap of drone K expressed in the room frame THROUGH THE CAMERA: relative to the camera as the mocap sees it (mocap_cam = (R_wc, c)
    in the mocap frame), then placed with the calibrated camera pose (room_cam = (R_wc, c) in the room). offset: base_link in the axes of the
    mocap body. -> a new data dict (the given one is not changed)."""
    out = dict(data)
    a = actual_topics("real_mocap", k)
    R_conv = np.asarray(room_cam[0], float) @ np.asarray(mocap_cam[0], float).T      # mocap axes -> room axes
    c_m, c_r = np.asarray(mocap_cam[1], float), np.asarray(room_cam[1], float)
    _, p = series(data, a["pose"], a["pos"])
    _, q = series(data, a["pose"], a["quat"])
    if p is not None and q is not None:
        R_mb = quat_to_R(q)
        p = p + np.einsum("nij,j->ni", R_mb, np.asarray(offset, float))
        _put(out, a["pose"], a["pos"], (p - c_m) @ R_conv.T + c_r)
        _put(out, a["pose"], a["quat"], R_to_quat(np.einsum("ij,njk->nik", R_conv, R_mb)))
    _, v = series(data, a["vel_topic"], a["vel"])
    if v is not None:
        _put(out, a["vel_topic"], a["vel"], v @ R_conv.T)
    return out


def to_camera_axes(data, k, room_cam):
    """Set point, EKF and mocap (already in the room) of drone K in the calibrated camera's axes. -> a new data dict."""
    out = dict(data)
    R_cw = np.asarray(room_cam[0], float).T
    c = np.asarray(room_cam[1], float)
    for case in ("real_mocap", "real_camera"):
        a = actual_topics(case, k)
        _, p = series(data, a["pose"], a["pos"])
        _, q = series(data, a["pose"], a["quat"])
        if p is not None and q is not None:
            _put(out, a["pose"], a["pos"], (p - c) @ R_cw.T)
            _put(out, a["pose"], a["quat"], R_to_quat(np.einsum("ij,njk->nik", R_cw, quat_to_R(q))))
        _, v = series(out if a["vel_topic"] == a["pose"] else data, a["vel_topic"], a["vel"])
        if v is not None:
            _put(out, a["vel_topic"], a["vel"], v @ R_cw.T)
    topic = "/drone%d/controller/tracking" % k
    pos, vel = ["data[%d]" % i for i in (1, 2, 3)], ["data[%d]" % i for i in (7, 8, 9)]
    _, p = series(data, topic, pos)
    _, v = series(data, topic, vel)
    if p is not None:
        _put(out, topic, pos, (p - c) @ R_cw.T)
        _put(out, topic, vel, v @ R_cw.T)
    return out


def _three(ekf_panels, mocap_panels):
    return [panel(e["title"], e["unit"], e["a"], e["b"], e["angle"], c=m["b"]) for e, m in zip(ekf_panels, mocap_panels)]


def mocap_camera_figures(data, k, low, mocap_cam, room_cam, events, offset=(0.0, 0.0, 0.0)):
    """-> (figures [(file, title, panels)], tables [(file, title, panels)]) for real_mocap_camera: set point / command, EKF and mocap."""
    room = mocap_to_room(data, k, mocap_cam, room_cam, offset)
    cam = to_camera_axes(room, k, room_cam)
    figs, control = [], []
    for frame, d in (("room", room), ("camera", cam)):
        ekf = flight_figures(d, "real_camera", k, low, events)
        moc = flight_figures(d, "real_mocap", k, low, events)
        ps = _three(ekf[0][2], moc[0][2])
        figs.append(("drone%d_setpoint_vs_ekf_vs_mocap_%s.png" % (k, frame),
                     "drone%d: set point, EKF and mocap, %s axes (real_mocap_camera; flown on the EKF)" % (k, frame), ps))
        if frame == "room":
            att = _three(ekf[1][2], moc[1][2])
            figs.append(("drone%d_attitude_command_vs_ekf_vs_mocap.png" % k,
                         "drone%d: commanded by the low level controller, EKF and mocap (real_mocap_camera)" % k, att))
            control = ps + att
    cmds = {"room": command_curves(room, k, low), "camera": command_curves(cam, k, low, R_cw=np.asarray(room_cam[0], float).T)}
    est = vision_figures(room, k, room_cam, events, cmds)    # EKF against mocap: room and camera axes (+ the commanded line, display only)
    figs += est
    tables = [("drone%d_phase_errors.png" % k, "drone%d: CONTROL error, set point / command - mocap" % k, control),
              ("drone%d_estimation_phase_errors.png" % k, "drone%d: ESTIMATION error, EKF - mocap (room axes)" % k, est[0][2])]
    return figs, tables


def run_camera_poses(run):
    """(camera in the mocap frame, calibrated camera in the room) of a test, each (R_wc, c): the copies saved with the test, else today's."""
    sys.path.insert(0, os.path.join(WS, "localization", "aruco_detection"))
    from aruco_detection.geometry import load_cameras
    out = []
    for saved, today, what in (("camera_pose_mocap.yaml", "cameras_mocap.yaml", "camera in the mocap frame (make mocap_extrinsics)"),
                               ("camera_pose_used.yaml", "cameras_calibrated.yaml", "calibrated camera pose in the room (localization/calibration/README.md)")):
        found = sorted(glob.glob(os.path.join(run, "params", "ekf_*", saved)))
        path = found[-1] if found else os.path.join(WS, "config", "localization", "calibration", today)
        if not os.path.isfile(path):
            sys.exit("cannot compare with the mocap: no %s: %s is not there" % (what, path))
        if not found:
            print("WARNING: this test has no saved copy of the %s: today's %s is used" % (what, today))
        c = load_cameras(path)["cameras"][0]
        out.append((np.asarray(c["R_wc"], float), np.asarray(c["c"], float)))
    return out


# ------------------------------------------------------------------------------------------------ the drone's sensors against the reference

SENSOR_TOPICS = ("magisros/imu/data", "magisros/attitude", "magisros/altitude", "magisros/battery")
G = 9.80665


def smooth(t, y, window=0.1):
    """Centred average over `window` seconds (no delay), NaN-safe; y (N,) or (N,M)."""
    t, y = np.asarray(t, float), np.asarray(y, float)
    if y.ndim == 2:
        return np.stack([smooth(t, y[:, i], window) for i in range(y.shape[1])], axis=1) if len(y) else y
    if len(t) < 3:
        return y
    lo = np.searchsorted(t, t - window / 2.0 - 1e-7, side="left")        # the margin keeps the window symmetric despite rounding
    hi = np.searchsorted(t, t + window / 2.0 + 1e-7, side="right")
    ok = np.isfinite(y)
    total = np.concatenate([[0.0], np.cumsum(np.where(ok, y, 0.0))])
    count = np.concatenate([[0], np.cumsum(ok)])
    n = count[hi] - count[lo]
    return np.where(n > 0, (total[hi] - total[lo]) / np.maximum(n, 1), np.nan)


def quat_at(t_q, q, t):
    """Orientation at the times t (linear, sign continuous, normalised)."""
    q = np.array(q, float)
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0:
            q[i] = -q[i]
    out = np.stack([np.interp(t, t_q, q[:, i]) for i in range(4)], axis=1)
    return out / np.maximum(np.linalg.norm(out, axis=1, keepdims=True), 1e-12)


def expected_accel(t_v, v, t_q, q, window=0.1):
    """What a perfect accelerometer on the body would read from the reference: f = R^T (dv/dt + (0, 0, g)), body axes. -> (t, f (N,3))."""
    t_v, v = np.asarray(t_v, float), np.asarray(v, float)
    keep = np.concatenate([[True], np.diff(t_v) > 1e-4])
    t_v, v = t_v[keep], v[keep]
    if len(t_v) < 5:
        return np.zeros(0), np.zeros((0, 3))
    acc = np.stack([np.gradient(smooth(t_v, v[:, i], window), t_v) for i in range(3)], axis=1)
    acc = smooth(t_v, acc, window) + np.array([0.0, 0.0, G])
    R = quat_to_R(quat_at(t_q, q, t_v))
    return t_v, np.einsum("nji,nj->ni", R, acc)


def body_rates(t_q, q, window=0.1):
    """Turn rates in the body axes from the change of the orientation over `window` [rad/s]. -> (t, w (N,3))."""
    t_q = np.asarray(t_q, float)
    if len(t_q) < 5:
        return np.zeros(0), np.zeros((0, 3))
    a, b = t_q - window / 2.0, t_q + window / 2.0
    inside = (a >= t_q[0]) & (b <= t_q[-1])
    t, a, b = t_q[inside], a[inside], b[inside]
    qa, qb = quat_at(t_q, q, a), quat_at(t_q, q, b)
    x1, y1, z1, w1 = -qa[:, 0], -qa[:, 1], -qa[:, 2], qa[:, 3]            # conj(qa) * qb
    x2, y2, z2, w2 = qb[:, 0], qb[:, 1], qb[:, 2], qb[:, 3]
    dq = np.stack([w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
                   w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2], axis=1)
    sign = np.where(dq[:, 3] < 0, -1.0, 1.0)[:, None]
    norm = np.linalg.norm(dq[:, :3], axis=1)
    angle = 2.0 * np.arctan2(norm, np.abs(dq[:, 3]))
    return t, sign * dq[:, :3] * (angle / np.maximum(norm, 1e-12))[:, None] / window


def _offset(t_s, y_s, t_r, y_r, angle=False):
    """The constant difference sensor - reference before the drone moves (the 3 s before ARM, else the first 2 s both exist)."""
    if t_r is None or not len(t_r) or not len(t_s):
        return None
    d = np.asarray(y_s, float) - resample(t_r, y_r, t_s)
    if angle:
        d = wrap_deg(d)
    ok = np.isfinite(d)
    if not ok.any():
        return None
    before = ok & (t_s >= -3.0) & (t_s < 0.0)
    use = before if before.sum() >= 3 else ok & (t_s <= t_s[ok][0] + 2.0)
    return float(np.median(d[use]))


def sensor_figures(data, k, refs, low=None):
    """The drone's own sensors (magisros) against one or two references. refs = [(name, data dict, case whose topics hold it)]; with two,
    the first is the EKF and the LAST the mocap (the error of the graph is against the last). -> figures [(file, title, panels)].
    low (the low level settings): also draw what was COMMANDED where a command exists (command_curves): roll / pitch / yaw, barometer
    altitude (set point z), climb speed, gyro (commanded rates) and the accelerometer expected from the set point velocity. Display only."""
    cmd = command_curves(data, k, low) if low is not None else {}
    ref = []
    for name, d, case in refs:
        act = get_actual(d, case, k)
        r = dict(name=name, act=act, acc=(None, None), gyro=(None, None), rpy=None)
        if act["q"] is not None:
            r["rpy"] = quat_rpy_deg(act["q"])
            r["gyro"] = body_rates(act["t_p"], act["q"])
            if act["v"] is not None:
                r["acc"] = expected_accel(act["t_v"], act["v"], act["t_p"], act["q"])
        ref.append(r)

    if "_sp" in cmd and ref and ref[-1]["act"]["q"] is not None:         # accelerometer expected from the COMMANDED velocity (same formula as the references')
        t_a, f_a = expected_accel(cmd["_sp"][0], cmd["_sp"][1], ref[-1]["act"]["t_p"], ref[-1]["act"]["q"])
        for i, axis in enumerate("xyz"):
            if len(t_a):
                cmd["accelerometer " + axis] = ("expected from the set point velocity (commanded)", t_a, f_a[:, i])

    def make(title, unit, sensor, others, angle=False):
        """sensor = (label, t, y); others = one curve (label, t, y) or None per reference."""
        curves = [o if o is not None else ("no data", np.zeros(0), np.zeros(0)) for o in others]
        return panel(title, unit, sensor, curves[0], angle, c=curves[1] if len(curves) > 1 else None, cmd=cmd.get(title))

    names = " and ".join(r["name"] for r in ref)
    imu_t, acc = series(data, "/drone%d/magisros/imu/data" % k, ["linear_acceleration.%s" % a for a in "xyz"])
    _, gyro = series(data, "/drone%d/magisros/imu/data" % k, ["angular_velocity.%s" % a for a in "xyz"])
    imu = []
    for what, unit, meas, key, scale in (("accelerometer", "m/s^2", acc, "acc", 1.0), ("gyro", "deg/s", gyro, "gyro", RAD2DEG)):
        m = smooth(imu_t, meas) * scale if meas is not None else None
        for i, axis in enumerate("xyz"):
            sensor = ("drone IMU (0.1 s average)", imu_t, m[:, i]) if m is not None else ("drone IMU", np.zeros(0), np.zeros(0))
            others = [(("expected from " if key == "acc" else "") + r["name"], r[key][0], r[key][1][:, i] * scale)
                      if r[key][0] is not None and len(r[key][0]) else None for r in ref]
            imu.append(make("%s %s" % (what, axis), unit, sensor, others))
    # attitude, altitude, climb speed
    att_t, att = series(data, "/drone%d/magisros/attitude" % k, ["vector.x", "vector.y", "vector.z"])
    ps = []
    for i, axis in enumerate(("roll", "pitch", "yaw")):
        y = np.degrees(att[:, i]) if att is not None else None
        label = "drone flight controller"
        if axis == "yaw" and y is not None and ref[-1]["rpy"] is not None:       # its heading is magnetic: compare the changes
            off = _offset(att_t, y, ref[-1]["act"]["t_p"], ref[-1]["rpy"][:, 2], angle=True)
            if off is not None:
                y = wrap_deg(y - off)
                label += " (magnetic offset %.0f deg removed)" % (round(off) + 0.0)     # + 0.0: never "-0"
        sensor = (label, att_t, y) if y is not None else ("drone flight controller", np.zeros(0), np.zeros(0))
        others = [(r["name"], r["act"]["t_p"], r["rpy"][:, i]) if r["rpy"] is not None else None for r in ref]
        ps.append(make(axis, "deg", sensor, others, angle=True))
    alt_t, alt = series(data, "/drone%d/magisros/altitude" % k, ["altitude", "vario"])
    for i, (title, unit) in enumerate((("barometer altitude", "m"), ("climb speed (barometer + accelerometer)", "m/s"))):
        y = alt[:, i] if alt is not None else None
        label = "drone"
        if i == 0 and y is not None and ref[-1]["act"]["p"] is not None:         # the barometer is relative: same start as the reference
            off = _offset(alt_t, y, ref[-1]["act"]["t_p"], ref[-1]["act"]["p"][:, 2])
            if off is not None:
                y = y - off
                label += " (offset %.2f m removed at the start)" % (round(off, 2) + 0.0)
        sensor = (label, alt_t, y) if y is not None else ("drone", np.zeros(0), np.zeros(0))
        others = []
        for r in ref:
            a = r["act"]
            val, t = (a["p"], a["t_p"]) if i == 0 else (a["v"], a["t_v"])
            others.append((r["name"], t, val[:, 2]) if val is not None else None)
        ps.append(make(title, unit, sensor, others))
    bat_t, bat = series(data, "/drone%d/magisros/battery" % k, ["voltage"])
    battery = panel("battery voltage", "V", ("battery", bat_t, bat[:, 0]) if bat is not None else ("battery", np.zeros(0), np.zeros(0)),
                    (None, np.zeros(0), np.zeros(0)))
    return [("drone%d_imu.png" % k, "drone%d: accelerometer and gyro against %s" % (k, names), imu),
            ("drone%d_attitude_altitude.png" % k, "drone%d: the drone's attitude and barometer against %s" % (k, names), ps),
            ("drone%d_battery.png" % k, "drone%d: battery" % k, [battery])]


# ------------------------------------------------------------------------------------------------ the paths of all drones

DRONE_COLOURS = ("#1f6fd1", "#d62728", "#2ca02c", "#9467bd", "#8c564b", "#e377c2")
PLANES = (("x", "y", 0, 1), ("x", "z", 0, 2), ("y", "z", 1, 2))


def _cut(t, xyz, start, end, gap=0.5):
    """The positions between start and end, with a NaN where nothing came for a while (the line is broken there)."""
    if t is None or xyz is None:
        return np.zeros(0), np.zeros((0, 3))
    m = (t >= start) & (t <= end)
    t, xyz = t[m], np.asarray(xyz, float)[m]
    if len(t) > 1:
        j = np.where(np.diff(t) > gap)[0] + 1
        t = np.insert(t, j, t[j - 1] + 1e-3)
        xyz = np.insert(xyz, j, np.nan, axis=0)
    return t, xyz


def path_tracks(data, ids, actuals):
    """-> {drone: dict(cmd=(t, xyz), actual=[(name, t, xyz), ...])}. actuals(k) = [(name, data dict, case)], the last one is the reference."""
    out = {}
    for k in ids:
        t_c, cmd = series(data, "/drone%d/controller/tracking" % k, ["data[1]", "data[2]", "data[3]"])
        acts = []
        for name, d, case in actuals(k):
            a = get_actual(d, case, k)
            if a["p"] is not None:
                acts.append((name, a["t_p"], a["p"]))
        out[k] = dict(cmd=(t_c, cmd), actual=acts)
    return out


def draw_paths(path, suptitle, tracks, rows, every=2.0):
    """All drones in the XY, XZ and YZ planes: where each was (solid / dotted) and where it was told to be (dashed), one row of three graphs
    per time slice in rows = [(label, start, end)]. A thin grey line every `every` s joins the commanded and the real position of the same
    moment; circle = start, cross = end. -> False when there is nothing to draw."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    if not any(tr["actual"] for tr in tracks.values()):
        return False
    fig, axes = plt.subplots(len(rows), 3, figsize=(18, 5.6 * len(rows) + 1.0), squeeze=False)
    names = []
    for r, (label, start, end) in enumerate(rows):
        for i, (k, tr) in enumerate(sorted(tracks.items())):
            colour = DRONE_COLOURS[(k - 1) % len(DRONE_COLOURS)]
            t_c, cmd = _cut(tr["cmd"][0], tr["cmd"][1], start, end)
            for j, (name, t_a, p_a) in enumerate(tr["actual"]):
                if name not in names:
                    names.append(name)
                last = j == len(tr["actual"]) - 1
                t, p = _cut(t_a, p_a, start, end)
                if not len(t):
                    continue
                for c, (_, _, u, v) in enumerate(PLANES):
                    ax = axes[r][c]
                    ax.plot(p[:, u], p[:, v], "-" if last else ":", color=colour, lw=1.4 if last else 1.2, alpha=1.0 if last else 0.85)
                    if last:
                        ok = np.where(np.isfinite(p[:, u]))[0]
                        if len(ok):
                            ax.plot(p[ok[0], u], p[ok[0], v], "o", color=colour, ms=7, mfc="white")
                            ax.plot(p[ok[-1], u], p[ok[-1], v], "X", color=colour, ms=8)
                            ax.annotate("drone%d" % k, (p[ok[0], u], p[ok[0], v]), fontsize=8, color=colour, xytext=(5, 5), textcoords="offset points")
                if last and len(t_c):                           # join "told" and "was" of the same moment
                    moments = np.arange(math.ceil(np.nanmin(t_c) / every) * every, np.nanmax(t_c) + 1e-9, every)
                    for m in moments:
                        near = np.nanargmin(np.abs(t_c - m))
                        if abs(t_c[near] - m) > 0.3 or not np.isfinite(cmd[near]).all():
                            continue
                        here = np.array([resample(t, p[:, n], [t_c[near]])[0] for n in range(3)])
                        if not np.isfinite(here).all():
                            continue
                        for c, (_, _, u, v) in enumerate(PLANES):
                            axes[r][c].plot([cmd[near, u], here[u]], [cmd[near, v], here[v]], "-", color="#888888", lw=0.7)
                            axes[r][c].plot(cmd[near, u], cmd[near, v], ".", color=colour, ms=5)
                            axes[r][c].plot(here[u], here[v], ".", color="#444444", ms=3.5)
            if len(t_c):
                for c, (_, _, u, v) in enumerate(PLANES):
                    axes[r][c].plot(cmd[:, u], cmd[:, v], "--", color=colour, lw=1.1, alpha=0.9)
        for c, (a, b, _, _) in enumerate(PLANES):
            ax = axes[r][c]
            ax.set_title("%s   %s%s plane" % (label, a.upper(), b.upper()), fontsize=10, loc="left")
            ax.set_xlabel(a + " [m]", fontsize=8)
            ax.set_ylabel(b + " [m]", fontsize=8)
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            ax.margins(0.12)
            ax.set_aspect("equal", adjustable="datalim")
    styles = [("--", "commanded (high level set point)")]
    styles += [("-" if n == names[-1] else ":", "actual: %s" % n) for n in names]
    handles = [Line2D([], [], ls=ls, color="#333333", label=t) for ls, t in styles]
    handles.append(Line2D([], [], color="#888888", lw=0.7, marker=".", label="same moment, every %.0f s" % every))
    height = fig.get_size_inches()[1]
    fig.legend(handles=handles, loc="upper right", fontsize=9, ncol=len(handles), frameon=False)
    fig.suptitle(suptitle, fontsize=11, x=0.01, y=1 - 0.12 / height, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.75 / height))
    fig.savefig(path, dpi=95)
    plt.close(fig)
    return True


def path_rows(phases, ids):
    """(whole flight, [one row per flying phase of the first drone that flew]) as (label, start, end)."""
    windows = [w for w in (flight_window(phases[k]) for k in ids) if w]
    whole = ("whole flight", min(w[0] for w in windows), max(w[1] for w in windows)) if windows else ("whole recording", -1e9, 1e9)
    for k in ids:
        flying = [p for p in phases[k] if p["state"] in FLYING]
        if flying:
            return whole, [(p["name"], p["start"], p["end"]) for p in flying]
    return whole, []


# ------------------------------------------------------------------------------------------------ tracking in a wave

def fit_circle(x, y):
    """Least squares circle through the points -> (cx, cy, radius)."""
    mx, my = np.mean(x), np.mean(y)
    u, v = x - mx, y - my
    A = np.column_stack([u, v, np.ones(len(u))])
    a, b, c = np.linalg.lstsq(A, u ** 2 + v ** 2, rcond=None)[0]
    return mx + a / 2, my + b / 2, math.sqrt(max(c + (a / 2) ** 2 + (b / 2) ** 2, 0.0))


def time_delay(t_c, cols_c, t_a, cols_a, longest=1.2):
    """-> seconds the actual curves run behind the commanded ones: the shift that fits them best (a constant offset does not count)."""
    best = (None, np.inf)
    for tau in np.arange(-0.3, longest + 1e-9, 0.01):
        err, n = 0.0, 0
        for c, a in zip(cols_c, cols_a):
            d = a - resample(t_c, c, t_a - tau)
            d = d[np.isfinite(d)]
            if len(d) > 10:
                err += float(np.sum((d - d.mean()) ** 2))
                n += len(d)
        if n and err / n < best[1]:
            best = (float(tau), err / n)
    return best[0]


def wave_tracking(t_c, cmd, t_a, act):
    """How well ONE wave of ONE drone was followed. t_c, cmd (N,3): set points of the wave; t_a, act (M,3): where it really was.
    -> dict(kind 'circle' | 'up-down' | None, window (start, end) of the steady part, numbers {name: value})."""
    ok = np.isfinite(cmd).all(axis=1)
    t_c, cmd = t_c[ok], cmd[ok]
    ok = np.isfinite(act).all(axis=1)
    t_a, act = t_a[ok], act[ok]
    if len(t_c) < 10 or len(t_a) < 10:
        return dict(kind=None)
    circle = max(np.ptp(cmd[:, 0]), np.ptp(cmd[:, 1])) > 0.1
    height = np.ptp(cmd[:, 2]) > 0.05
    if not circle and not height:
        return dict(kind=None)
    n = {}
    if circle:
        cx, cy, r = fit_circle(cmd[:, 0], cmd[:, 1])
        angle = np.unwrap(np.arctan2(cmd[:, 1] - cy, cmd[:, 0] - cx))
        speed = np.abs(smooth(t_c, derivative(t_c, angle), 0.5))
        fast = np.where(speed >= 0.95 * np.nanpercentile(speed, 98))[0]         # the part flown at full speed
    def span(idx):
        """first to last of these set points; too short: the whole wave"""
        a, b = (t_c[idx[0]], t_c[idx[-1]]) if len(idx) > 1 else (t_c[0], t_c[-1])
        return (a, b) if b - a >= 2.0 else (t_c[0], t_c[-1])

    if height:                                          # the up-down has its own steady part: first to last full-size swing
        swing = np.abs(cmd[:, 2] - cmd[0, 2])
        z_start, z_end = span(np.where(swing >= 0.97 * np.max(swing))[0])
    start, end = span(fast) if circle else (z_start, z_end)
    m = (t_a >= start) & (t_a <= end)
    if m.sum() < 10:
        return dict(kind=None)
    t, p = t_a[m], act[m]
    sp = np.column_stack([resample(t_c, cmd[:, i], t) for i in range(3)])
    d = p - sp
    d = d[np.isfinite(d).all(axis=1)]
    if circle:
        off = np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r
        fx, fy, fr = fit_circle(p[:, 0], p[:, 1])
        half = np.ptp(np.unwrap(np.arctan2(p[:, 1] - fy, p[:, 0] - fx))) >= math.pi
        n["radius commanded [cm]"] = 100 * r
        n["radius flown [cm]"] = 100 * (fr if half else r + np.mean(off))
        if half:
            n["centre shift x [cm]"] = 100 * (fx - cx)
            n["centre shift y [cm]"] = 100 * (fy - cy)
        n["distance from the circle rms [cm]"] = 100 * math.sqrt(np.mean(off ** 2))
        n["distance from the circle max [cm]"] = 100 * np.max(np.abs(off))
        n["delay [s]"] = time_delay(t_c, [cmd[:, 0], cmd[:, 1]], t, [p[:, 0], p[:, 1]])
        n["error to the set point xy rms [cm]"] = 100 * math.sqrt(np.mean(np.sum(d[:, :2] ** 2, axis=1)))
    else:
        side = np.hypot(d[:, 0], d[:, 1])
        n["sideways error rms [cm]"] = 100 * math.sqrt(np.mean(side ** 2))
        n["sideways error max [cm]"] = 100 * np.max(side)
    if height:
        mz = (t_a >= z_start) & (t_a <= z_end)
        t, p = t_a[mz], act[mz]
        d = p - np.column_stack([resample(t_c, cmd[:, i], t) for i in range(3)])
        d = d[np.isfinite(d).all(axis=1)]
        if len(d) < 10:
            return dict(kind=None)
        tau = time_delay(t_c, [cmd[:, 2]], t, [p[:, 2]])
        want = resample(t_c, cmd[:, 2], t - (tau or 0.0))
        have = np.isfinite(want)
        w, a = want[have] - np.mean(want[have]), p[have, 2] - np.mean(p[have, 2])
        gain = float(np.dot(a, w) / np.dot(w, w)) if np.dot(w, w) > 0 else float("nan")
        size = (np.nanpercentile(cmd[:, 2], 99.5) - np.nanpercentile(cmd[:, 2], 0.5)) / 2
        n["up-down commanded +- [cm]"] = 100 * size
        n["up-down reached +- [cm]"] = 100 * size * gain
        n["up-down reached [% of commanded]"] = 100 * gain
        n["height delay [s]"] = tau
    n["height error mean [cm]"] = 100 * np.mean(d[:, 2])
    n["height error rms [cm]"] = 100 * math.sqrt(np.mean(d[:, 2] ** 2))
    return dict(kind="circle" if circle else "up-down", window=(start, end), numbers=n, centre=(cx, cy, r) if circle else None)


def wave_figure(path, k, phases, t_c, cmd, actuals):
    """droneK_wave.png: one row per WAVE phase: top view, distance from the circle (or from the set point), height, and the numbers of the
    steady part (shaded). actuals = [(name, t, xyz)]. -> text lines for summary.txt, [] when there was no wave with a moving set point."""
    waves = []
    for ph in phases:
        if ph["state"] != "WAVE" or cmd is None:
            continue
        tc, c = _cut(t_c, cmd, ph["start"], ph["end"], gap=1e9)
        got = []
        for name, t_a, p_a in actuals:
            ta, a = _cut(t_a, p_a, ph["start"], ph["end"], gap=1e9)
            if len(ta):
                r = wave_tracking(tc, c, ta, a)
                if r["kind"]:
                    got.append((name, ta, a, r))
        if got:
            waves.append((ph, tc, c, got))
    if not waves:
        return []
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(waves), 4, figsize=(21, 4.8 * len(waves) + 0.8), squeeze=False,
                             gridspec_kw=dict(width_ratios=[1, 1.25, 1.25, 0.9]))
    lines = []
    colours = ("#1f6fd1", "#ff7f0e")
    for row, (ph, tc, c, got) in enumerate(waves):
        top, dist, high, text = axes[row]
        circle = got[-1][3]["kind"] == "circle"
        top.plot(c[:, 0], c[:, 1], "k--", lw=1.2, label="commanded")
        high.plot(tc, c[:, 2], "k--", lw=1.2, label="commanded")
        if circle:
            cx, cy, r = got[-1][3]["centre"]
            top.plot(cx, cy, "k+", ms=9)
            dist.axhline(0.0, color="k", ls="--", lw=1.2)
        for i, (name, ta, a, res) in enumerate(got):
            colour = colours[i % len(colours)]
            top.plot(a[:, 0], a[:, 1], color=colour, lw=1.2, label=name)
            high.plot(ta, a[:, 2], color=colour, lw=1.2, label=name)
            if circle:
                off = np.hypot(a[:, 0] - res["centre"][0], a[:, 1] - res["centre"][1]) - res["centre"][2]
            else:
                off = np.hypot(a[:, 0] - resample(tc, c[:, 0], ta), a[:, 1] - resample(tc, c[:, 1], ta))
            dist.plot(ta, 100 * off, color=colour, lw=1.2, label=name)
        for ax in (dist, high):
            ax.axvspan(*got[-1][3]["window"], color="#4caf50", alpha=0.10)
            ax.set_xlabel("time [s]", fontsize=8)
        what = got[-1][3]["kind"] if not (circle and "up-down reached +- [cm]" in got[-1][3]["numbers"]) else "circle with up-down"
        top.set_title("%s: %s, top view [m]" % (ph["name"], what), fontsize=10, loc="left")
        top.set_aspect("equal", adjustable="datalim")
        top.margins(0.15)
        dist.set_title("outside (+) / inside (-) the commanded circle [cm]" if circle else "sideways distance from the set point [cm]",
                       fontsize=10, loc="left")
        high.set_title("height z [m]", fontsize=10, loc="left")
        for ax in (top, dist, high):
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
        top.legend(fontsize=8, loc="upper right")
        block = []
        for name, _, _, res in got:
            block.append("%s  (steady part %.1f-%.1f s)" % (name, res["window"][0], res["window"][1]))
            block += ["  %-33s %8s" % (key, "-" if v is None else "%.2f" % v) for key, v in res["numbers"].items()]
        text.axis("off")
        text.text(0.0, 1.0, "\n".join(block), family="monospace", fontsize=8.5, va="top", transform=text.transAxes)
        lines += ["drone%d %s: %s" % (k, ph["name"], what)] + block + [""]
    height = fig.get_size_inches()[1]
    fig.suptitle("drone%d: how it followed each wave (green = the steady part the numbers are taken from)" % k, fontsize=11, x=0.01,
                 y=1 - 0.12 / height, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.45 / height))
    fig.savefig(path, dpi=90)
    plt.close(fig)
    return lines


def _sine_fit(t, z, w):
    """z ~ amp sin(w t + phase) + offset + slope t -> (amp, phase rad)"""
    A = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones(len(t)), t - np.mean(t)])
    a, b, _, _ = np.linalg.lstsq(A, z, rcond=None)[0]
    return math.hypot(a, b), math.atan2(b, a)


def _height_lag(tc, zc, ta, za, max_lag):
    """delay [s] and gain of the measured height against its set point over the whole wave: the shift of the set point
    that fits the measured height best (rms), each with its mean removed. Robust where a sine fit over a part of one
    slow period is not."""
    tg = np.arange(max(tc[0], ta[0]), min(tc[-1], ta[-1]), 0.02)
    if len(tg) < 50:
        return float("nan"), float("nan")
    c = np.interp(tg, tc, zc)
    c = c - np.mean(c)
    a = np.interp(tg, ta, za)
    a = a - np.mean(a)
    best = (float("nan"), np.inf, float("nan"))
    for lag in np.arange(-max_lag, max_lag + 1e-9, 0.02):
        m = (tg - lag >= tg[0]) & (tg - lag <= tg[-1])
        if m.sum() < 0.5 * len(tg):
            continue
        s = np.interp(tg[m] - lag, tg, c)
        gain = float(np.dot(a[m], s) / max(np.dot(s, s), 1e-12))
        e = float(np.mean((a[m] - s) ** 2))
        if e < best[1]:
            best = (float(lag), e, gain)
    return best[0], best[2]


def _bob_frequency(t, z):
    """rad/s of the bobbing in these set points: the frequency whose sine leaves the smallest residual (coarse, then fine)"""
    def resid(w):
        A = np.column_stack([np.sin(w * t), np.cos(w * t), np.ones(len(t)), t - np.mean(t)])
        x = np.linalg.lstsq(A, z, rcond=None)[0]
        return float(np.sum((z - A @ x) ** 2))
    grid = np.arange(0.05, 3.0, 0.01)
    w0 = grid[int(np.argmin([resid(w) for w in grid]))]
    fine = np.arange(max(0.02, w0 - 0.01), w0 + 0.01, 0.0002)
    return float(fine[int(np.argmin([resid(w) for w in fine]))])


def ring_wave_figure(path, ids, phases, tracks):
    """swarm_ring_wave.png: every circular WAVE of the swarm (all drones together): the ring's turning speed (set point vs measured),
    each drone's distance from the ring centre, and the bobbing phase of each drone around the ring (set point vs measured, and the
    neighbour differences). -> text lines for summary.txt, [] when no circular wave was flown."""
    waves = []
    for ph in phases.get(ids[0], []) if ids else []:
        if ph["state"] != "WAVE":
            continue
        per = []
        for k in ids:
            tc, c = tracks[k]["cmd"] if tracks[k]["cmd"][1] is not None else (None, None)
            if c is None or not tracks[k]["actual"]:
                continue
            tc, c = _cut(tc, c, ph["start"], ph["end"], gap=1e9)
            name, ta, pa = tracks[k]["actual"][-1]
            ta, a = _cut(ta, pa, ph["start"], ph["end"], gap=1e9)
            okc, oka = np.isfinite(c).all(axis=1), np.isfinite(a).all(axis=1)
            tc, c, ta, a = tc[okc], c[okc], ta[oka], a[oka]
            if len(tc) > 20 and len(ta) > 20 and max(np.ptp(c[:, 0]), np.ptp(c[:, 1])) > 0.1:
                per.append((k, name, tc, c, ta, a))
        if len(per) >= 2:
            waves.append((ph, per))
    if not waves:
        return []
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(len(waves), 4, figsize=(22, 4.8 * len(waves) + 0.8), squeeze=False,
                             gridspec_kw=dict(width_ratios=[1.25, 1.25, 1.0, 0.9]))
    colours = plt.rcParams["axes.prop_cycle"].by_key()["color"]
    lines = []
    for row, (ph, per) in enumerate(waves):
        sp_ax, rad_ax, ph_ax, text = axes[row]
        # the ring: centre and radius of all set points together
        allc = np.vstack([c for _, _, _, c, _, _ in per])
        cx, cy, _ = fit_circle(allc[:, 0], allc[:, 1])
        block, w_cmd_all, rows_ph = [], [], []
        t_ref = per[0][2][0]
        # the full-amplitude part of the bobbing, common to all drones: where every set point swings to >= 97 % of its largest swing
        z_lo, z_hi = -np.inf, np.inf
        for _, _, tc, c, _, _ in per:
            zc = c[:, 2] - np.median(c[:, 2])
            if np.ptp(zc) > 0.05:
                full = np.where(np.abs(zc) >= 0.97 * np.max(np.abs(zc)))[0]
                z_lo, z_hi = max(z_lo, tc[full[0]]), min(z_hi, tc[full[-1]])
        bob = np.isfinite(z_lo) and z_hi - z_lo > 1.0
        wz = None
        if bob:
            tc0, c0 = per[0][2], per[0][3]
            mz = (tc0 >= z_lo) & (tc0 <= z_hi)
            wz = _bob_frequency(tc0[mz] - t_ref, c0[mz, 2])
        for i, (k, name, tc, c, ta, a) in enumerate(per):
            col = colours[i % len(colours)]
            ang_c = np.unwrap(np.arctan2(c[:, 1] - cy, c[:, 0] - cx))
            ang_a = np.unwrap(np.arctan2(a[:, 1] - cy, a[:, 0] - cx))
            w_c = smooth(tc, derivative(tc, ang_c), 0.3)
            w_a = smooth(ta, derivative(ta, ang_a), 0.5)
            sp_ax.plot(tc, w_c, "--", color=col, lw=1.0)
            sp_ax.plot(ta, w_a, color=col, lw=1.2, label="drone%d (%s)" % (k, name))
            r_c = np.hypot(c[:, 0] - cx, c[:, 1] - cy)
            r_a = np.hypot(a[:, 0] - cx, a[:, 1] - cy)
            rad_ax.plot(tc, 100 * r_c, "--", color=col, lw=1.0)
            rad_ax.plot(ta, 100 * r_a, color=col, lw=1.2, label="drone%d" % k)
            # steady part: the set point turns at >= 95 % of its top speed
            top = np.nanpercentile(np.abs(w_c), 98)
            fast = np.where(np.abs(w_c) >= 0.95 * top)[0]
            lo, hi = (tc[fast[0]], tc[fast[-1]]) if len(fast) > 1 and tc[fast[-1]] - tc[fast[0]] > 1.0 else (tc[0], tc[-1])
            mc, ma = (tc >= lo) & (tc <= hi), (ta >= lo) & (ta <= hi)
            # mean turning speed over the steady part: angle turned / time (robust to the wobble around the ring)
            w_cmd = float((ang_c[mc][-1] - ang_c[mc][0]) / (tc[mc][-1] - tc[mc][0])) if mc.sum() > 10 else float("nan")
            w_act = float((ang_a[ma][-1] - ang_a[ma][0]) / (ta[ma][-1] - ta[ma][0])) if ma.sum() > 10 else float("nan")
            w_cmd_all.append(w_cmd)
            rc, ra = float(np.median(r_c[mc])), float(np.mean(r_a[ma])) if ma.sum() > 10 else float("nan")
            # bobbing: frequency from the set points, then amplitude and phase of set point and measured over the whole wave
            if wz:   # set point: amplitude and phase in the full-amplitude part (a pure sine there, exact);
                # measured: the set point's phase minus the measured delay x frequency, and its amplitude x the measured gain, both
                # over the WHOLE wave (a sine fit of the measured height over the few seconds every drone is at full amplitude
                # -- a third of one 16 s period -- is badly conditioned and gave random phases and 80-320 % amplitudes)
                bc = (tc >= z_lo) & (tc <= z_hi)
                amp_c, phase_c = _sine_fit(tc[bc] - t_ref, c[bc, 2], wz)
                lag, gain = _height_lag(tc, c[:, 2], ta, a[:, 2], min(0.5 * math.pi / wz, 4.0))
                amp_a, phase_a = amp_c * gain, phase_c - wz * lag
                rows_ph.append((k, i, phase_c, phase_a, amp_c, amp_a, wz, float(np.mean(ang_c[:5]))))
            block.append("drone%d (%s, steady %.1f-%.1f s)" % (k, name, lo, hi))
            block.append("  ring speed commanded [rad/s]   %8.3f" % w_cmd)
            block.append("  ring speed flown [rad/s]       %8.3f" % w_act)
            block.append("  radius commanded [cm]          %8.2f" % (100 * rc))
            block.append("  radius flown [cm]              %8.2f" % (100 * ra))
            if wz:
                block.append("  bob amplitude cmd / flown [cm] %5.1f / %4.1f (%.0f %%)" % (100 * amp_c, 100 * amp_a, 100 * amp_a / amp_c if amp_c else float("nan")))
        # phases around the ring, in ring order (start angle), relative to the first drone
        if rows_ph:
            rows_ph.sort(key=lambda r_: r_[7])
            wz = rows_ph[0][6]
            ref_c, ref_a = rows_ph[0][2], rows_ph[0][3]
            xs = np.arange(len(rows_ph))
            rel_c = [float(wrap_deg(math.degrees(r_[2] - ref_c))) for r_ in rows_ph]
            rel_a = [float(wrap_deg(math.degrees(r_[3] - ref_a))) for r_ in rows_ph]
            ph_ax.plot(xs, rel_c, "k--o", label="set point")
            ph_ax.plot(xs, rel_a, "o-", color="#d62728", label="flown")
            ph_ax.set_xticks(xs)
            ph_ax.set_xticklabels(["drone%d" % r_[0] for r_ in rows_ph])
            ph_ax.set_ylabel("bob phase vs the first drone [deg]")
            ph_ax.set_title("bobbing phase around the ring (%.3f rad/s, period %.1f s)" % (wz, 2 * math.pi / wz), fontsize=10, loc="left")
            ph_ax.legend(fontsize=8)
            block.append("bobbing %.3f rad/s (period %.1f s), full amplitude %.1f-%.1f s; phase step to the next drone round the ring,"
                         " set point / flown [deg]:" % (wz, 2 * math.pi / wz, z_lo, z_hi))
            n = len(rows_ph)
            for j in range(n):
                a_, b_ = rows_ph[j], rows_ph[(j + 1) % n]
                dc = float(wrap_deg(math.degrees(a_[2] - b_[2])))
                da = float(wrap_deg(math.degrees(a_[3] - b_[3])))
                block.append("  drone%d -> drone%d  %7.1f / %7.1f   (error %+.1f)" % (a_[0], b_[0], dc, da, float(wrap_deg(da - dc))))
        if w_cmd_all:
            ratio = (rows_ph[0][6] / np.median(w_cmd_all)) if rows_ph else float("nan")
            block.insert(0, "ring speed %.3f rad/s (%.1f s per lap), bobbing / ring speed = %.2f" % (np.median(w_cmd_all), 2 * math.pi / abs(np.median(w_cmd_all)), ratio))
        sp_ax.set_title("%s: ring turning speed [rad/s] (dashed = set point)" % ph["name"], fontsize=10, loc="left")
        rad_ax.set_title("distance from the ring centre [cm] (dashed = set point)", fontsize=10, loc="left")
        for ax in (sp_ax, rad_ax, ph_ax):
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
        sp_ax.legend(fontsize=8, loc="lower center")
        for ax in (sp_ax, rad_ax):
            ax.set_xlabel("time [s]", fontsize=8)
        text.axis("off")
        text.text(0.0, 1.0, "\n".join(block), family="monospace", fontsize=8, va="top", transform=text.transAxes)
        lines += ["%s (whole swarm)" % ph["name"]] + block + [""]
    height = fig.get_size_inches()[1]
    fig.suptitle("circular waves of the swarm: ring speed, radius and bobbing phase", fontsize=11, x=0.01, y=1 - 0.12 / height, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 1 - 0.45 / height))
    fig.savefig(path, dpi=90)
    plt.close(fig)
    return lines


# ------------------------------------------------------------------------------------------------ average lap of a circular wave

MEAN_LAP_BINS = 72          # 5 deg of ring angle per bin
MEAN_LAP_PLANES = (("XY", 0, 1), ("YZ", 1, 2), ("ZX", 0, 2))   # (name, horizontal axis, vertical axis); ZX: x across, z up


def mean_lap(tc, c, ta, a, bins=MEAN_LAP_BINS):
    """The AVERAGE lap of one drone in a circular wave, commanded and actual. tc, c (N,3): set points; ta, a (M,3): where it was.
    Only the steady part (full ring speed, so full bobbing amplitude) and only WHOLE laps of it are used. Every sample goes into the bin of
    its OWN angle round the commanded ring centre (lap position 0 = the commanded position at the start of the steady part, in the turning
    direction), and each bin is the mean of all laps. -> None when this is no circle, else dict(cmd, act (bins+1, 3) closed loops with NaN
    in empty bins, laps, whole (bool), window, centre, radius, numbers {name: value}, notes [text])."""
    okc, oka = np.isfinite(c).all(axis=1), np.isfinite(a).all(axis=1)
    tc, c, ta, a = tc[okc], c[okc], ta[oka], a[oka]
    if len(tc) < 20 or len(ta) < 20 or max(np.ptp(c[:, 0]), np.ptp(c[:, 1])) <= 0.1:
        return None
    cx, cy, r = fit_circle(c[:, 0], c[:, 1])
    th = np.unwrap(np.arctan2(c[:, 1] - cy, c[:, 0] - cx))
    if abs(th[-1] - th[0]) < math.pi:                       # not even half a turn: no lap to average
        return None
    speed = np.abs(smooth(tc, derivative(tc, th), 0.5))
    fast = np.where(speed >= 0.95 * np.nanpercentile(speed, 98))[0]
    i0, i1 = (fast[0], fast[-1]) if len(fast) > 1 else (0, len(tc) - 1)
    direction = 1.0 if th[i1] >= th[i0] else -1.0
    turned = direction * (th[i0:i1 + 1] - th[i0])
    laps = int(math.floor(turned[-1] / (2 * math.pi) + 1e-6))
    notes = []
    if laps >= 1:                                           # whole laps only: every part of the ring counted equally often
        i1 = i0 + int(np.searchsorted(turned, laps * 2 * math.pi))
        i1 = min(i1, len(tc) - 1)
    else:
        notes.append("the steady part is less than one lap (%.0f deg): this is not a full average" % (turned[-1] * RAD2DEG))
    t0, t1 = tc[i0], tc[i1]
    ref = th[i0]

    def lap_bins(t, p):
        m = (t >= t0) & (t <= t1)
        p = p[m]
        u = np.mod(direction * (np.arctan2(p[:, 1] - cy, p[:, 0] - cx) - ref), 2 * math.pi)
        b = np.minimum((u / (2 * math.pi) * bins).astype(int), bins - 1)
        mean = np.full((bins, 3), np.nan)
        spread = np.full(bins, np.nan)
        count = np.bincount(b, minlength=bins)
        for j in np.where(count > 0)[0]:
            q = p[b == j]
            mean[j] = q.mean(axis=0)
            spread[j] = math.sqrt(np.mean(np.sum((q - mean[j]) ** 2, axis=1)))
        return mean, spread, count

    mc, sc, nc = lap_bins(tc, c)
    ma, sa, na = lap_bins(ta, a)
    both = np.isfinite(mc).all(axis=1) & np.isfinite(ma).all(axis=1)
    if both.sum() < bins // 3:
        return None
    d = ma[both] - mc[both]
    radial = np.hypot(ma[both, 0] - cx, ma[both, 1] - cy) - np.hypot(mc[both, 0] - cx, mc[both, 1] - cy)
    n = {"laps averaged": laps if laps >= 1 else round(turned[-1] / (2 * math.pi), 2),
         "steady part [s]": "%.1f to %.1f" % (t0, t1),
         "average paths apart, 3D rms [cm]": 100 * math.sqrt(np.mean(np.sum(d ** 2, axis=1))),
         "average paths apart, 3D max [cm]": 100 * np.max(np.linalg.norm(d, axis=1)),
         "average radius error rms [cm]": 100 * math.sqrt(np.mean(radial ** 2)),
         "average height error rms [cm]": 100 * math.sqrt(np.mean(d[:, 2] ** 2)),
         }
    if laps >= 2 and (na > 1).any():                        # how much the laps differ from each other (needs 2 or more laps)
        n["lap-to-lap spread of the actual path, rms [cm]"] = 100 * math.sqrt(np.nanmean(sa[na > 1] ** 2))
    # the commanded height must repeat every lap, else (k N/2 not a whole number) the average of the set points is smeared out
    z_size = np.ptp(c[(tc >= t0) & (tc <= t1), 2])
    if laps >= 2 and z_size > 0.02 and np.nanmax(sc) > 0.25 * z_size:
        notes.append("the commanded height does not repeat every lap (k N/2 is not a whole number?): the up-down of the average lap is "
                     "smeared out; the average is still the mean over the laps")
    close = lambda m: np.vstack([m, m[:1]])
    return dict(cmd=close(mc), act=close(ma), laps=laps, whole=laps >= 1, window=(t0, t1), centre=(cx, cy), radius=r, numbers=n, notes=notes)


def mean_lap_figure(path, ids, phases, tracks):
    """swarm_wave_mean_lap[_N].png: for every circular WAVE (the swarm ring or one drone alone), the AVERAGE lap of every drone in it,
    actual (solid, the drone's colour) against commanded (dashed black), in the XY, YZ and ZX planes: one row per drone. Instead of every
    lap drawn on top of each other, the laps of the steady part are averaged at each ring angle (mean_lap). -> [(file, text lines)]."""
    found = []                                              # (start, end, drone, name, result)
    for k in ids:
        tc, c = tracks[k]["cmd"]
        if c is None or not tracks[k]["actual"]:
            continue
        name, ta, pa = tracks[k]["actual"][-1]
        for ph in phases.get(k, []):
            if ph["state"] != "WAVE":
                continue
            t1, c1 = _cut(tc, c, ph["start"], ph["end"], gap=1e9)
            t2, a2 = _cut(ta, pa, ph["start"], ph["end"], gap=1e9)
            res = mean_lap(t1, c1, t2, a2)
            if res:
                found.append((ph["start"], ph["end"], k, name, res))
    if not found:
        return []
    waves = []                                              # the drones of one wave started it together
    for item in sorted(found, key=lambda x: x[0]):
        if waves and abs(item[0] - waves[-1][0][0]) < 2.0:
            waves[-1].append(item)
        else:
            waves.append([item])
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    out = []
    base, ext = os.path.splitext(path)
    for w, wave in enumerate(waves, 1):
        file = path if len(waves) == 1 else "%s_%d%s" % (base, w, ext)
        fig, axes = plt.subplots(len(wave), 4, figsize=(23, 5.0 * len(wave) + 1.1), squeeze=False,
                                 gridspec_kw=dict(width_ratios=[1.0, 1.25, 1.25, 1.35]))
        lines = []
        for row, (start, end, k, name, res) in enumerate(wave):
            colour = DRONE_COLOURS[(k - 1) % len(DRONE_COLOURS)]
            n = res["numbers"]
            for col, (plane, u, v) in enumerate(MEAN_LAP_PLANES):
                ax = axes[row][col]
                ax.plot(res["cmd"][:, u], res["cmd"][:, v], "--", color="#111111", lw=1.4)
                ax.plot(res["act"][:, u], res["act"][:, v], "-", color=colour, lw=2.0)
                for p, mfc in ((res["cmd"], "white"), (res["act"], colour)):   # lap position 0, and which way it goes
                    ok = np.where(np.isfinite(p).all(axis=1))[0]
                    if len(ok) > 3:
                        ax.plot(p[ok[0], u], p[ok[0], v], "o", color=colour if mfc != "white" else "#111111", mfc=mfc, ms=7)
                        j = ok[min(3, len(ok) - 1)]
                        ax.annotate("", xy=(p[j, u], p[j, v]), xytext=(p[ok[0], u], p[ok[0], v]),
                                    arrowprops=dict(arrowstyle="->", color=colour if mfc != "white" else "#111111", lw=1.2))
                if plane == "XY":
                    ax.plot(*res["centre"], "+", color="#888888", ms=10)
                    ax.set_aspect("equal", adjustable="datalim")
                a_name, b_name = "xyz"[u], "xyz"[v]
                ax.set_xlabel("%s [m]" % a_name, fontsize=8)
                ax.set_ylabel("%s [m]%s" % (b_name, "" if plane == "XY" else "   (z stretched)"), fontsize=8)
                ax.grid(True, alpha=0.3)
                ax.tick_params(labelsize=8)
                ax.margins(0.08)
                title = "drone%d   %s plane" % (k, plane)
                if col == 0:
                    title += "   (%s lap%s averaged)" % (n["laps averaged"], "" if n["laps averaged"] == 1 else "s")
                elif col == 1:
                    title += "   apart: %.1f cm rms, %.1f max" % (n["average paths apart, 3D rms [cm]"], n["average paths apart, 3D max [cm]"])
                else:
                    title += "   radius %.1f / height %.1f cm rms" % (n["average radius error rms [cm]"], n["average height error rms [cm]"])
                ax.set_title(title, fontsize=9.5, loc="left")
            # the lap unrolled: height against the position round the ring, ONE curve each (in YZ / ZX the near and the far half of the
            # ring lie on top of each other, so one lap looks like two crossing sines there)
            ax = axes[row][3]
            deg = np.arange(MEAN_LAP_BINS + 1) * 360.0 / MEAN_LAP_BINS
            ax.plot(deg, res["cmd"][:, 2], "--", color="#111111", lw=1.4)
            ax.plot(deg, res["act"][:, 2], "-", color=colour, lw=2.0)
            ax.set_xlim(0, 360)
            ax.set_xticks(range(0, 361, 45))
            ax.set_xlabel("position round the ring [deg]  (0 = lap start, in the turning direction)", fontsize=8)
            ax.set_ylabel("z [m]", fontsize=8)
            ax.grid(True, alpha=0.3)
            ax.tick_params(labelsize=8)
            ax.set_title("drone%d   height over ONE lap, unrolled" % k, fontsize=9.5, loc="left")
            if res["notes"]:
                axes[row][0].text(0.01, 0.01, "\n".join(res["notes"]), transform=axes[row][0].transAxes, fontsize=7, color="#b00000",
                                  va="bottom", wrap=True)
            lines.append("   drone%d (%s): %s" % (k, name, ", ".join(
                "%s %s" % (key, ("%.1f" % val) if isinstance(val, float) else val) for key, val in n.items())))
            lines += ["      NOTE %s" % t for t in res["notes"]]
        handles = [Line2D([], [], ls="--", color="#111111", label="commanded, average lap"),
                   Line2D([], [], ls="-", color="#555555", lw=2.0, label="actual (%s), average lap" % wave[0][3]),
                   Line2D([], [], ls="", marker="o", color="#555555", label="lap position 0 (start of the steady part), arrow = direction")]
        height = fig.get_size_inches()[1]
        fig.legend(handles=handles, loc="upper right", fontsize=9, ncol=3, frameon=False, bbox_to_anchor=(1.0, 1 - 0.32 / height))
        fig.suptitle("circular wave %s at %.1f s: the AVERAGE lap of the steady part (all whole laps averaged at each ring angle)"
                     % (w if len(waves) > 1 else "", wave[0][0]), fontsize=11, x=0.01, y=1 - 0.12 / height, ha="left")
        fig.tight_layout(rect=(0, 0, 1, 1 - 0.75 / height))
        fig.savefig(file, dpi=95)
        plt.close(fig)
        out.append((file, lines))
    return out


# ------------------------------------------------------------------------------------------------ main

def separation_settings(run):
    """(drone_diameter, min_gap, where they come from) of the planner the test was flown with (saved with the test), else today's file."""
    saved = sorted(glob.glob(os.path.join(run, "params", "*", "high_level_controller.yaml")))
    with open(saved[-1] if saved else HIGH_LEVEL_YAML) as f:
        planner = yaml.safe_load(f)["swarm_control_node"]["ros__parameters"]["planner"]
    note = "saved with the test" if saved else "NOT SAVED with this test: today's high_level_controller.yaml"
    return float(planner["drone_diameter"]), float(planner["min_gap"]), note


def swarm_phases(texts, t_end):
    """The phases of the whole swarm from the controller's log ("[FSM] OLD -> NEW (why)" without a drone) -> [dict start, end, state, name],
    the same form as drone_phases. Repeated phases are numbered."""
    changes = []
    for t, kind, text in texts:
        if kind == "log" and text.startswith("swarm_control_node: [FSM] "):
            m = re.match(r"([A-Z_]+) -> ([A-Z_]+)", text.split("[FSM] ", 1)[1])
            if m:
                changes.append((t, m.group(2)))
    out = []
    for i, (t, state) in enumerate(changes):
        end = changes[i + 1][0] if i + 1 < len(changes) else max(t_end, t)
        if out and out[-1]["state"] == state:
            out[-1]["end"] = end
        elif end - t > 0.2:
            out.append(dict(start=t, end=end, state=state, name=PHASE_NAMES.get(state, state)))
    for state in set(p["state"] for p in out if p["state"] in FLYING):
        same = [p for p in out if p["state"] == state]
        if len(same) > 1:
            for n, p in enumerate(same, 1):
                p["name"] = "%s %d" % (p["name"], n)
    return out


def _on_grid(t, xyz, grid, gap=0.5):
    """Positions (N,3) at the grid times (linear), NaN where no sample came within `gap` s (a link gap is not bridged)."""
    t, xyz = np.asarray(t, float), np.asarray(xyz, float)
    out = np.stack([resample(t, xyz[:, i], grid) for i in range(3)], axis=1)
    if len(t) > 1:
        j = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
        near = np.minimum(np.abs(grid - t[j - 1]), np.abs(t[j] - grid))
        out[near > gap] = np.nan
    return out


def _airborne(phases, grid):
    """True at the grid times when the drone is in a flying phase (take-off to landed)."""
    m = np.zeros(len(grid), bool)
    for p in phases:
        if p["state"] in FLYING:
            m |= (grid >= p["start"]) & (grid < p["end"])
    return m


def pair_gaps(ids, tracks, phases, diameter, rate=20.0):
    """The body gap (centre distance - drone diameter) of every two drones on one time grid, from the reference position of the test.
    -> (grid, {(i, j): dict(gap, airborne)}) or (None, {}). airborne = at least one of the two is flying (only then a small gap matters)."""
    pos = {k: tracks[k]["actual"][-1] for k in ids if tracks[k]["actual"]}
    pos = {k: (np.asarray(t, float), np.asarray(p, float)) for k, (_, t, p) in pos.items() if t is not None and len(t) > 1}
    have = sorted(pos)
    if len(have) < 2:
        return None, {}
    lo = min(float(pos[k][0][0]) for k in have)
    hi = max(float(pos[k][0][-1]) for k in have)
    grid = np.arange(lo, hi, 1.0 / rate)
    at = {k: _on_grid(pos[k][0], pos[k][1], grid) for k in have}
    up = {k: _airborne(phases.get(k, []), grid) for k in have}
    out = {}
    for n, i in enumerate(have):
        for j in have[n + 1:]:
            d = np.linalg.norm(at[i] - at[j], axis=1)
            if np.isfinite(d).sum() > 2:
                out[(i, j)] = dict(gap=d - diameter, airborne=up[i] | up[j])
    return grid, out


def separation_figure(path, ids, phases, swarm, tracks, events, run, window=None, xlabel="time [s]"):
    """swarm_separation.png: how well the required body gap (planner.min_gap) was kept between every two drones over the whole test.
    Top: the gap of every pair, the swarm's phases as bands, the smallest gap of each phase; middle: the smallest gap of any two drones at
    each moment (red where below min_gap); bottom: the smallest gap of every pair and of every phase. -> summary lines ([] = not drawn)."""
    diameter, min_gap, note = separation_settings(run)
    grid, pairs = pair_gaps(ids, tracks, phases, diameter)
    if not pairs:
        return []
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    keys = sorted(pairs)
    up = np.zeros(len(grid), bool)
    for v in pairs.values():
        up |= v["airborne"]
    flown = [p for drone in phases.values() for p in drone if p["state"] in FLYING]
    if window is None:
        window = (min(p["start"] for p in flown) - 3.0, max(p["end"] for p in flown) + 5.0) if flown else (grid[0], grid[-1])
    in_win = (grid >= window[0]) & (grid <= window[1])
    stack = np.stack([pairs[k]["gap"] for k in keys])
    closest = np.full(len(grid), np.nan)
    ok = np.isfinite(stack).any(axis=0)
    closest[ok] = np.nanmin(stack[:, ok], axis=0)
    dt = float(grid[1] - grid[0]) if len(grid) > 1 else 0.05

    def low_point(gap, mask):
        """(smallest gap, its time, seconds below min_gap) within mask, or None."""
        m = mask & np.isfinite(gap)
        if not m.any():
            return None
        i = np.where(m)[0][np.argmin(gap[m])]
        return float(gap[i]), float(grid[i]), float(((gap < min_gap) & m).sum() * dt)

    lines = ["required body gap: min_gap %.3f m (centre distance %.3f m = drone_diameter %.3f + min_gap; %s)" % (
        min_gap, diameter + min_gap, diameter, note),
        "position: %s; counted only while at least one drone of the pair is flying, inside the time window %.1f to %.1f s" % (
            ", ".join(sorted(set(tracks[k]["actual"][-1][0] for k in ids if tracks[k]["actual"]))), window[0], window[1])]
    pair_rows = []
    for k in keys:
        r = low_point(pairs[k]["gap"], pairs[k]["airborne"] & in_win)
        flying_s = float((pairs[k]["airborne"] & in_win & np.isfinite(pairs[k]["gap"])).sum() * dt)
        pair_rows.append((k, r))
        if r:
            lines.append("drone%d - drone%d: smallest gap %.3f m at %.1f s, below min_gap for %.1f s of %.1f s flown (%.1f %%)%s" % (
                k + r[:3] + (flying_s, 100.0 * r[2] / flying_s if flying_s else 0.0, "   <-- TOO CLOSE" if r[0] < min_gap else "")))
        else:
            lines.append("drone%d - drone%d: never flying together with a position of both" % k)
    shown = [p for p in swarm if p["state"] in FLYING and p["end"] > window[0] and p["start"] < window[1]]
    phase_rows = []
    for p in shown:
        r = low_point(closest, up & in_win & (grid >= p["start"]) & (grid < p["end"]))
        phase_rows.append((p, r))
        if r:
            who = min(keys, key=lambda k: abs(pairs[k]["gap"][np.argmin(np.abs(grid - r[1]))] - r[0])
                      if np.isfinite(pairs[k]["gap"][np.argmin(np.abs(grid - r[1]))]) else np.inf)
            lines.append("phase %-20s %6.1f-%6.1f s: smallest gap %.3f m (drone%d - drone%d at %.1f s), below min_gap %.1f s" % (
                p["name"], p["start"], p["end"], r[0], who[0], who[1], r[1], r[2]))

    fig = plt.figure(figsize=(18, 13))
    gs = fig.add_gridspec(3, 2, height_ratios=(2.2, 1.2, 1.3), hspace=0.42, wspace=0.25)
    ax_all = fig.add_subplot(gs[0, :])
    ax_min = fig.add_subplot(gs[1, :], sharex=ax_all)
    ax_pair = fig.add_subplot(gs[2, 0])
    ax_phase = fig.add_subplot(gs[2, 1])
    colours = plt.get_cmap("tab10")
    def y_range(values):
        """The y range of what matters: the FLYING part (on the ground the drones may stand metres apart and squash the graph)."""
        v = values[np.isfinite(values)]
        if not len(v):
            return -0.05, min_gap * 3.0
        return min(-0.05, float(v.min()) - 0.05), max(float(np.percentile(v, 99.5)) * 1.12, min_gap * 2.5)

    fly_win = up & in_win
    for ax, (y_lo, y_hi) in ((ax_all, y_range(stack[:, fly_win])), (ax_min, y_range(closest[fly_win]))):
        for p in swarm:
            if p["end"] < window[0] or p["start"] > window[1]:
                continue
            ax.axvspan(p["start"], p["end"], color=PHASE_COLOURS.get(p["state"], "#ffffff"), alpha=0.13, lw=0)
            ax.axvline(p["start"], color="#777777", lw=0.7)
        for t, _ in events:
            ax.axvline(t, color="#222222", lw=0.6, ls=":")
        ax.axhline(min_gap, color="#d32f2f", lw=1.6, ls="--", label="min_gap %.2f m" % min_gap)
        ax.axhline(0.0, color="#555555", lw=1.0, label="touching (0 m)")
        ax.grid(True, alpha=0.3)
        ax.tick_params(labelsize=8)
        ax.set_ylabel("body gap [m]", fontsize=9)
        ax.set_ylim(y_lo, y_hi)
        ax.set_xlim(*window)
    for n, k in enumerate(keys):
        ax_all.plot(*_gaps(grid, pairs[k]["gap"]), "-", color=colours(n % 10), lw=1.2, label="drone%d - drone%d" % k)
        bad = pairs[k]["airborne"] & (pairs[k]["gap"] < min_gap)   # every moment too close, so a short dip is not missed
        if bad.any():
            ax_all.plot(grid[bad], pairs[k]["gap"][bad], "o", color=colours(n % 10), ms=4, mec="#d32f2f", mew=1.2)
    for p, r in phase_rows:                      # the smallest gap of each phase, written in its band
        if r:
            ax_all.text(0.5 * (max(p["start"], window[0]) + min(p["end"], window[1])), 0.97, "min %.2f" % r[0],
                        transform=ax_all.get_xaxis_transform(), ha="center", va="top", fontsize=8,
                        color="#c62828" if r[0] < min_gap else "#333333", fontweight="bold" if r[0] < min_gap else "normal")
    for t, label in events:
        if window[0] <= t <= window[1]:
            ax_all.text(t, 0.03, " " + label, transform=ax_all.get_xaxis_transform(), fontsize=6.5, rotation=90, va="bottom")
    level = 0
    for p in swarm:
        lo, hi = max(p["start"], window[0]), min(p["end"], window[1])
        if hi - lo <= 0:
            continue
        ax_all.text(0.5 * (lo + hi), 1.03 + 0.07 * (level % 2), p["name"], transform=ax_all.get_xaxis_transform(), ha="center",
                    va="bottom", fontsize=8.5, fontweight="bold",
                    bbox=dict(boxstyle="round,pad=0.25", fc=PHASE_COLOURS.get(p["state"], "#eeeeee"), alpha=0.35, lw=0))
        level += 1
    ax_all.set_title("body gap of every two drones (centre distance - drone diameter %.2f m)" % diameter, fontsize=10, loc="left", pad=38)
    ax_all.legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    shown_closest = np.where(up, closest, np.nan)
    ax_min.plot(*_gaps(grid, closest), "-", color="#bbbbbb", lw=0.9, label="closest pair (on the ground)")
    ax_min.plot(*_gaps(grid, shown_closest), "-", color="#111111", lw=1.3, label="closest pair (flying)")
    below = up & np.isfinite(closest) & (closest < min_gap)
    ax_min.fill_between(grid, closest, min_gap, where=below, color="#e53935", alpha=0.45, lw=0)
    ax_min.plot(grid[below], closest[below], "o", color="#e53935", ms=3.5, label="below min_gap")
    total = float((up & in_win & np.isfinite(closest)).sum() * dt)
    under = float((below & in_win).sum() * dt)
    r = low_point(closest, up & in_win)
    ax_min.set_title("smallest gap of ANY two drones: lowest %s, below min_gap %.1f s of %.1f s flown (%.1f %%)" % (
        "%.3f m at %.1f s" % r[:2] if r else "-", under, total, 100.0 * under / total if total else 0.0), fontsize=10, loc="left")
    ax_min.set_xlabel(xlabel, fontsize=9)
    ax_min.legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    lines.append("whole flight: smallest gap of any two drones %s, below min_gap %.1f s of %.1f s flown (%.1f %%)" % (
        "%.3f m at %.1f s" % r[:2] if r else "-", under, total, 100.0 * under / total if total else 0.0))

    def bars(ax, labels, values, title):
        v = np.array([np.nan if x is None else x for x in values], float)
        y = np.arange(len(labels))
        ax.barh(y, np.nan_to_num(v), color=["#e53935" if x < min_gap else "#43a047" for x in np.nan_to_num(v, nan=np.inf)], height=0.6)
        for yi, x in zip(y, v):
            ax.text((x if np.isfinite(x) else 0.0) + 0.005, yi, "%.3f m" % x if np.isfinite(x) else "no data", va="center", fontsize=8)
        ax.axvline(min_gap, color="#d32f2f", lw=1.6, ls="--")
        ax.axvline(0.0, color="#555555", lw=1.0)
        ax.set_yticks(y)
        ax.set_yticklabels(labels, fontsize=8)
        ax.invert_yaxis()
        ax.set_xlim(min(-0.02, np.nanmin(v) - 0.02) if np.isfinite(v).any() else -0.02,
                    max(min_gap * 1.6, (np.nanmax(v) if np.isfinite(v).any() else 0.0) * 1.2))
        ax.set_xlabel("smallest body gap while flying [m]", fontsize=9)
        ax.set_title(title, fontsize=10, loc="left")
        ax.grid(True, axis="x", alpha=0.3)
        ax.tick_params(labelsize=8)

    bars(ax_pair, ["drone%d - drone%d" % k for k, _ in pair_rows], [r[0] if r else None for _, r in pair_rows],
         "per pair (red = closer than min_gap)")
    if phase_rows:
        bars(ax_phase, [p["name"] for p, _ in phase_rows], [r[0] if r else None for _, r in phase_rows], "per phase of the swarm")
    else:
        ax_phase.set_axis_off()
        ax_phase.text(0.5, 0.5, "no swarm phases in this recording (was the controller running?)", ha="center", va="center")
    fig.suptitle("all drones: SEPARATION, the required body gap min_gap %.2f m (= centre distance %.2f m) over the whole test   [%s]" % (
        min_gap, diameter + min_gap, note), fontsize=11, x=0.01, ha="left")
    fig.subplots_adjust(left=0.08, right=0.88, top=0.89, bottom=0.05)
    fig.savefig(path, dpi=95)
    plt.close(fig)
    return lines


def load_low_level(path=LOW_LEVEL_YAML):
    with open(path) as f:
        doc = yaml.safe_load(f)
    return dict(doc["swarm_control_node"]["ros__parameters"]["low_level"])


def run_settings(run):
    """The controller settings of a test -> (low level values, text saying where they come from). They are saved into <run>/params/<time>/
    each time the controller starts; a test without them (recorded before, or without a controller) uses today's file, which may differ."""
    simulated = (os.sep + "gazebo_camera" + os.sep) in os.path.abspath(run) + os.sep   # the simulation lays low_level_controller_gazebo.yaml over it

    def with_overlay(path):
        values = load_low_level(path)
        overlay = os.path.join(os.path.dirname(path), "low_level_controller_gazebo.yaml")
        if simulated and os.path.isfile(overlay):
            values.update(load_low_level(overlay))
        return values

    saved = sorted(glob.glob(os.path.join(run, "params", "*", "low_level_controller.yaml")))
    if not saved:
        return with_overlay(LOW_LEVEL_YAML), ("NOT SAVED with this test: today's low_level_controller.yaml is used (it may differ from the one flown)" +
                                              ("; today's low_level_controller_gazebo.yaml is laid over it (runs of 1 Dec or before were flown without it)" if simulated else ""))
    note = "saved with the test: %s" % os.path.relpath(os.path.dirname(saved[-1]), run)
    values = [with_overlay(p) for p in saved]
    if any(v != values[-1] for v in values):
        note += "; the controller was started %d times with DIFFERENT values, the last ones are used" % len(saved)
    return values[-1], note


def read_run_info(run):
    info = {}
    p = os.path.join(run, "run.txt")
    if os.path.isfile(p):
        for line in open(p):
            if "=" in line:
                k, v = line.strip().split("=", 1)
                info[k] = v
    return info


def find_drones(data):
    ids = set()
    for name in data:
        m = re.match(r"^/(?:drone|ekf2/drone|real/mocap/drone)(\d+)/", name)
        if m:
            ids.add(int(m.group(1)))
    return sorted(ids)


def arena_limits(run):
    """(arena_min, arena_max) the test was flown with (saved with the test), else today's arena.yaml."""
    saved = sorted(glob.glob(os.path.join(run, "params", "*", "arena.yaml")))
    with open(saved[-1] if saved else ARENA_YAML) as f:
        swarm = yaml.safe_load(f)["swarm_control_node"]["ros__parameters"]["swarm"]
    return swarm["arena_min"], swarm["arena_max"]


def why_not_flown(texts, k, phases, position, arena):
    """Why drone k has no set points, from the commands sent and the controller's log -> one sentence (or two).
    phases: of this drone; position: (N,3) where it was (None: no position recorded); arena: (min, max)."""
    logs = [s.split("swarm_control_node: ", 1)[1] for _, kind, s in texts if kind == "log" and s.startswith("swarm_control_node: ")]
    if not logs:
        return "the controller was not running (nothing from it in this recording)"
    sent = [s.split()[0].upper() for _, kind, s in texts if kind == "command" and s.strip()]
    armed = any(p["state"] == "READY_ARMED" or p["state"] in FLYING for p in phases)
    word = "TAKEOFF" if armed else "ARM"
    refused = [line for line in logs if re.match(r"(WARN|ERROR) %s refused" % word, line)]
    refused = [line for line in refused if "drone%d " % k in line] or refused
    if word not in sent:
        why = "it was armed, but TAKEOFF was never sent" if armed else "ARM was never sent"
        if "KILL" in sent:
            why += " (KILL was sent)"
    elif refused:
        why = refused[-1].split(" ", 1)[1]
    elif armed:
        why = "TAKEOFF was sent, but the controller never took over the drone (see drones.log of this test)"
    else:
        why = "ARM was sent, but it did not arm"
    if armed:
        return why
    state = phases[-1]["name"] if phases else "never seen by the controller"
    why += ". Last state: %s" % state
    if position is None or not len(position):
        return why + "; there is no position of it in this recording"
    x, y = np.nanmedian(np.asarray(position, float)[:, :2], axis=0)
    lo, hi = arena
    if not (lo[0] <= x <= hi[0] and lo[1] <= y <= hi[1]):
        why += "; its position x %.2f, y %.2f m is OUTSIDE the allowed area (x %g to %g, y %g to %g m)" % (x, y, lo[0], hi[0], lo[1], hi[1])
    return why


def command_events(texts):
    keep = ("ARM", "TAKEOFF", "LAND", "KILL", "FORMATION", "WAVE", "GOTO", "STOP")
    return [(t, s.split()[0] if s else s) for t, kind, s in texts if kind == "command" and s and s.split()[0].upper() in keep]


def camera_model(run):
    """(K, R_wc, c, width, height) of the camera of this test (the pose saved with it, camera_pose_used.yaml), or None."""
    try:
        sys.path.insert(0, os.path.join(WS, "localization", "aruco_detection"))
        from aruco_detection.geometry import load_cameras
        found = sorted(glob.glob(os.path.join(run, "params", "ekf_*", "camera_pose_used.yaml")))
        cam = load_cameras(found[-1] if found else os.path.join(WS, "config", "localization", "calibration", "cameras_calibrated.yaml"))["cameras"][0]
        return np.asarray(cam["K"], float), np.asarray(cam["R_wc"], float), np.asarray(cam["c"], float), int(cam["width"]), int(cam["height"])
    except Exception:
        return None


def camera_fov(run, z):
    """The camera's picture on the plane height z, in the room axes: [(x, y)] of the 4 image corners, or None."""
    cm = camera_model(run)
    if cm is None:
        return None
    K, R, c, w, h = cm
    pts = []
    for u, v in ((0, 0), (w, 0), (w, h), (0, h)):
        d = R @ np.array([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], 1.0])
        if d[2] >= 0:
            return None
        pts.append((c + (z - c[2]) / d[2] * d)[:2])
    return pts


DETECT_GAP_S = 0.15        # no detection of the drone's marker for longer than this = the camera LOST it (the camera runs at about 30 frames/s)
EDGE_PX = 100              # the marker was last seen this close to the border of the picture = it probably left the picture
GATE_M = 0.5               # a detection further than this from where the marker was last tracked is ANOTHER marker (a look-alike), not the drone
REACQ_S = 1.0              # after this long without a detection inside the gate the tracker takes the nearest candidate again (like the EKF's reset)


def track_marker(t, p, t_ref, p_ref, gate=GATE_M, reacq=REACQ_S):
    """Which detections belong to THE drone? The raw stream can hold several candidates for the same id (the real marker and a look-alike in
    the clutter), even in the same frame. Follow one track: start on the detection nearest to the EKF (p_ref at t_ref) at the first time the
    EKF exists, then accept only detections within `gate` metres of the last accepted one; after `reacq` seconds without one, take the nearest
    candidate again. -> (accepted bool array, [(t, jump m, seconds lost)] of the re-acquisitions, first time of the track)."""
    n = len(t)
    acc = np.zeros(n, bool)
    if n == 0:
        return acc, [], None
    start = 0
    if t_ref is not None and len(t_ref):
        near = np.where(t >= t_ref[0])[0]
        if len(near):
            i0 = int(near[0])
            j = np.arange(i0, min(n, i0 + 12))                         # the candidates of the first frame after the EKF exists
            ref = np.array([np.interp(t[j[0]], t_ref, p_ref[:, a]) for a in range(3)])
            start = int(j[np.argmin(np.linalg.norm(p[j] - ref, axis=1))])
    last_p, last_t = p[start], t[start]
    acc[start] = True
    events = []
    for i in range(start + 1, n):
        d = float(np.linalg.norm(p[i] - last_p))
        if d <= gate:
            acc[i], last_p, last_t = True, p[i], t[i]
        elif t[i] - last_t > reacq:                                    # nothing inside the gate for a long time: whatever is seen now
            events.append((float(t[i]), d, float(t[i] - last_t)))
            acc[i], last_p, last_t = True, p[i], t[i]
    return acc, events, float(t[start])


def detection_losses(t_det, lo, hi, gap=DETECT_GAP_S):
    """[(start, end)] of the stretches of [lo, hi] in which no detection arrived for longer than `gap` seconds (t_det sorted)."""
    t = np.asarray(t_det, float)
    t = t[(t >= lo) & (t <= hi)]
    edges = np.concatenate([[lo], t, [hi]])
    d = np.diff(edges)
    return [(float(edges[i]), float(edges[i + 1])) for i in np.where(d > gap)[0]]


def detection_figure(path, k, data, texts, phases, events, window, run):
    """When did the camera lose the marker of drone K? From the raw detections (/raw_aruco_detection/droneK/odom: one per frame in which
    the marker was found and its pose solved). A LOSS = no detection for more than DETECT_GAP_S. Red bands in every graph; graphs: the
    detection rate, where in the picture the marker was (pixels, projected from the detected position: if it was last seen at the border
    it left the picture), its size in pixels (the detector needs about 16), the state of the EKF (TRACKING / COASTING / LOST) and the height.
    -> (True, summary lines) or (False, [])."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import re
    raw = data.get("/raw_aruco_detection/drone%d/odom" % k)
    if raw is None or len(raw["t"]) < 2:
        return False, []
    ek = get_actual(data, "real_camera", k)
    t_all = np.asarray(raw["t"], float)
    lo, hi = window if window else (float(t_all[0]), float(t_all[-1]))
    m = (t_all >= lo) & (t_all <= hi)
    td = t_all[m]
    p = np.c_[[np.asarray(raw["f"]["pose.pose.position." + c], float)[m] for c in "xyz"]].T
    acc_all, reacq_events, t_first = track_marker(td, p, ek["t_p"] if ek["p"] is not None else None, ek["p"])
    others = ~acc_all                                                  # candidates that are not the drone: look-alikes
    td_all, p_all = td, p
    td, p = td_all[acc_all], p_all[acc_all]
    losses = detection_losses(td, lo, hi)
    cam = camera_model(run)
    marker = 0.06
    for f in sorted(glob.glob(os.path.join(run, "params", "ekf_*", "info.txt"))):
        mm = re.search(r"marker_cm=([0-9.]+)", open(f).read())
        marker = float(mm.group(1)) / 100.0 if mm else marker
    u = v = size = None
    if cam is not None and len(td):
        K, R, c, W, H = cam
        pc = (p - c) @ R                                              # (p - c) in camera axes: R_cw (p - c)
        z = np.where(pc[:, 2] > 1e-3, pc[:, 2], np.nan)
        u, v = K[0, 0] * pc[:, 0] / z + K[0, 2], K[1, 1] * pc[:, 1] / z + K[1, 2]
        size = K[0, 0] * marker / z
    # EKF state from the log: "droneK [px4]: TRACKING | COASTING | LOST"
    states = []
    for t, kind, s in texts:
        mm = re.search(r"drone%d \[px4\]: ([A-Z_]+)" % k, s)
        if kind == "log" and mm:
            states.append((t, mm.group(1)))
    colours = {"TRACKING": "#4caf50", "COASTING": "#ff9800", "LOST": "#d32f2f"}
    fly = [ph for ph in phases if ph["state"] in FLYING and ph["end"] > lo and ph["start"] < hi]
    fig = plt.figure(figsize=(18, 12.5))
    gs = fig.add_gridspec(6, 1, height_ratios=[1.15, 1.25, 0.95, 0.38, 0.9, 0.95], hspace=0.42)
    axs = [fig.add_subplot(gs[0])] + [fig.add_subplot(gs[i], sharex=None) for i in range(1, 5)]
    for a in axs:
        a.set_xlim(lo, hi)
        a.grid(True, alpha=0.3)
        for (s0, s1) in losses:                                       # the losses, red, in every graph
            a.axvspan(s0, s1, color="#d32f2f", alpha=0.22, lw=0)
        for ph in fly:
            a.axvline(ph["start"], color="#777777", lw=0.6)
        for t, label in events:
            if lo <= t <= hi:
                a.axvline(t, color="#222222", lw=0.6, ls=":")
        for t_r, _, _ in reacq_events:                                # the tracker had to take a candidate far away: the real marker did not come back
            if lo <= t_r <= hi:
                a.axvline(t_r, color="#b71c1c", lw=1.6, ls="--")
    if reacq_events:
        axs[0].plot([], [], "--", color="#b71c1c", lw=1.6, label="detection came back FAR from where the marker was lost (another marker?)")
    for ph in fly:
        axs[0].text(0.5 * (max(ph["start"], lo) + min(ph["end"], hi)), 1.03, ph["name"], transform=axs[0].get_xaxis_transform(), ha="center",
                    va="bottom", fontsize=8.5, fontweight="bold", bbox=dict(boxstyle="round,pad=0.2", fc=PHASE_COLOURS.get(ph["state"], "#eeeeee"), alpha=0.4, lw=0))
    # 1: detection rate and the gaps
    bins = np.arange(lo, hi + 0.5, 0.5)
    rate = np.histogram(td, bins)[0] / 0.5
    axs[0].step(bins[:-1], rate, where="post", color=COL_B, lw=1.3, label="detections per second (0.5 s bins)")
    gaps = np.diff(td)
    axs[0].set_ylabel("detections / s")
    axs[0].set_title("marker of drone%d: detections per second (red = LOST: no detection for more than %.2f s)" % (k, DETECT_GAP_S), fontsize=10, loc="left", pad=26)
    ax2 = axs[0].twinx()
    ax2.plot(td[1:], gaps, ".", ms=3, color="#7b1fa2", label="time since the previous detection [s]")
    ax2.axhline(DETECT_GAP_S, color="#7b1fa2", lw=0.8, ls="--")
    ax2.set_ylabel("gap [s]", color="#7b1fa2")
    ax2.set_ylim(0, max(0.5, min(5.0, float(gaps.max()) * 1.1 if len(gaps) else 0.5)))
    h1, l1 = axs[0].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    axs[0].legend(h1 + h2, l1 + l2, loc="center left", bbox_to_anchor=(1.06, 0.5), fontsize=8, frameon=False)
    # 2: where in the picture
    if u is not None:
        axs[1].plot(td, u, ".", ms=2, color="#1f6fd1", label="u (x in the picture)")
        axs[1].plot(td, v, ".", ms=2, color="#e8710a", label="v (y in the picture)")
        if others.any():                                              # the same id seen somewhere else: a look-alike in the clutter
            po = (p_all[others] - c) @ R
            zo = np.where(po[:, 2] > 1e-3, po[:, 2], np.nan)
            axs[1].plot(td_all[others], K[1, 1] * po[:, 1] / zo + K[1, 2], "x", ms=3, color="#b71c1c", alpha=0.6,
                        label="v of ANOTHER marker with the same id (look-alike; %d detections ignored)" % int(others.sum()))
        for edge, lab in ((0, None), (cam[3], "picture width %d px" % cam[3]), (cam[4], "picture height %d px" % cam[4])):
            axs[1].axhline(edge, color="#8a8a8a", lw=0.9, ls="--", label=lab)
        axs[1].axhspan(-200, EDGE_PX, color="#8a8a8a", alpha=0.10, lw=0)
        axs[1].set_ylim(-80, cam[3] + 80)
        axs[1].legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    else:
        axs[1].text(0.5, 0.5, "no camera pose saved with this test: no pixel positions", transform=axs[1].transAxes, ha="center")
    axs[1].set_ylabel("pixel")
    axs[1].set_title("where the marker was in the picture when it was detected (approximate: projected from the detected position)", fontsize=10, loc="left")
    # 3: marker size
    if size is not None:
        axs[2].plot(td, size, ".", ms=2, color="#2e7d32", label="marker edge in the picture [px]")
        axs[2].axhline(16, color="#d32f2f", lw=1.0, ls="--", label="about 16 px: the detector's limit")
        axs[2].set_ylim(0, max(40, float(np.nanmax(size)) * 1.1) if len(size) else 40)
        axs[2].legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    axs[2].set_ylabel("px")
    axs[2].set_title("size of the marker edge (a smaller marker is harder to find: the higher the drone, the smaller)", fontsize=10, loc="left")
    # 4: EKF state
    axs[3].set_yticks([])
    for i, (t, st) in enumerate(states):
        t_next = states[i + 1][0] if i + 1 < len(states) else hi
        if t_next > lo and t < hi:
            axs[3].axvspan(max(t, lo), min(t_next, hi), ymin=0.15, ymax=0.85, color=colours.get(st, "#9e9e9e"), alpha=0.85, lw=0)
    for st, col in colours.items():
        axs[3].plot([], [], "s", color=col, label=st)
    axs[3].legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    axs[3].set_title("state of the EKF (from the log)", fontsize=10, loc="left")
    # 5: height
    if ek["p"] is not None and len(ek["t_p"]):
        axs[4].plot(ek["t_p"], ek["p"][:, 2], "-", color=COL_B, lw=1.2, label="EKF height z")
        axs[4].legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    axs[4].set_ylabel("z [m]")
    axs[4].set_xlabel("time since ARM [s]")
    # the losses in words
    lines = []
    for i, (s0, s1) in enumerate(losses, 1):
        where = ""
        if u is not None and (td < s0).any():
            j = int(np.where(td < s0)[0][-1])
            side = [n for n, hit in (("left", u[j] < EDGE_PX), ("right", u[j] > cam[3] - EDGE_PX), ("top", v[j] < EDGE_PX), ("bottom", v[j] > cam[4] - EDGE_PX)) if hit]
            where = "last seen at pixel (%4.0f, %4.0f)%s" % (u[j], v[j], ("  NEAR THE %s EDGE: it left the picture" % "/".join(side).upper()) if side else "")
        st = [x for t, x in states if t <= s0]
        lines.append("%2d  %7.2f s  lost for %5.2f s   %s   EKF at the start: %s" % (i, s0, s1 - s0, where, st[-1] if st else "?"))
    for t_r, dist, lost in reacq_events[:12]:
        lines.append("BACK %7.2f s  after %.2f s without a usable detection the next one was %.2f m from where the marker was last tracked: the drone moved a lot unseen, or another marker took over" % (t_r, lost, dist))
    if reacq_events:
        lines.append("      if a look-alike took over, the losses after a BACK line are gaps of that other marker, not of the drone (check the pixel graph)")
    total = sum(b - a for a, b in losses)
    n_other = int(others.sum())
    head = "%d loss(es) of the tracked marker (%.2f s of %.1f s = %.1f %%); %d detections of the same id far from the track ignored (look-alikes or pose flips)%s" % (
        len(losses), total, hi - lo, 100.0 * total / max(hi - lo, 1e-6), n_other,
        "" if not reacq_events else "; %d time(s) the detection returned far away" % len(reacq_events))
    at = fig.add_subplot(gs[5])
    at.axis("off")
    at.text(0.0, 1.0, head + "   [loss = no detection near the tracked marker (within %.1f m of the last one) for more than %.2f s]\n" % (GATE_M, DETECT_GAP_S) + ("\n".join(lines[:18]) if lines else "the marker was never lost for longer than that"),
            va="top", fontsize=9, family="monospace")
    fig.suptitle("drone%d: loss of the marker detection (camera)" % k, fontsize=13, x=0.01, ha="left")
    fig.savefig(path, dpi=100, bbox_inches="tight")
    plt.close(fig)
    return True, [head] + lines


def trajectory_figure(path, k, data, room, phases, events, window, run):
    """ONE picture of what drone K was told to do and what it did (real_mocap_camera): left, the top view with the COMMANDED path as a thick
    line coloured by phase, numbered, with arrows for the direction, over it the EKF and the mocap, and the camera's field of view at the flight
    height; right, height and the distance from the commanded point against time; below, the numbered phases and the commands that were sent.
    The axes follow the commanded and EKF paths only: a mocap track that wanders off (lost body) cannot squash the picture."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    t_sp, sp = series(data, "/drone%d/controller/tracking" % k, ["data[1]", "data[2]", "data[3]"])
    if sp is None or len(t_sp) < 2:
        return False
    ek, mo = get_actual(data, "real_camera", k), get_actual(room, "real_mocap", k)
    lo, hi = (window if window else (t_sp[0], t_sp[-1]))

    def cut(t, y):
        if t is None or y is None or len(t) == 0:
            return np.zeros(0), np.zeros((0, 3))
        m = (t >= lo) & (t <= hi)
        return t[m], y[m]
    ts, ps = cut(t_sp, sp)
    te, pe = cut(ek["t_p"], ek["p"])
    tm, pm = cut(mo["t_p"], mo["p"])
    if len(ts) < 2:
        return False
    fly = [ph for ph in phases if ph["state"] in FLYING and ph["end"] > lo and ph["start"] < hi]
    fig = plt.figure(figsize=(18, 11.5))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.15, 1.0], height_ratios=[1.0, 1.0, 0.55], hspace=0.34, wspace=0.16)
    ax = fig.add_subplot(gs[0:2, 0])
    zf = float(np.median(ps[:, 2][ps[:, 2] > 0.3])) if np.any(ps[:, 2] > 0.3) else 1.0
    fov = camera_fov(run, zf)
    if fov is not None:
        ax.add_patch(Polygon(fov, closed=True, fill=False, ec="#8a8a8a", lw=1.6, ls="--", zorder=1))
        ax.plot([], [], "--", color="#8a8a8a", lw=1.6, label="camera picture at the flight height (z = %.1f m): outside it the drone is not seen" % zf)
    if len(tm):
        ax.plot(pm[:, 0], pm[:, 1], "-", color=COL_C, lw=1.3, label="mocap", zorder=3)
    if len(te):
        ax.plot(pe[:, 0], pe[:, 1], "-", color=COL_B, lw=1.3, label="EKF (camera)", zorder=4)
    for n, ph in enumerate(fly, 1):                                   # the commanded path, phase by phase
        m = (ts >= max(ph["start"], lo)) & (ts <= min(ph["end"], hi))
        if m.sum() < 2:
            continue
        x, y = ps[m, 0], ps[m, 1]
        ax.plot(x, y, "-", color="#111111", lw=6.0, alpha=0.9, solid_capstyle="round", zorder=5)
        ax.plot(x, y, "-", color=PHASE_COLOURS.get(ph["state"], "#2e9e44"), lw=3.6, solid_capstyle="round", zorder=6)
        moved = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
        if moved[-1] > 0.25:                                          # arrows along the path: which way it was told to go
            for frac in (0.35, 0.7):
                i = int(np.searchsorted(moved, frac * moved[-1]))
                j = min(i + 3, len(x) - 1)
                if np.hypot(x[j] - x[i], y[j] - y[i]) > 1e-3:
                    ax.annotate("", xy=(x[j], y[j]), xytext=(x[i], y[i]), arrowprops=dict(arrowstyle="-|>", color="#111111", lw=1.6), zorder=7)
        ax.annotate(str(n), (x[0], y[0]), xytext=(0, 0), textcoords="offset points", ha="center", va="center", fontsize=10, fontweight="bold",
                    color="white", bbox=dict(boxstyle="circle,pad=0.25", fc="#111111", ec="white", lw=1.2), zorder=9)
    ax.plot([], [], "-", color="#2e9e44", lw=4, label="COMMANDED path (set point), colour = phase, numbers = the phases below")
    if len(te):
        ax.plot(pe[0, 0], pe[0, 1], "o", ms=9, mfc="white", mec=COL_B, mew=2, zorder=8, label="EKF start")
        ax.plot(pe[-1, 0], pe[-1, 1], "X", ms=11, mfc=COL_B, mec="white", zorder=8, label="EKF end")
    ref = np.vstack([ps[:, :2]] + ([pe[:, :2]] if len(te) else []))
    pad = 0.35
    x0, x1, y0, y1 = ref[:, 0].min() - pad, ref[:, 0].max() + pad, ref[:, 1].min() - pad, ref[:, 1].max() + pad
    if fov is not None:                                               # keep the picture's edge visible when it is near
        fx, fy = [p[0] for p in fov], [p[1] for p in fov]
        x0, x1, y0, y1 = min(x0, max(min(fx), x0 - 0.6)), max(x1, min(max(fx), x1 + 0.6)), min(y0, max(min(fy), y0 - 0.6)), max(y1, min(max(fy), y1 + 0.6))
    half = max(x1 - x0, y1 - y0) / 2.0
    cxm, cym = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    ax.set_xlim(cxm - half, cxm + half)
    ax.set_ylim(cym - half, cym + half)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m] (room axes)")
    ax.set_ylabel("y [m]")
    ax.grid(True, alpha=0.3)
    note = ""
    if len(tm) and len(te):
        far = np.hypot(*(np.c_[[np.interp(tm, te, pe[:, i]) for i in range(2)]].T - pm[:, :2]).T)
        if np.nanmax(far) > 1.0:
            note = "   [mocap is up to %.1f m from the EKF: it leaves this picture]" % np.nanmax(far)
    ax.set_title("drone%d top view: what it was told (thick, numbered) and what it did" % k, fontsize=11, loc="left")
    if note:
        ax.text(0.01, 0.99, note.strip(" []"), transform=ax.transAxes, va="top", fontsize=9, color="#b71c1c", fontweight="bold",
                bbox=dict(fc="white", ec="#b71c1c", lw=0.8, alpha=0.9))
    ax.legend(loc="lower right", fontsize=8, framealpha=0.93)
    # ---- height and distance from the commanded point against time, with the phase bands
    def bands(a):
        for n, ph in enumerate(fly, 1):
            a.axvspan(ph["start"], ph["end"], color=PHASE_COLOURS.get(ph["state"], "#ffffff"), alpha=0.16, lw=0)
            a.text(0.5 * (max(ph["start"], lo) + min(ph["end"], hi)), 1.02, str(n), transform=a.get_xaxis_transform(), ha="center",
                   va="bottom", fontsize=9, fontweight="bold")
        for t, label in events:
            if lo <= t <= hi:
                a.axvline(t, color="#222222", lw=0.6, ls=":")
        a.grid(True, alpha=0.3)
        a.set_xlim(lo, hi)
    az = fig.add_subplot(gs[0, 1])
    bands(az)
    az.plot(ts, ps[:, 2], "-", color=COL_CMD, lw=5, alpha=0.55, label="commanded height", solid_capstyle="butt")
    if len(tm):
        az.plot(tm, pm[:, 2], "-", color=COL_C, lw=1.2, label="mocap")
    if len(te):
        az.plot(te, pe[:, 2], "-", color=COL_B, lw=1.2, label="EKF")
    az.set_ylabel("height z [m]")
    az.legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    ae = fig.add_subplot(gs[1, 1], sharex=az)
    bands(ae)
    top = 0.3
    for t_a, p_a, lab, col in ((te, pe, "EKF", COL_B), (tm, pm, "mocap", COL_C)):
        if len(t_a) < 2:
            continue
        sx = np.interp(t_a, ts, ps[:, 0])
        sy = np.interp(t_a, ts, ps[:, 1])
        d = np.hypot(p_a[:, 0] - sx, p_a[:, 1] - sy)
        ae.plot(t_a, d, "-", color=col, lw=1.2, label="%s: horizontal distance from the commanded point" % lab)
        if lab == "EKF":
            top = max(top, 3.0 * float(np.nanpercentile(d, 99)))
    ae.set_ylim(0, top)
    ae.set_ylabel("distance [m]")
    ae.set_xlabel("time since ARM [s]")
    ae.legend(loc="center left", bbox_to_anchor=(1.003, 0.5), fontsize=8, frameon=False)
    # ---- what the numbers mean: the phases and the commands, in words
    at = fig.add_subplot(gs[2, :])
    at.axis("off")
    rows = ["%d  %-17s %6.1f - %6.1f s" % (n, ph["name"], max(ph["start"], lo), min(ph["end"], hi)) for n, ph in enumerate(fly, 1)]
    cmds = ["%6.1f s  %s" % (t, label) for t, label in events if lo <= t <= hi]
    at.text(0.0, 1.0, "PHASES (numbers in the pictures)\n" + "\n".join(rows), va="top", fontsize=9, family="monospace")
    at.text(0.36, 1.0, "COMMANDS SENT (dotted lines in the time graph)\n" + "\n".join(cmds[:14]), va="top", fontsize=9, family="monospace")
    at.text(0.70, 1.0, "HOW TO READ\nthick coloured line = commanded path\narrows = direction it was told to go\ncircled number = start of that phase\n"
            "blue = EKF (what the controller flew on)\norange = mocap (reference)\ngrey dashed box = camera picture at flight height",
            va="top", fontsize=9)
    fig.suptitle("drone%d: commanded trajectory vs EKF vs mocap (real_mocap_camera)" % k, fontsize=13, x=0.01, ha="left")
    fig.savefig(path, dpi=100, bbox_inches="tight")
    plt.close(fig)
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run folder, logs/<simulation|hardware>/<case>/<run> (contains bag/)")
    ap.add_argument("--case", choices=CASES, default="")
    ap.add_argument("--drones", default="")
    ap.add_argument("--window", default="", help="a:b seconds on the graphs' time axis (0 = ARM); all = the whole recording (default: ARM to landed)")
    ap.add_argument("--cameras-file", default="")
    a = ap.parse_args(argv)
    run = os.path.abspath(a.run)
    bag = os.path.join(run, "bag")
    if not os.path.isdir(bag):
        sys.exit("no bag folder in %s" % run)
    info = read_run_info(run)
    case = a.case or info.get("case") or os.path.basename(os.path.dirname(run))
    if case not in CASES:
        sys.exit("unknown case '%s' (one of %s)" % (case, ", ".join(CASES)))
    sys.path.insert(0, HERE)
    import bag_reader                                                       # reads the bag (needs rclpy)
    wanted = set()
    ids = [int(d) for d in (a.drones or info.get("drones", "")).replace(" ", ",").split(",") if d.strip()]
    probe_ids = ids or [1, 2, 3, 4]
    for k in probe_ids:
        wanted |= {"/drone%d/controller/tracking" % k, "/drone%d/rpty" % k}
        for c in ("real_mocap", "real_camera"):
            t = actual_topics(c, k)
            wanted |= {t["pose"], t["vel_topic"]}
        wanted |= {"/drone%d/%s" % (k, n) for n in SENSOR_TOPICS}
        wanted.add("/raw_aruco_detection/drone%d/odom" % k)       # one per camera frame in which the drone's marker was found: for the detection-loss graph
    wanted |= {"/swarm/command", "/rosout"}                       # /rosout: the controller's log, where the phases come from
    data, texts, _, _, _ = bag_reader.read_bag(bag, wanted)
    if not ids:
        ids = find_drones({k: v for k, v in data.items() if v["t"].size})
    if not ids:
        sys.exit("no drone topics in the bag (was it recorded on the right ROS domain?)")
    events = command_events(texts)
    t_end = max([float(v["t"][-1]) for v in data.values() if len(v["t"])] or [0.0])
    phases = {k: drone_phases(texts, k, t_end) for k in ids}
    # one time axis for the whole flight: 0 = the first time a drone was armed (or flew); without a controller: the start of the recording
    starts = [p["start"] for k in ids for p in phases[k] if p["state"] == "READY_ARMED" or p["state"] in FLYING]
    zero = min(starts) if starts else 0.0
    for v in data.values():
        v["t"] = v["t"] - zero
    events = [(t - zero, label) for t, label in events]
    texts_z = [(t - zero, kind, text) for t, kind, text in texts]               # the log on the same time axis (the EKF states of the detection graph)
    for k in ids:
        for p in phases[k]:
            p["start"] -= zero
            p["end"] -= zero
    xlabel = "time since ARM [s]" if starts else "time since the recording started [s]"
    swarm = swarm_phases(texts, t_end)                          # the phases of the WHOLE swarm: the bands of every drone's graphs
    for p in swarm:
        p["start"] -= zero
        p["end"] -= zero
    out_dir = os.path.join(run, "plots")
    os.makedirs(out_dir, exist_ok=True)
    cam = None
    if case == "vision_test":
        cfile = a.cameras_file or info.get("cameras_file") or os.path.join(WS, "config", "localization", "calibration", "cameras_mocap.yaml")
        try:
            sys.path.insert(0, os.path.join(WS, "localization", "aruco_detection"))
            from aruco_detection.geometry import load_cameras
            c = load_cameras(cfile)["cameras"][0]
            cam = (c["R_wc"], np.asarray(c["c"], float))
        except Exception as exc:
            print("camera axes figure skipped: cannot read the camera pose (%s): %s" % (cfile, exc))
    offset = (0.0, 0.0, 0.0)
    mocap_cam = room_cam = None
    if case == "real_mocap_camera":
        mocap_cam, room_cam = run_camera_poses(run)
        with open(EVAL_YAML) as f:                              # where base_link is on the mocap body (the vision test's measured value)
            offset = yaml.safe_load(f)["truth"].get("body_to_base_m", offset)
    low, settings_note = run_settings(run)
    summary = []
    if case != "vision_test":
        print("controller settings: " + settings_note)
    if case != "real_mocap":                                    # the cases whose position comes from the camera + EKF
        ekf = sorted(glob.glob(os.path.join(run, "params", "ekf_*")))
        ekf_note = ("saved with the test: " + ", ".join(os.path.relpath(d, run) for d in ekf)) if ekf else "NOT SAVED with this test"
        print("EKF settings: " + ekf_note)
        summary.append("== EKF settings: %s\n" % ekf_note)
    if case != "vision_test":
        summary.append("== low level controller settings (%s)\n%s\n" % (settings_note, "\n".join("%-24s %s" % kv for kv in low.items())))
    for k in ids:
        tables = None
        if case == "real_mocap_camera":
            figs, tables = mocap_camera_figures(data, k, low, mocap_cam, room_cam, events, offset)
        else:
            figs = vision_figures(data, k, cam, events) if case == "vision_test" else flight_figures(data, case, k, low, events)
        if a.window == "all":
            window = None
        elif a.window:
            window = tuple(float(x) for x in a.window.split(":"))
        else:
            window = flight_window(phases[k])
        if case != "vision_test" and not phases[k]:
            print("drone%d: no phases in this recording (was the controller running?): the graphs have no phase bands" % k)
        bands = swarm or phases[k]                              # swarm phases as bands (the drone's own if the swarm logged none)
        marks = [(p["start"], "drone%d %s" % (k, p["name"])) for p in phases[k]] if swarm else None   # this drone's own changes
        # the drone's own sensors against the reference(s) of this experiment
        if case == "real_mocap_camera":
            room = mocap_to_room(data, k, mocap_cam, room_cam, offset)
            refs = [("EKF", data, "real_camera"), ("mocap", room, "real_mocap")]
        elif case in ("real_mocap", "vision_test"):
            refs = [("mocap", data, "real_mocap")]
        else:
            refs = [("EKF", data, "real_camera")]
        sensors = sensor_figures(data, k, refs, low if case == "real_mocap_camera" else None)   # + the commanded line (real_mocap_camera)
        t_sp, _ = series(data, "/drone%d/controller/tracking" % k, ["data[1]"])
        flown = case == "vision_test" or (t_sp is not None and len(t_sp) > 0)
        if not flown:                                           # nothing to compare with: say why instead of drawing empty graphs
            act = get_actual(data, "real_mocap" if case == "real_mocap" else "real_camera", k)
            note = "drone%d never flew: %s" % (k, why_not_flown(texts, k, phases[k], act["p"], arena_limits(run)))
            print(note + "\n   -> no set points, so no control, path or wave graphs for it")
            summary.append("== %s\n   no set points, so no control, path or wave graphs for it\n" % note)
            control = [f for f in figs if "setpoint" in f[0] or "command" in f[0]]
            figs = [f for f in figs if f not in control]
            old = [f[0] for f in control] + ["drone%d_phase_errors.png" % k, "drone%d_wave.png" % k]
            for name in old:                                    # left from an earlier run of this script
                if os.path.exists(os.path.join(out_dir, name)):
                    os.remove(os.path.join(out_dir, name))
            tables = [t for t in tables or [] if "estimation" in t[0]]
        for name, title, panels in figs + sensors:
            lines = draw(os.path.join(out_dir, name), title, panels, events, phases=bands, window=window, xlabel=xlabel, marks=marks)
            summary.append("== %s\n%s\n" % (name, "\n".join(lines)))
            print("wrote %s" % os.path.join(out_dir, name))
        dname = os.path.join(out_dir, "drone%d_detection.png" % k)     # when did the camera lose the marker?
        ok, dlines = detection_figure(dname, k, data, texts_z, phases[k], events, window, run)
        if ok:
            print("wrote %s" % dname)
            summary.append("== drone%d_detection.png: loss of the marker detection (no detection for more than %.2f s)\n%s\n" % (k, DETECT_GAP_S, "\n".join(dlines)))
        if case == "real_mocap_camera" and flown:                      # one picture of the commanded trajectory against what happened
            tname = os.path.join(out_dir, "drone%d_trajectory.png" % k)
            if trajectory_figure(tname, k, data, room, phases[k], events, window, run):
                print("wrote %s" % tname)
        if tables is None:
            tables = [("drone%d_phase_errors.png" % k, "drone%d (%s)" % (k, case), [p for _, _, ps in figs for p in ps])]
        for table_name, table_title, panels in tables:
            table = draw_phase_table(os.path.join(out_dir, table_name), table_title + "  (phases of the whole swarm)", panels, bands)
            if table:
                print("wrote %s" % os.path.join(out_dir, table_name))
                summary.append("== %s: %s   (phases: %s)\n%s\n" % (table_name, table_title, ", ".join(
                    "%s %.1f-%.1f s" % (p["name"], p["start"], p["end"]) for p in bands if p["state"] in FLYING), "\n".join(table)))
        sensor_panels = sensors[0][2] + sensors[1][2]
        sensor_name = "drone%d_sensor_phase_errors.png" % k
        table = draw_phase_table(os.path.join(out_dir, sensor_name), "drone%d: SENSOR difference, drone sensor - %s" % (k, refs[-1][0]),
                                 sensor_panels, bands)
        if table:
            print("wrote %s" % os.path.join(out_dir, sensor_name))
            summary.append("== %s: drone sensor - %s\n%s\n" % (sensor_name, refs[-1][0], "\n".join(table)))
    if case != "vision_test":                                   # the paths of all drones: where they were against where they were told to be
        if case == "real_mocap_camera":
            room = data
            for k in ids:
                room = mocap_to_room(room, k, mocap_cam, room_cam, offset)
            actuals = lambda k: [("EKF", data, "real_camera"), ("mocap", room, "real_mocap")]
        elif case == "real_mocap":
            actuals = lambda k: [("mocap", data, "real_mocap")]
        else:
            actuals = lambda k: [("EKF", data, "real_camera")]
        tracks = path_tracks(data, ids, actuals)
        for k in ids:                                           # circle / up-down tracking of every WAVE
            name = "drone%d_wave.png" % k
            lines = wave_figure(os.path.join(out_dir, name), k, phases[k], tracks[k]["cmd"][0], tracks[k]["cmd"][1], tracks[k]["actual"])
            if lines:
                print("wrote %s" % os.path.join(out_dir, name))
                summary.append("== %s\n%s" % (name, "\n".join(lines)))
        lines = ring_wave_figure(os.path.join(out_dir, "swarm_ring_wave.png"), ids, phases, tracks)
        if lines:
            print("wrote %s" % os.path.join(out_dir, "swarm_ring_wave.png"))
            summary.append("== swarm_ring_wave.png\n%s" % "\n".join(lines))
        for file, lines in mean_lap_figure(os.path.join(out_dir, "swarm_wave_mean_lap.png"), ids, phases, tracks):
            print("wrote %s" % file)
            summary.append("== %s: the average lap of a circular wave, actual against commanded\n%s" % (os.path.basename(file), "\n".join(lines)))
        if len(ids) > 1:                                       # every two drones: was the required gap (planner.min_gap) kept?
            if a.window == "all":
                sep_window = None if not data else (min(float(v["t"][0]) for v in data.values() if len(v["t"])),
                                                    max(float(v["t"][-1]) for v in data.values() if len(v["t"])))
            elif a.window:
                sep_window = tuple(float(x) for x in a.window.split(":"))
            else:
                sep_window = None
            name = "swarm_separation.png"
            lines = separation_figure(os.path.join(out_dir, name), ids, phases, swarm, tracks, events, run, window=sep_window, xlabel=xlabel)
            if lines:
                print("wrote %s" % os.path.join(out_dir, name))
                summary.append("== %s: the body gap of every two drones against min_gap\n%s\n" % (name, "\n".join(lines)))
            else:
                print("no separation graph: fewer than two drones with a position in this recording")
        whole, per_phase = path_rows(phases, ids)
        if a.window and a.window != "all":
            lo, hi = (float(x) for x in a.window.split(":"))
            whole, per_phase = ("seconds %g to %g" % (lo, hi), lo, hi), []
        if all(tr["cmd"][1] is None for tr in tracks.values()):
            print("no set points in this recording (nothing was flown): no path plots")
        else:
            for name, rows in (("swarm_paths.png", [whole]), ("swarm_paths_by_phase.png", per_phase)):
                if rows and draw_paths(os.path.join(out_dir, name), "all drones: commanded and actual paths (%s)" % case, tracks, rows):
                    print("wrote %s" % os.path.join(out_dir, name))
    with open(os.path.join(out_dir, "summary.txt"), "w") as f:
        f.write("run %s, case %s, drones %s\n\n%s" % (run, case, ids, "\n".join(summary)))
    print("\n" + "\n".join(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
