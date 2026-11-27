#!/usr/bin/env python3
"""Graphs of one recorded test (analysis/<case>/<run>/bag), the same way for the four experiments.

  analyze.py <run folder> [--case real_mocap|real_camera|gazebo_camera|vision_test] [--drones 1,2] [--window 10:40]
             [--cameras-file calibration/output/cameras_mocap.yaml]
  (use the wrapper:  ./analyze.sh <case> [run])      it needs rclpy to read the bag: it runs in the container.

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
Every graph has two curves on ONE continuous time axis (0 = ARM). The coloured bands are the phases of THAT drone (ARMED, TAKEOFF, HOVER,
FORMATION, WAVE, LANDING), read from the controller's log; each band shows the rms difference of that phase (red = the worst phase), dotted
lines are the commands. drone<K>_phase_errors.png: a table of the difference of every quantity in every phase, the worst one framed.
Also summary.txt in the same folder (plots/): the numbers of every graph.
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
WS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
CASES = ("real_mocap", "real_camera", "gazebo_camera", "vision_test")
LOW_LEVEL_YAML = os.path.join(WS, "src", "magis_swarm_control", "config", "low_level_controller.yaml")
RAD2DEG = 180.0 / math.pi
COL_A, COL_B = "#111111", "#1f6fd1"        # first curve (the set point / the mocap), second curve (what the drone did / the EKF)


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

def panel(title, unit, a, b, angle=False):
    """One graph = two curves. a, b = (label, t, y); the difference is taken on the times of the first one."""
    return dict(title=title, unit=unit, a=a, b=b, angle=angle)


PHASE_NAMES = {"DISCONNECTED": "disconnected", "NOT_READY": "not ready", "READY_DISARMED": "ready", "READY_ARMED": "ARMED",
               "TAKING_OFF": "TAKEOFF", "HOVER": "HOVER", "FORMATION_MAKING_CIRCLE": "FORMATION circle",
               "FORMATION_MAKING_LINEAR": "FORMATION line", "WAVE": "WAVE", "LANDING": "LANDING", "LANDED": "landed"}
PHASE_COLOURS = {"READY_ARMED": "#bdbdbd", "TAKING_OFF": "#ff9800", "HOVER": "#4caf50", "FORMATION_MAKING_CIRCLE": "#9c27b0",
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
    (_, ta, ya), (_, tb, yb) = panel_["a"], panel_["b"]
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


def draw(path, suptitle, panels, events, phases=None, window=None, xlabel="time [s]"):
    """One continuous time axis for the whole flight: every graph is a full-width row, the drone's phases are coloured bands with their
    names on top, and in each band the rms difference of that phase (the worst phase of a graph in red)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    phases = phases or []
    n = len(panels)
    fig, axes = plt.subplots(n, 1, figsize=(18, 2.15 * n + 1.6), squeeze=False, sharex=True)
    axes = axes[:, 0]
    if window is None:
        ends = [x for pn in panels for c in (pn["a"], pn["b"]) if len(c[1]) for x in (c[1][0], c[1][-1])]
        window = (min(ends), max(ends)) if ends else (0.0, 1.0)
    span = max(window[1] - window[0], 1e-3)
    flying, rows = phase_table(panels, phases)
    lines = []
    for r, (ax, pn) in enumerate(zip(axes, panels)):
        (la, ta, ya), (lb, tb, yb) = pn["a"], pn["b"]
        for ph in phases:
            if ph["end"] < window[0] or ph["start"] > window[1]:
                continue
            ax.axvspan(ph["start"], ph["end"], color=PHASE_COLOURS.get(ph["state"], "#ffffff"), alpha=0.13, lw=0)
            ax.axvline(ph["start"], color="#777777", lw=0.7)
        ax.plot(*_gaps(ta, ya), "-", color=COL_A, lw=1.3, label=la)
        ax.plot(*_gaps(tb, yb), "-", color=COL_B, lw=1.0, label=lb)
        diff = difference(ya, resample(tb, yb, ta), pn["angle"]) if len(ta) and len(tb) else None
        text = pn["title"] + (" [%s]" % pn["unit"] if pn["unit"] else "")
        if diff:
            text += "      whole recording: rms %.3g  max %.3g" % diff
        lines.append("%-34s %s" % (pn["title"], ("rms %.4g  max %.4g %s" % (diff + (pn["unit"],))) if diff else "no data on both curves"))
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
        for t, label in events:
            ax.axvline(t, color="#222222", lw=0.6, ls=":")
    for t, label in events:                      # the commands that were sent (dotted lines), their names in the first graph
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


def vision_figures(data, k, cam, events):
    """EKF against the drone's own mocap body: room axes, and camera axes if the camera pose is known."""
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
                ps.append(panel((group + " " + nm).strip() if group else nm, unit, a, b, angle=not group))
        figs.append(("drone%d_ekf_vs_mocap_%s.png" % (k, frame),
                     "drone%d: EKF vs mocap, %s axes (vision test)" % (k, "room (mocap)" if frame == "room" else "camera"), ps))
    return figs


# ------------------------------------------------------------------------------------------------ main

def load_low_level(path=LOW_LEVEL_YAML):
    with open(path) as f:
        doc = yaml.safe_load(f)
    return dict(doc["swarm_control_node"]["ros__parameters"]["low_level"])


def run_settings(run):
    """The controller settings of a test -> (low level values, text saying where they come from). They are saved into <run>/params/<time>/
    each time the controller starts; a test without them (recorded before, or without a controller) uses today's file, which may differ."""
    saved = sorted(glob.glob(os.path.join(run, "params", "*", "low_level_controller.yaml")))
    if not saved:
        return load_low_level(), "NOT SAVED with this test: today's low_level_controller.yaml is used (it may differ from the one flown)"
    note = "saved with the test: %s" % os.path.relpath(os.path.dirname(saved[-1]), run)
    values = [load_low_level(p) for p in saved]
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


def command_events(texts):
    keep = ("ARM", "TAKEOFF", "LAND", "KILL", "FORMATION", "WAVE", "GOTO", "STOP")
    return [(t, s.split()[0] if s else s) for t, kind, s in texts if kind == "command" and s and s.split()[0].upper() in keep]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run", help="run folder, analysis/<case>/<run> (contains bag/)")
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
    for k in ids:
        for p in phases[k]:
            p["start"] -= zero
            p["end"] -= zero
    xlabel = "time since ARM [s]" if starts else "time since the recording started [s]"
    out_dir = os.path.join(run, "plots")
    os.makedirs(out_dir, exist_ok=True)
    cam = None
    if case == "vision_test":
        cfile = a.cameras_file or info.get("cameras_file") or os.path.join(WS, "calibration", "output", "cameras_mocap.yaml")
        try:
            sys.path.insert(0, os.path.join(WS, "src", "aruco_detection"))
            from aruco_detection.geometry import load_cameras
            c = load_cameras(cfile)["cameras"][0]
            cam = (c["R_wc"], np.asarray(c["c"], float))
        except Exception as exc:
            print("camera axes figure skipped: cannot read the camera pose (%s): %s" % (cfile, exc))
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
        figs = vision_figures(data, k, cam, events) if case == "vision_test" else flight_figures(data, case, k, low, events)
        if a.window == "all":
            window = None
        elif a.window:
            window = tuple(float(x) for x in a.window.split(":"))
        else:
            window = flight_window(phases[k])
        if case != "vision_test" and not phases[k]:
            print("drone%d: no phases in this recording (was the controller running?): the graphs have no phase bands" % k)
        for name, title, panels in figs:
            lines = draw(os.path.join(out_dir, name), title, panels, events, phases=phases[k], window=window, xlabel=xlabel)
            summary.append("== %s\n%s\n" % (name, "\n".join(lines)))
            print("wrote %s" % os.path.join(out_dir, name))
        table_name = "drone%d_phase_errors.png" % k
        table = draw_phase_table(os.path.join(out_dir, table_name), "drone%d (%s)" % (k, case), [p for _, _, ps in figs for p in ps], phases[k])
        if table:
            print("wrote %s" % os.path.join(out_dir, table_name))
            summary.append("== %s   (phases: %s)\n%s\n" % (table_name, ", ".join("%s %.1f-%.1f s" % (p["name"], p["start"], p["end"])
                                                          for p in phases[k] if p["state"] in FLYING), "\n".join(table)))
    with open(os.path.join(out_dir, "summary.txt"), "w") as f:
        f.write("run %s, case %s, drones %s\n\n%s" % (run, case, ids, "\n".join(summary)))
    print("\n" + "\n".join(summary))
    return 0


if __name__ == "__main__":
    sys.exit(main())
