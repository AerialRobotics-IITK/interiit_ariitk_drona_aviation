#!/usr/bin/env python3
"""Plot EVERYTHING of a ros2 bag (sqlite3) into PNG figures, in the matching flight log folder.

  python3 plot_bag.py ~/.magis/bags/takeoff_20261126_223516
  python3 plot_bag.py <bag> --out flight_logs/20261126_223500      choose the folder yourself
  python3 plot_bag.py <bag> --topics /drone2/odom /drone2/magisros/state     only these topics
  python3 plot_bag.py                                              the newest bag in ~/.magis/bags

It needs rclpy and our message packages (to decode the bag), so run it in the container, which mounts the bag folder:
  make bag_plot [BAG=<folder name or path>]        (the wrapper in src/magis_bringup/debug/debug.mk)

Output folder: --out, else the flight log folder (flight_logs/<run>) whose start time (the folder name is UTC) is the last one before the
start of the bag and not more than 20 min earlier, else the bag folder. Inside it:  bag_<bagname>/
  00_overview.png      the curated picture: commands and arm state, position, speed, attitude (flight controller and mocap), altitude,
                       IMU, battery, RC sticks, controller output: every panel has the events (ARM / TAKEOFF / KILL ... and arm / disarm) as vertical lines
  <topic>.png          one figure per topic, one small plot for EVERY numeric field (constant fields are listed in the title); quaternions
                       also get roll / pitch / yaw in degrees
  events.txt           the commands, the arm / disarm changes and the /rosout messages with their times
"""
import argparse
import glob
import math
import os
import re
import sqlite3
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BAG_ROOT = os.path.expanduser("~/.magis/bags")
LOG_ROOT = os.path.join(HERE, "flight_logs")
SKIP_TYPES = ("sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2")
MAX_ARRAY = 20
DPI = 100


def flat(prefix, obj, out):
    """numeric leaves of a message dict -> out[name] = float. Short arrays are indexed, lists of messages: the first 4."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            if k in ("header", "frame_id", "child_frame_id"):
                continue
            flat(prefix + "." + k if prefix else k, v, out)
    elif isinstance(obj, (list, tuple, np.ndarray)):
        seq = list(obj)
        if seq and isinstance(seq[0], dict):
            for i, e in enumerate(seq[:4]):
                flat("%s[%d]" % (prefix, i), e, out)
        elif 0 < len(seq) <= MAX_ARRAY and isinstance(seq[0], (int, float, bool, np.integer, np.floating)):
            for i, e in enumerate(seq):
                out["%s[%d]" % (prefix, i)] = float(e)
    elif isinstance(obj, bool):
        out[prefix] = 1.0 if obj else 0.0
    elif isinstance(obj, (int, float, np.integer, np.floating)):
        out[prefix] = float(obj)


def euler(x, y, z, w):
    r = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    p = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    yw = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return r, p, yw


def add_euler(d):
    """quaternion fields (prefix.x .y .z .w, prefix ending in orientation / rotation) -> prefix.roll_deg / pitch_deg / yaw_deg"""
    for key in list(d):
        if key.endswith(".w"):
            pre = key[:-2]
            if pre.split(".")[-1].split("[")[0] in ("orientation", "rotation") and all(pre + s in d for s in (".x", ".y", ".z")):
                r, p, y = euler(d[pre + ".x"], d[pre + ".y"], d[pre + ".z"], d[key])
                d[pre + ".roll_deg"], d[pre + ".pitch_deg"], d[pre + ".yaw_deg"] = r, p, y


def read_bag(bag, only):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message
    dbs = sorted(glob.glob(os.path.join(bag, "*.db3")))
    if not dbs:
        raise SystemExit("no .db3 in %s" % bag)
    data, texts, types, skipped = {}, [], {}, {}
    t0 = None
    for db in dbs:
        con = sqlite3.connect(db)
        topics = {i: (n, t) for i, n, t in con.execute("select id, name, type from topics")}
        first = con.execute("select min(timestamp) from messages").fetchone()[0]
        if first is not None:
            t0 = first if t0 is None else min(t0, first)
        classes = {}
        for tid, ts, raw in con.execute("select topic_id, timestamp, data from messages order by timestamp"):
            name, typ = topics[tid]
            types[name] = typ
            if (only and name not in only) or typ in SKIP_TYPES:
                skipped[name] = skipped.get(name, 0) + 1
                continue
            try:
                cls = classes.get(typ) or classes.setdefault(typ, get_message(typ))
                msg = message_to_ordereddict(deserialize_message(raw, cls))
            except Exception as exc:                       # unknown message type here
                skipped[name] = skipped.get(name, 0) + 1
                continue
            if name == "/rosout":
                texts.append((ts, "log", "%s: %s" % (msg.get("name", ""), msg.get("msg", ""))))
                continue
            if name == "/swarm/command":
                texts.append((ts, "command", str(msg.get("data", ""))))
            row = {}
            flat("", msg, row)
            add_euler(row)
            data.setdefault(name, {"t": [], "rows": []})
            data[name]["t"].append(ts)
            data[name]["rows"].append(row)
    out = {}
    for name, v in data.items():
        t = (np.array(v["t"], dtype=np.float64) - t0) / 1e9
        keys = []
        for r in v["rows"]:
            for k in r:
                if k not in keys:
                    keys.append(k)
        out[name] = {"t": t, "f": {k: np.array([r.get(k, np.nan) for r in v["rows"]]) for k in keys}}
    texts = [((ts - t0) / 1e9, kind, s) for ts, kind, s in texts]
    return out, texts, types, skipped, t0


def events_of(data, texts):
    ev = [(t, s) for t, kind, s in texts if kind == "command"]
    for name, v in data.items():
        if name.endswith("/magisros/state") and "armed" in v["f"]:
            a = v["f"]["armed"]
            for i in range(1, len(a)):
                if a[i] != a[i - 1]:
                    ev.append((v["t"][i], "ARMED" if a[i] else "DISARMED"))
    return sorted(ev)


def mark(ax, events, labels=False):
    top = ax.get_ylim()[1]
    for t, s in events:
        ax.axvline(t, color="k", ls=":", lw=0.9, alpha=0.7)
        if labels:
            ax.text(t, top, s, rotation=90, va="top", ha="right", fontsize=7)


def fname(topic):
    return topic.strip("/").replace("/", "_") or "root"


def topic_figure(name, v, events, out_dir):
    f = v["f"]
    const = [k for k, a in f.items() if np.nanmax(a) - np.nanmin(a) < 1e-12]
    keys = [k for k in f if k not in const]
    if not keys:
        return None
    ncol = 3
    nrow = (len(keys) + ncol - 1) // ncol
    fig, axes = plt.subplots(nrow, ncol, figsize=(5 * ncol, 2.2 * nrow + 1.0), sharex=True, squeeze=False)
    for ax, k in zip(axes.flat, keys):
        ax.plot(v["t"], f[k], lw=0.9)
        ax.set_title(k, fontsize=8)
        ax.grid(alpha=0.3)
        mark(ax, events)
    for ax in list(axes.flat)[len(keys):]:
        ax.axis("off")
    for ax in axes[-1]:
        ax.set_xlabel("t [s]")
    rate = (len(v["t"]) - 1) / max(v["t"][-1] - v["t"][0], 1e-9)
    title = "%s   (%d messages, %.1f Hz)" % (name, len(v["t"]), rate)
    if const:
        title += "\nconstant: " + ", ".join("%s=%.4g" % (k, f[k][0]) for k in const[:8]) + (" ..." if len(const) > 8 else "")
    fig.suptitle(title, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    path = os.path.join(out_dir, fname(name) + ".png")
    fig.savefig(path, dpi=DPI)
    plt.close(fig)
    return path


def overview(data, events, texts, out_dir, bagname):
    panels = []                                           # (ylabel, [(topic, field, label)])
    drones = sorted({int(m.group(1)) for n in data for m in [re.match(r"^/drone(\d+)/", n)] if m})
    for k in drones:
        p = "/drone%d" % k
        panels += [
            ("drone%d position [m]" % k, [(p + "/odom", "pose.pose.position." + c, c) for c in "xyz"]),
            ("drone%d velocity [m/s]" % k, [(p + "/odom", "twist.twist.linear." + c, "v" + c) for c in "xyz"]),
            ("drone%d attitude of the flight controller (as logged)" % k, [(p + "/magisros/attitude", "vector." + c, a) for c, a in zip("xyz", ("roll", "pitch", "yaw"))]),
            ("drone%d altitude of the flight controller [m]" % k, [(p + "/magisros/altitude", "altitude", "altitude"), (p + "/magisros/altitude", "vario", "vario [m/s]")]),
            ("drone%d IMU acceleration [m/s2]" % k, [(p + "/magisros/imu/data", "linear_acceleration." + c, "a" + c) for c in "xyz"]),
            ("drone%d IMU rate [rad/s]" % k, [(p + "/magisros/imu/data", "angular_velocity." + c, "w" + c) for c in "xyz"]),
            ("drone%d battery" % k, [(p + "/magisros/battery", "voltage", "voltage [V]"), (p + "/magisros/battery", "current", "current [A]")]),
            ("drone%d RC channels the flight controller sees [us]" % k, [(p + "/magisros/rc/in", "channels[%d]" % i, "ch%d" % i) for i in range(8)]),
            ("drone%d flags" % k, [(p + "/magisros/state", f, f) for f in ("armed", "ok_to_arm", "low_battery", "crash", "signal_loss")]),
            ("drone%d controller output rpty [us]" % k, [(p + "/rpty", f, f) for f in ("roll", "pitch", "throttle", "yaw")]),
            ("drone%d mocap attitude [deg]" % k, [("/real/mocap/drone%d/pose" % k, "pose.orientation." + c, c[:-4]) for c in ("roll_deg", "pitch_deg", "yaw_deg")]),
            ("drone%d mocap position [m]" % k, [("/real/mocap/drone%d/pose" % k, "pose.position." + c, c) for c in "xyz"]),
        ]
    panels = [(yl, [s for s in ser if s[0] in data and s[1] in data[s[0]]["f"]]) for yl, ser in panels]
    panels = [(yl, ser) for yl, ser in panels if ser]
    if not panels:
        return None
    fig, axes = plt.subplots(len(panels), 1, figsize=(12, 2.3 * len(panels) + 0.8), sharex=True, squeeze=False)
    for ax, (yl, ser) in zip(axes[:, 0], panels):
        for topic, field, label in ser:
            v = data[topic]
            ax.plot(v["t"], v["f"][field], lw=1.0, label=label)
        ax.set_ylabel(yl, fontsize=7)
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left", fontsize=7, ncol=8)
        mark(ax, events, labels=ax is axes[0, 0])
    axes[-1, 0].set_xlabel("t [s] from the first message of the bag")
    fig.suptitle("%s: overview (dotted lines = events, see events.txt)" % bagname, fontsize=10, y=0.999)
    fig.tight_layout(rect=(0, 0, 1, 0.975))
    path = os.path.join(out_dir, "00_overview.png")
    fig.savefig(path, dpi=DPI)
    plt.close(fig)
    return path


def pick_out(bag, t0_ns):
    """the flight log folder (name = UTC start time) that started last before the bag, at most 20 min earlier"""
    from datetime import datetime, timezone
    start = datetime.fromtimestamp(t0_ns / 1e9, tz=timezone.utc).replace(tzinfo=None)
    best = None
    for d in glob.glob(os.path.join(LOG_ROOT, "2*")):
        try:
            when = datetime.strptime(os.path.basename(d), "%Y%m%d_%H%M%S")
        except ValueError:
            continue
        delta = (start - when).total_seconds()
        if -5 <= delta <= 20 * 60 and (best is None or delta < best[0]):
            best = (delta, d)
    return best[1] if best else bag


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", nargs="?", help="bag folder (default: the newest in ~/.magis/bags)")
    ap.add_argument("--out", help="output folder (default: the matching flight_logs/<run>)")
    ap.add_argument("--topics", nargs="*", help="only these topics")
    a = ap.parse_args(argv[1:])
    bag = a.bag
    if not bag:
        bags = sorted(glob.glob(os.path.join(BAG_ROOT, "*/metadata.yaml")), key=os.path.getmtime)
        if not bags:
            raise SystemExit("no bag in %s" % BAG_ROOT)
        bag = os.path.dirname(bags[-1])
    bag = os.path.abspath(os.path.expanduser(bag))
    name = os.path.basename(bag.rstrip("/"))
    data, texts, types, skipped, t0 = read_bag(bag, set(a.topics or []))
    if not data:
        raise SystemExit("%s: no plottable messages (empty bag, or only images)" % bag)
    out = os.path.abspath(a.out) if a.out else pick_out(bag, t0)
    out_dir = os.path.join(out, "bag_" + name)
    os.makedirs(out_dir, exist_ok=True)
    events = events_of(data, texts)
    made = []
    p = overview(data, events, texts, out_dir, name)
    if p:
        made.append(p)
    for topic in sorted(data):
        p = topic_figure(topic, data[topic], events, out_dir)
        if p:
            made.append(p)
    with open(os.path.join(out_dir, "events.txt"), "w") as f:
        f.write("bag %s  (first message = t 0)\n\n" % name)
        for t, kind, s in sorted(texts):
            f.write("t=%8.2f s  %-8s %s\n" % (t, kind, s))
        for t, s in events:
            if s in ("ARMED", "DISARMED"):
                f.write("t=%8.2f s  %-8s %s\n" % (t, "state", s))
        f.write("\ntopics:\n")
        for n in sorted(types):
            cnt = len(data[n]["t"]) if n in data else 0
            f.write("  %-48s %-45s %6d%s\n" % (n, types[n], cnt, "  (not plotted)" if n not in data else ""))
    print("%d figures + events.txt -> %s" % (len(made), out_dir))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
