"""Reading a rosbag2 (sqlite3) recording into plain numpy series, for analyze.py. Needs rclpy and our message packages (run in the container).

  read_bag(bag folder, wanted topics or None) -> (data, texts, types, skipped, t0)
  data[topic] = {"t": seconds since the first message of the bag, "f": {field name: array}}; quaternions also get roll / pitch / yaw.
  texts = [(t, "log" | "command", text)]: the /rosout messages ("node: message") and the /swarm/command strings.
"""
import glob
import os
import sqlite3

import numpy as np

SKIP_TYPES = ("sensor_msgs/msg/CompressedImage", "sensor_msgs/msg/Image", "sensor_msgs/msg/PointCloud2")
MAX_ARRAY = 20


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
    # bag/late_<n>/: topics the main recorder missed, recorded by record_run.py's extra recorders (same clock, merged below)
    dbs = sorted(glob.glob(os.path.join(bag, "*.db3"))) + sorted(glob.glob(os.path.join(bag, "late_*", "*.db3")))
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
            except Exception:                              # unknown message type here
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
