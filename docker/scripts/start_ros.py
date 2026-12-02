#!/usr/bin/env python3
"""ROS side of `make start` (runs inside the container, see start_gates.py for the topic lists).

  start_ros.py gate STEP --profile P --ws WS --ids 1,3 --bodies a,b [--timeout 60]
        waits until every required topic of STEP flows (for STABLE_S without a gap); exit 0 = ok, 1 = timeout (prints what is missing and why)
  start_ros.py monitor  --profile P --ws WS --ids ... --bodies ...
        live compact checklist of all topics of the profile (pane 3 of the tmux session)
"""
import argparse
import collections
import os
import shutil
import sys
import time
from collections import deque

import rclpy
from rosidl_runtime_py.utilities import get_message
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "safety", "preflight"))
import start_gates as g                                         # noqa: E402


class Watcher:
    def __init__(self, items):
        rclpy.init()
        self.node = rclpy.create_node("start_watcher_%d" % int(time.time() * 1000 % 100000))
        self.items = items
        self.ob = {}
        self.subs = {}
        self._disc = 0.0

    def _make_cb(self, topic, kind):
        def cb(msg):
            o = self.ob.setdefault(topic, {"last": None, "connected": None, "stamps": deque(maxlen=400)})
            now = time.time()
            o["last"] = now
            o["stamps"].append(now)
            if kind == "connected":
                o["connected"] = bool(getattr(msg, "connected", False))
            if hasattr(msg, "markers"):                          # a detector message: which ArUco ids are in view right now
                o.setdefault("ids_hist", deque(maxlen=200)).append((now, set(int(m.id) for m in msg.markers)))
        return cb

    def spin(self, dt=0.1):
        rclpy.spin_once(self.node, timeout_sec=dt)
        now = time.time()
        if now - self._disc > 1.0:                               # late discovery: subscribe as soon as a publisher shows up
            self._disc = now
            names = dict(self.node.get_topic_names_and_types())
            for it in self.items:
                if it["topic"] in self.subs or it["topic"] not in names:
                    continue
                try:
                    msg_t = get_message(names[it["topic"]][0])
                except Exception:                                # type not known in this workspace
                    continue
                self.subs[it["topic"]] = self.node.create_subscription(
                    msg_t, it["topic"], self._make_cb(it["topic"], it["kind"]), qos_profile_sensor_data)

    def rate(self, topic, now):
        o = self.ob.get(topic)
        return 0.0 if not o else sum(1 for t in o["stamps"] if now - t <= 1.0)


def context(a):
    if a.profile == "camera-test":                              # make camera_test: the camera and the detector only, no use case
        return a.env, ["camera"], [], [], False
    prof = g.load_profile(a.ws, a.profile)
    env, pipeline, _ = g.pipeline_of(prof)
    return env, pipeline, g.parse_ids(a.ids), g.parse_bodies(a.bodies), g.is_vision(prof)


def gate(a):
    env, pipeline, ids, bodies, vision = context(a)
    items = g.gate_items(a.step, env, pipeline, ids, bodies, vision, a.profile == "camera-test")
    w = Watcher(items)
    start = time.time()
    ok_since = None
    last_print = 0.0
    print("waiting for %d topics of step '%s' (timeout %.0f s)" % (len([i for i in items if not i["optional"]]), a.step, a.timeout), flush=True)
    while time.time() - start < a.timeout:
        w.spin()
        now = time.time()
        ok, missing = g.evaluate(items, w.ob, now)
        ok_since = (ok_since or now) if ok else None
        if ok and now - ok_since >= g.STABLE_S:
            print("%s ok after %.0f s" % (a.step, now - start), flush=True)
            return 0
        if now - last_print > 3.0:
            last_print = now
            print("%s: still waiting for %s" % (a.step, ", ".join(i["label"] + " (" + i["group"] + ")" for i in missing[:4]) or "a stable signal"), flush=True)
    ok, missing = g.evaluate(items, w.ob, time.time())
    by = collections.OrderedDict()                              # one entry per drone / body: "drones drone1 (state, imu/data, ...)"
    for i in missing:
        tail = i["topic"].split("/" + i["member"] + "/", 1)[1] if "/" + i["member"] + "/" in i["topic"] else i["topic"]
        by.setdefault((i["group"], i["member"]), []).append(tail)
    print("FAILED %s after %.0f s. Missing: %s" % (a.step, a.timeout, "; ".join(
        "%s %s (%s)" % (g_, m_, ", ".join(t)) for (g_, m_), t in by.items())), flush=True)
    hints = []
    for i in missing:
        if i["hint"] and i["hint"] not in hints:
            hints.append(i["hint"])
    for h in hints[:2]:
        print("  look at: " + h, flush=True)
    return 1


TITLES = {"mocap": "MOCAP", "camera": "CAMERA", "detection": "DETECTION", "raw": "RAW", "drones": "DRONES", "ekf": "EKF", "odom": "ODOM"}
NOTES = {"mocap": "pose + velocity of each rigid body", "detection": "ArUco detector: markers and the picture with the boxes", "drones": "MSP connected, imu, attitude, altitude",
         "ekf": "/ekf2/droneK/odom", "odom": "/droneK/odom", "raw": "/raw_aruco_detection/droneK/odom"}
COL = {"ok": "32", "bad": "31", "opt": "90", "dim": "90", "head": "1"}
SILENCE_S = 1.0                                                # s without a message -> false on the board
ID_WINDOW_S = 3.0                                              # s over which the % of frames per ArUco id is counted
ID_HOLD_S = 1.0                                                # s an ArUco id stays listed after it was last seen
NAME_W = 8                                                     # fixed column width: nothing moves when a value changes


def fit(segments, width):
    """[(text, color)] -> one line cut to `width` visible characters (never wrapped), colored."""
    out, used = "", 0
    for text, col in segments:
        text = text[:max(0, width - used)]
        used += len(text)
        out += "\x1b[%sm%s\x1b[0m" % (COL.get(col, col), text) if text else ""
    return out


def monitor(a):
    env, pipeline, ids, bodies, vision = context(a)
    camera_test = a.profile == "camera-test"
    items = g.all_items(env, pipeline, ids, bodies, vision, camera_test)
    w = Watcher(items)
    sys.stdout.write("\x1b[?1049h\x1b[?25l\x1b[2J")          # own screen, no cursor: the pane is a fixed board, redrawn in place
    last = 0.0
    try:
        while rclpy.ok():
            w.spin(0.2)
            now = time.time()
            if now - last < 1.0:
                continue
            last = now
            width = max(40, shutil.get_terminal_size((80, 24)).columns)
            rows = [[("profile %s" % a.profile, "head"), ("    true = flowing, ", "dim"), ("false", "bad"), (" = missing, ", "dim"), ("grey", "opt"), (" = optional", "dim")]]
            bad = []
            for grp, its in g.groups(items):
                members = []
                for it in its:
                    m = next((x for x in members if x["name"] == it["member"]), None)
                    if m is None:
                        m = {"name": it["member"], "ok": True, "optional": True, "ids": None}
                        members.append(m)
                    shown = dict(it, max_age=SILENCE_S if it["max_age"] <= g.FRESH else it["max_age"])                        # the board turns false after SILENCE_S without a message
                    ok = g.is_ok(shown, w.ob.get(it["topic"]), now)
                    if not it["optional"]:
                        m["optional"] = False
                    if not ok and (not it["optional"] or m["optional"]):
                        m["ok"] = False
                    hist = (w.ob.get(it["topic"]) or {}).get("ids_hist")
                    if hist is not None:                                       # ids seen in the last second: a marker lost for one frame does not blink
                        recent = [s for t, s in hist if now - t <= ID_WINDOW_S]
                        now_ids = set().union(*[s for t, s in hist if now - t <= ID_HOLD_S])     # still in view: seen within the last second
                        m["ids"] = {i: round(100.0 * sum(i in s for s in recent) / len(recent)) for i in sorted(now_ids)} if ok and recent else ({} if ok else None)
                req = [m for m in members if not m["optional"]]
                n_ok = sum(1 for m in req if m["ok"])
                all_ok = n_ok == len(req)
                row = [("%-10s" % TITLES.get(grp, grp), "head"), ("%d/%-2d " % (n_ok, len(req)), "dim"),
                       ("%-6s" % ("true" if all_ok else "false"), "ok" if all_ok else "bad")]
                for m in members:
                    state = "true" if m["ok"] else "false"
                    col = ("ok" if m["ok"] else "bad") if not m["optional"] else ("ok" if m["ok"] else "opt")
                    row += [("%-*s" % (NAME_W, m["name"]), "head" if not m["optional"] else "opt"), ("%-6s" % state, col)]
                    if not m["ok"] and not m["optional"]:
                        bad.append("%s %s" % (TITLES.get(grp, grp), m["name"]))
                rows.append(row)
                ids_seen = next((m["ids"] for m in members if m["ids"] is not None), None)
                if grp == ("detection" if camera_test else "camera"):         # always present: the line does not appear and disappear
                    rows.append([("       ArUco ids in view, share of frames: ", "dim"), (",  ".join("id %d: %d%%" % (i, pc) for i, pc in ids_seen.items()) if ids_seen else "none", "ok" if ids_seen else "opt")])
                elif grp in NOTES:
                    rows.append([("       " + NOTES[grp], "dim")])
            rows.append([])
            rows.append([("all required topics flowing", "ok")] if not bad else [("missing: " + ", ".join(bad[:6]), "bad")])
            sys.stdout.write("\x1b[H" + "".join(fit(r_, width) + "\x1b[K\n" for r_ in rows) + "\x1b[J")
            sys.stdout.flush()
    finally:
        sys.stdout.write("\x1b[?25h\x1b[?1049l")
    return 0


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["gate", "monitor"])
    p.add_argument("step", nargs="?", default="")
    p.add_argument("--profile", required=True)
    p.add_argument("--ws", required=True)
    p.add_argument("--ids", required=True)
    p.add_argument("--bodies", default="")
    p.add_argument("--timeout", type=float, default=60.0)
    p.add_argument("--env", default="real")                      # only for the profile camera-test (make camera_test): real | gazebo
    a = p.parse_args()
    try:
        return gate(a) if a.mode == "gate" else monitor(a)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
