#!/usr/bin/env python3
"""The topic checklist of ./docker/scripts/swarm_up.sh (its "topic checklist (live)" pane) as one JSON line per second on stdout.

    python3 topic_board.py --profile gazebo-camera --ws /path/to/drone/repo --ids 1,2

Runs in a ROS container of this console (tools/launcher.py starts it while a swarm starts). It uses the drone repository's
own start_gates.py and start_ros.py (read only), so the topics and the rules are those of the swarm_up pane; only the
output is different: the pane cuts its lines to its width, this gives everything.

A line: { "t", "profile", "groups": [{ "name", "title", "count", "of", "ok", "members": [{ "name", "ok", "optional" }],
"note", "ids" }], "missing": [...] }. ids (the camera group): { "<marker id>": share of frames in %, ... } or null.
"""
import argparse
import json
import os
import subprocess
import sys
import time

SILENCE_S = 1.0    # s without a message: not flowing (as on the pane)
ID_WINDOW_S = 3.0  # s over which the share of frames with an ArUco id is counted
ID_HOLD_S = 1.0    # s an id stays listed after it was last seen


def bodies_of(ws):
    """the mocap body names of config/real.yaml, as `make` gives them to the monitor ('' when there are none)"""
    scripts = os.path.join(ws, "docker", "scripts")
    try:
        out = subprocess.run(["python3", os.path.join(scripts, "real_config.py"), "mocap.receiver.body_names",
                              os.path.join(ws, "config", "real.yaml")],
                             capture_output=True, text=True, timeout=10)
        return out.stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--profile", required=True)
    p.add_argument("--ws", required=True)
    p.add_argument("--ids", required=True)
    a = p.parse_args()
    sys.path.insert(0, os.path.join(a.ws, "safety", "preflight"))  # start_gates.py
    sys.path.insert(0, os.path.join(a.ws, "docker", "scripts"))  # start_ros.py
    import start_gates as g  # noqa: E402  (the drone repository's)
    import start_ros as r  # noqa: E402

    ns = argparse.Namespace(profile=a.profile, ws=a.ws, ids=a.ids, bodies=bodies_of(a.ws), env="real")
    env, pipeline, ids, bodies, vision = r.context(ns)
    items = g.all_items(env, pipeline, ids, bodies, vision, False)
    watcher = r.Watcher(items)
    last = 0.0
    while True:
        watcher.spin(0.2)
        now = time.time()
        if now - last < 1.0:
            continue
        last = now
        groups, missing = [], []
        for grp, its in g.groups(items):
            members = []
            for it in its:
                m = next((x for x in members if x["name"] == it["member"]), None)
                if m is None:
                    m = {"name": it["member"], "ok": True, "optional": True, "ids": None}
                    members.append(m)
                shown = dict(it, max_age=SILENCE_S if it["max_age"] <= g.FRESH else it["max_age"])
                ok = g.is_ok(shown, watcher.ob.get(it["topic"]), now)
                if not it["optional"]:
                    m["optional"] = False
                if not ok and (not it["optional"] or m["optional"]):
                    m["ok"] = False
                hist = (watcher.ob.get(it["topic"]) or {}).get("ids_hist")
                if hist is not None:  # ids seen in the last seconds: a marker lost for one frame does not blink
                    recent = [s for t, s in hist if now - t <= ID_WINDOW_S]
                    held = set().union(*[s for t, s in hist if now - t <= ID_HOLD_S])
                    m["ids"] = {str(i): round(100.0 * sum(i in s for s in recent) / len(recent)) for i in sorted(held)} \
                        if ok and recent else ({} if ok else None)
            required = [m for m in members if not m["optional"]]
            count = sum(1 for m in required if m["ok"])
            ids_seen = next((m["ids"] for m in members if m["ids"] is not None), None)
            for m in members:
                if not m["ok"] and not m["optional"]:
                    missing.append("%s %s" % (r.TITLES.get(grp, grp), m["name"]))
            groups.append({
                "name": grp, "title": r.TITLES.get(grp, grp), "count": count, "of": len(required), "ok": count == len(required),
                "members": [{"name": m["name"], "ok": m["ok"], "optional": m["optional"]} for m in members],
                "note": r.NOTES.get(grp, ""), "ids": ids_seen if grp in ("camera", "detection") else None,
            })
        print(json.dumps({"t": now, "profile": a.profile, "groups": groups, "missing": missing}), flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
