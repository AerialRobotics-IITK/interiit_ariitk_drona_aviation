"""What `make start` waits for: the readiness gates of each step of a profile (plain Python, no ROS, unit tested).

A GATE is the list of topics that must be flowing (fresh messages) before the next step is started. The same lists are shown, live and
compact, by topic_monitor.py (pane 3 of the tmux session), so you see exactly which topic is still missing.

An item is a dict:  group (a line of the checklist), label (short name), topic, kind ("fresh" | "connected": the message's
`connected` field must be true), max_age (s: how old the last message may be), optional (shown, never blocks), hint (what to look at).
"""
import os

import yaml

FRESH = 1.5            # s: a topic is flowing when its last message is younger than this
PIPELINE = ("mocap", "camera", "drones", "ekf_fusion")      # the steps that are started one by one, in this order
STABLE_S = 2.0         # a gate is passed when it has been ok for this long without a gap (no flapping)


def load_profile(ws, name):
    with open(os.path.join(ws, "src", "magis_bringup", "profiles", name + ".yaml")) as f:
        return yaml.safe_load(f) or {}


def pipeline_of(profile):
    """(env, [steps to start in order], controller?) of a profile: the steps of the profile that start a process the chain needs."""
    steps = profile.get("steps") or []
    return profile.get("env", "real"), [s for s in PIPELINE if s in steps], "controller" in steps


def drone_body(k):
    return "drone%d" % k


def parse_ids(text):
    return [int(v) for v in str(text).replace(" ", ",").split(",") if v.strip()]


def parse_bodies(text):
    return [b for b in str(text).replace(" ", ",").split(",") if b and b != "-"]


def is_vision(profile):
    """The accuracy test (no flight): an `eval` step and no controller (in gazebo-camera `eval` is only an optional dry run)."""
    steps = profile.get("steps") or []
    return "eval" in steps and "controller" not in steps


def mocap_bodies(ids, bodies, vision):
    """-> (required bodies, optional bodies) of the mocap set. Flight: the bodies of the drones; the camera and the stand only shown.
    Accuracy test: the camera and the plate (the truth) are required, the drone is flown by nobody."""
    if vision:
        req = [b for b in ("camera", "aruco_marker1") if b in bodies]
        return req, [b for b in bodies if b not in req and b != "-"]
    req = [drone_body(k) for k in ids]
    return req, [b for b in bodies if b not in req and b != "-"]


def problems(env, pipeline, ids, bodies, vision=False):
    """Things that can never become true, found before anything is started. -> message or ''."""
    if not ids:
        return "no drones: drones.yaml has no enabled drone (and no IDS= / COUNT= given)"
    if "mocap" in pipeline:
        need = ["camera", "aruco_marker1"] if vision else [drone_body(k) for k in ids]
        missing = [b for b in need if b not in bodies]
        if missing:
            return ("the mocap receiver's body_names (src/magis_bringup/config/real.yaml: %s) has no body %s, so /real/mocap/%s/pose can never arrive: "
                    "add it there, in the order of the lab sender's bodies (drone K = the drone with ArUco id K)" % (",".join(bodies), ",".join(missing), missing[0]))
    return ""


def _it(group, member, topic, kind="fresh", max_age=FRESH, optional=False, hint=""):
    """group = the line of the checklist (a SET of topics), member = one name inside that line."""
    return dict(group=group, label=member, member=member, topic=topic, kind=kind, max_age=max_age, optional=optional, hint=hint)


def gate_items(step, env, pipeline, ids, bodies, vision=False):
    """The topics that must flow after `step` has started."""
    items = []
    if step == "mocap":
        req, opt = mocap_bodies(ids, bodies, vision)
        hint = "is the lab sender running (target_ip = this PC, bodies in the order of body_names) and is the rigid body tracked in QTM? (make mocap_probe)"
        for b in req:
            items += [_it("mocap", b, "/real/mocap/%s/pose" % b, hint=hint), _it("mocap", b, "/real/mocap/%s/velocity" % b, hint=hint)]
        for b in opt:
            items += [_it("mocap", b, "/real/mocap/%s/pose" % b, optional=True), _it("mocap", b, "/real/mocap/%s/velocity" % b, optional=True)]
    elif step == "camera":
        if env == "gazebo":
            items += [_it("camera", "clock", "/clock", hint="Gazebo not up yet"),
                      _it("camera", "image", "/gazebo/camera/image_raw", hint="Gazebo / the simulated camera not up yet"),
                      _it("camera", "info", "/gazebo/camera/camera_info"),
                      _it("camera", "markers", "/gazebo/camera/markers", hint="the ArUco detector not up yet")]
        else:
            items += [_it("camera", "image", "/real/camera/image_raw/compressed", hint="camera plugged in? (make camera prints the device)"),
                      _it("camera", "info", "/real/camera/camera_info"),
                      _it("camera", "markers", "/real/camera/markers", hint="the ArUco detector needs the image first")]
        if vision:
            for k in ids:
                items.append(_it("raw", drone_body(k), "/raw_aruco_detection/drone%d/odom" % k,
                                 hint="the plate's ArUco marker must be in view of the camera (right size: MARKER_CM)"))
    elif step == "drones":
        for k in ids:
            hint = "drone powered and on the same WiFi? (make drones_check)"
            for name, topic, kind in (("MSP", "state", "connected"), ("imu", "imu/data", "fresh"), ("att", "attitude", "fresh"), ("alt", "altitude", "fresh")):
                items.append(_it("drones", drone_body(k), "/drone%d/magisros/%s" % (k, topic), kind=kind, hint=hint))
            if env == "gazebo":
                items.append(_it("drones", drone_body(k), "/drone%d/magisros/tof" % k, optional=True))
            if "ekf_fusion" not in pipeline:           # the odometry comes from the mocap here (drone_odom_publisher, started by make drones)
                items.append(_it("odom", drone_body(k), "/drone%d/odom" % k, hint="mocap pose + velocity of this drone must be arriving"))
    elif step == "ekf_fusion":
        for k in ids:
            hint = "the drone's ArUco marker must be in view of the camera (and the right size: MARKER_CM)"
            items += [_it("ekf", drone_body(k), "/ekf2/drone%d/odom" % k, hint=hint),
                      _it("odom", drone_body(k), "/drone%d/odom" % k, hint=hint)]
    return items


def all_items(env, pipeline, ids, bodies, vision=False):
    out, seen = [], set()
    for step in pipeline:
        for it in gate_items(step, env, pipeline, ids, bodies, vision):
            if it["topic"] not in seen:
                seen.add(it["topic"])
                out.append(it)
    return out


def is_ok(item, ob, now):
    """ob = {"last": time of the last message or None, "connected": last value of .connected or None}."""
    if not ob or ob.get("last") is None or now - ob["last"] > item["max_age"]:
        return False
    return item["kind"] != "connected" or bool(ob.get("connected"))


def evaluate(items, observations, now):
    """-> (ok, [missing required items]) for a list of items."""
    missing = [it for it in items if not it["optional"] and not is_ok(it, observations.get(it["topic"]), now)]
    return not missing, missing


def groups(items):
    """Items grouped for a compact display: [(group, [items])] in first-seen order."""
    order, by = [], {}
    for it in items:
        if it["group"] not in by:
            by[it["group"]] = []
            order.append(it["group"])
        by[it["group"]].append(it)
    return [(g, by[g]) for g in order]
