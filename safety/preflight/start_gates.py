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
    with open(os.path.join(ws, "config", "profiles", name + ".yaml")) as f:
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


MAX_DRONES = 4


def missing_files(ws, profile):
    """The calibration files named in the profile's `needs_files` that are not there -> message or ''."""
    gone = []
    for key in profile.get("needs_files") or []:
        path = str(profile.get(key) or "")
        full = path if os.path.isabs(path) else os.path.join(ws, path)
        if not path or not os.path.isfile(full):
            gone.append("%s (%s)" % (path or "not set", key))
    if not gone:
        return ""
    return ("missing calibration: %s. cameras_file = the calibrated camera pose in the room (localization/calibration/README.md); extrinsics_file = the camera "
            "in the mocap frame (make mocap_extrinsics, docs/MOCAP_README.md section 7)" % ", ".join(gone))


def mocap_bodies(ids, vision):
    """The mocap bodies that must be tracked: the listed drones (pose + velocity), in the accuracy test also the camera.
    Any other body in the packets is ignored: it is neither checked nor shown."""
    return (["camera"] if vision else []) + [drone_body(k) for k in ids]


def problems(env, pipeline, ids, bodies, vision=False):
    """Things that can never become true, found before anything is started. -> message or ''."""
    if not ids:
        return "no drones: list them (./docker/scripts/swarm_up.sh <use case> 1,2), or enable one in drones.yaml"
    if len(ids) > MAX_DRONES or len(set(ids)) != len(ids) or any(not 1 <= k <= MAX_DRONES for k in ids):
        return "the drones are numbered 1 to %d, each listed once (got %s)" % (MAX_DRONES, ",".join(map(str, ids)))
    if "mocap" in pipeline:
        need = mocap_bodies(ids, vision)
        missing = [b for b in need if b not in bodies]
        if missing:
            return ("the mocap receiver's body_names (config/real.yaml: %s) has no body %s, so /real/mocap/%s/pose can never arrive: "
                    "add it there, in the order of the lab sender's bodies (drone K = the drone with ArUco id K)" % (",".join(bodies), ",".join(missing), missing[0]))
    return ""


def _it(group, member, topic, kind="fresh", max_age=FRESH, optional=False, hint=""):
    """group = the line of the checklist (a SET of topics), member = one name inside that line."""
    return dict(group=group, label=member, member=member, topic=topic, kind=kind, max_age=max_age, optional=optional, hint=hint)


def gate_items(step, env, pipeline, ids, bodies, vision=False, camera_test=False):
    """The topics that must flow after `step` has started."""
    items = []
    if step == "mocap":
        for b in mocap_bodies(ids, vision):
            hint = ("is the lab sender running with this drone in its list (drones:=...) and target_ip = this PC, and is the rigid body '%s' "
                    "tracked in QTM? (make mocap_probe)" % b)
            items += [_it("mocap", b, "/real/mocap/%s/pose" % b, hint=hint), _it("mocap", b, "/real/mocap/%s/velocity" % b, hint=hint)]
    elif step == "camera":
        if env == "gazebo":
            items += [_it("camera", "clock", "/clock", hint="Gazebo not up yet"),
                      _it("camera", "image", "/gazebo/camera/image_raw", hint="Gazebo / the simulated camera not up yet"),
                      _it("camera", "info", "/gazebo/camera/camera_info"),
                      _it("detection" if camera_test else "camera", "markers", "/gazebo/camera/markers", hint="the ArUco detector not up yet")]
            debug = "/gazebo/camera/debug_image"
        else:
            items += [_it("camera", "image", "/real/camera/image_raw/compressed", hint="neither the Jetson (powered, about 40 s to boot, Ethernet cable, ping 192.168.10.2) nor a USB camera was found: make cam_check, make camera prints what it chose and why"),
                      _it("camera", "info", "/real/camera/camera_info"),
                      _it("detection" if camera_test else "camera", "markers", "/real/camera/markers", hint="the ArUco detector needs the image first")]
            debug = "/real/camera/debug_image"
        if camera_test:                                       # the picture with the detected markers drawn in (published at 2 Hz)
            items.append(_it("detection", "picture", debug, max_age=3.0, hint="the ArUco detector needs the image first"))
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
        if vision:                                  # the single-frame detection of each drone: its marker must be in view
            for k in ids:
                items.append(_it("raw", drone_body(k), "/raw_aruco_detection/drone%d/odom" % k,
                                 hint="the drone's ArUco marker must be in view of the camera (right size: MARKER_CM)"))
        for k in ids:
            hint = "the drone's ArUco marker must be in view of the camera (and the right size: MARKER_CM)"
            items += [_it("ekf", drone_body(k), "/ekf2/drone%d/odom" % k, hint=hint),
                      _it("odom", drone_body(k), "/drone%d/odom" % k, hint=hint)]
    return items


def all_items(env, pipeline, ids, bodies, vision=False, camera_test=False):
    out, seen = [], set()
    for step in pipeline:
        for it in gate_items(step, env, pipeline, ids, bodies, vision, camera_test):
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
