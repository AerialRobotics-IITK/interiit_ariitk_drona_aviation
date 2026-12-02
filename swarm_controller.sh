#!/usr/bin/env bash
# The swarm controller of the running use case (gazebo-camera, real-camera or real-mocap). Run ./swarm_up.sh first.
#
#   ./swarm_controller.sh            all the drones that are running
#   ./swarm_controller.sh 2          drone 2 only
#   ./swarm_controller.sh 1,3        real: drones 1 and 3 (ArUco ids)
#   ./swarm_controller.sh stop       stop the controller and close its screen
#
# 2 or more drones: a tmux session
#       top:     swarm status            |  controller (make controller, unfiltered)
#       bottom:  one pane per drone: its state, fault, battery, position, tracking error and events
# 1 drone: no tmux. This terminal shows the drone screen (state, fault, battery, position, errors, swarm and drone
#       events); the controller runs behind it, its full log in ~/.magis/logs/. Ctrl-C stops both.
#
# ROS domain: ROS_DOMAIN_ID if set, else the one of the running use case. NO_ATTACH=1 creates the session only.
set -euo pipefail

SELF="$(readlink -f "$0")"
REPO="$(dirname "$SELF")"
SESSION="${GZ_CTL_SESSION:-swarmctl}"
NAME=magis-mon
IMAGE=magis-sim:foxy
PROFILES_DIR="$REPO/src/magis_bringup/profiles"

die() { printf '\033[1;91mswarm_controller: %s\033[0m\n' "$*" >&2; exit 1; }
running() { docker ps --format '{{.Names}}' | grep -qx "$1"; }

domain_of() { # container -> its ROS_DOMAIN_ID, empty if it is not running
  docker inspect "$1" --format '{{range .Config.Env}}{{println .}}{{end}}' 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p'
}

profile_value() { sed -n "s/^$2: *\([^#]*[^# ]\).*/\1/p" "$PROFILES_DIR/$1.yaml" | head -1; }

drones_of() { # container, launch argument -> the drone ids it was started with, e.g. 1,3
  docker inspect "$1" --format '{{join .Config.Cmd " "}}' 2>/dev/null | grep -oE "$2:=[0-9,]+" | head -1 | sed 's/.*:=//' || true
}

# real drones: a stop or an automatic script is not something to run into
confirm() { # question
  local answer
  [ -n "${FORCE:-}" ] && return 0
  [ -t 0 ] || die "not done (FORCE=1 forces)"
  read -r -p "$1 [y/N] " answer
  [[ $answer == [yY]* ]] || die "not done"
}

# a monitor / command container talks UDP only: shared-memory files left by killed programs cannot starve it, and closing
# it by force leaves none behind (they would stop new programs on this computer from receiving some topics)
UDP_ONLY='cat >/tmp/udp.xml <<X
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
<transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor></transport_descriptors>
<participant profile_name="udp_only" is_default_profile="true"><rtps><userTransports><transport_id>udp</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports></rtps></participant>
</profiles>
X
exec sleep infinity'

# The controller talks UDP only as well: restarted next to a running simulation, it can otherwise stay deaf to some topics
# (even the simulator's clock) because of what earlier programs left in shared memory. The setting reaches `make controller`
# through the Makefile's TTY variable, which goes into its docker run arguments.
controller_transport() {
  mkdir -p "$HOME/.magis/sitl"          # the Makefile mounts this folder at /home/magis/.magis/sitl
  sed -n '/^<?xml/,/^<\/profiles>/p' <<<"$UDP_ONLY" >"$HOME/.magis/sitl/udp_only.xml"
  CONTROLLER_TTY="-t -e FASTRTPS_DEFAULT_PROFILES_FILE=/home/magis/.magis/sitl/udp_only.xml"
}

# the container the monitor panes run in
ensure_container() {
  local have
  have="$(domain_of "$NAME" || true)"
  [ "$have" = "$DOMAIN" ] && return 0
  [ -n "$have" ] && docker rm -f "$NAME" >/dev/null 2>&1
  docker run -d --rm --init --name "$NAME" --network host --ipc host --user "$(id -u):$(id -g)" \
    -e HOME=/home/magis -e ROS_DOMAIN_ID="$DOMAIN" ${ROS_LOCALHOST_ONLY:+-e ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY} \
    -e MAGIS_WS="$REPO" -v "$REPO:$REPO:ro" -w "$REPO" \
    -v /etc/localtime:/etc/localtime:ro \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/udp.xml "$IMAGE" bash -c "$UDP_ONLY" >/dev/null 2>&1 || true
  sleep 1
  [ "$(domain_of "$NAME" || true)" = "$DOMAIN" ]
}

# ---------------------------------------------------------------- the program of a monitor pane (runs in the container)

read -r -d '' MONITOR_PY <<'PYTHON' || true
import collections, math, os, re, shutil, signal, sys, textwrap, threading, time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from magisros_msgs.msg import State
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float64MultiArray, String
from diagnostic_msgs.msg import DiagnosticArray

view, ids = sys.argv[1], [int(k) for k in sys.argv[2].split(",")]
LOGVIEW = view == "log"                        # the flight log pane: phases of the swarm + every event, read from FLOG
mine = None if view in ("swarm", "log") else int(view)
FLOG = "/tmp/magis_flight_log.jsonl"           # shared by all panes (one container): the swarm pane writes the controller's
                                               # events and the phases, each drone pane what it detects itself (gaps, jumps, ...)
SRC = threading.local()                        # SRC.v = "log" while a /rosout line is handled, else a pane's own detection
PIDFILE = "/tmp/magis_pane_%s.pid" % view       # one program per pane: a pane that was closed may leave its program running in
try:                                           # the container (docker exec), which would write every event twice
    with open(PIDFILE) as _f:
        _old = int(_f.read().strip() or 0)
    if _old and _old != os.getpid():
        os.kill(_old, signal.SIGTERM)
except (OSError, ValueError):
    pass
try:
    with open(PIDFILE, "w") as _f:
        _f.write(str(os.getpid()))
except OSError:
    pass
count = len(ids)
GREEN, YELLOW, RED, GREY, BOLD, PLAIN = "32", "93", "1;91", "90", "1", "0"
ALERT = "1;91;47"                              # bright red on white: a landing caused by an error
events = collections.deque(maxlen=300)         # [clock, colour, text, count, first clock, key]
latest = {}                                    # drone (None = swarm) -> its newest event
recent, shown = {}, {}
swarm = {"state": None, "stage": None, "queued": [], "up": None}


def load_settings():
    "display thresholds (magis_bringup/config/monitor.yaml) + the few controller numbers the pane shows (read-only)"
    c = dict(refresh_s=1.0, hold_red_s=3.0, odom_gap_s=0.15, odom_jump_m=0.10, camera_warn_s=0.20, camera_lost_s=0.50,
             radio_slow_s=0.50, battery_warn_v=3.55, off_target_m=0.25, off_target_s=0.5, limit_min_s=0.5,
             persist_s=4.0, odom_lost_s=0.30, radio_lost_s=1.0, field_width=0.35,
             max_vel_xy=1.0, max_vel_z=1.2, max_tilt_deg=20.0, max_yaw_rate=1.0, drone_diameter=0.20)
    ws = os.environ.get("MAGIS_WS", ".")
    try:
        import yaml
    except ImportError:
        return c

    def read(path, *keys):
        try:
            with open(os.path.join(ws, path)) as f:
                d = yaml.safe_load(f)
            for k in keys:
                d = d[k]
            return d
        except Exception:
            return {}
    c.update(read("src/magis_bringup/config/monitor.yaml", "monitor"))
    s = read("src/magis_swarm_control/config/safety.yaml", "swarm_control_node", "ros__parameters", "safety")
    try:
        c["persist_s"] = float(s["fault_handling"]["fault_persist_time"])
        c["odom_lost_s"] = float(s["odometry_lost"]["timeout"])
        c["radio_lost_s"] = float(s["link_lost"]["timeout"])
    except Exception:
        pass
    v = read("src/magis_swarm_control/config/safety.yaml", "swarm_control_node", "ros__parameters", "safety", "view")
    if isinstance(v, dict) and "field_width" in v:
        c["field_width"] = float(v["field_width"])
    plan = read("src/magis_swarm_control/config/high_level_controller.yaml", "swarm_control_node", "ros__parameters", "planner")
    if isinstance(plan, dict) and "drone_diameter" in plan:
        c["drone_diameter"] = float(plan["drone_diameter"])
    low = read("src/magis_swarm_control/config/low_level_controller.yaml", "swarm_control_node", "ros__parameters", "low_level")
    for key in ("max_vel_xy", "max_vel_z", "max_tilt_deg", "max_yaw_rate"):
        if isinstance(low, dict) and key in low:
            c[key] = float(low[key])
    return c


C = load_settings()
FAULT_NAMES = {"LINK_LOST": "radio lost", "ODOM_LOST": "ODOM lost", "CRASH": "drone alarm: CRASH", "FCU_DISARMED": "drone disarmed itself",
               "LOW_BATTERY": "battery low", "SIGNAL_LOSS": "drone alarm: SIGNAL LOSS", "ABOVE_CEILING": "above view ceiling"}
BACK_NAMES = {"LINK_LOST": "radio back", "ODOM_LOST": "ODOM back", "CRASH": "alarm cleared", "SIGNAL_LOSS": "alarm cleared"}
LIMIT_NAMES = ["max speed %.1f m/s" % C["max_vel_xy"], "max climb %.1f m/s" % C["max_vel_z"], "max accel", "max jerk",
               "max tilt %.0f°" % C["max_tilt_deg"], "max turn %.1f rad/s" % C["max_yaw_rate"], "max throttle"]


def new_drone():
    return {"state": None, "fault": None, "fault_code": None, "fault_t": None, "fault_land": False, "killed": False,
            "odom_t": None, "odom_p": None, "odom_times": collections.deque(maxlen=600), "gaps_recent": collections.deque(maxlen=50),
            "gaps": 0, "cam_t": None, "cam_lost_t": None, "relocks": None, "relock0": 0,
            "fcu_t": None, "fcu": None, "radio_slow_t": None, "volt": None, "batt_warned": False,
            "trk_t": None, "pe": None, "ve": None, "ye": None, "perr": None, "verr": None,
            "view": None, "near": None, "near_d": None, "lim_hist": collections.deque(maxlen=200), "lim_pending": {}, "outside": False,
            "off_since": None, "off_t": None, "off_max": 0.0, "barrier": None, "barrier_t": None,
            "red_until": {}, "counts": collections.Counter()}


drones = {k: new_drone() for k in ids}
freeze = {"t": None}
AIRBORNE = ("TAKING_OFF", "HOVER", "FORMATION_MAKING_CIRCLE", "FORMATION_MAKING_LINEAR", "WAVE", "LANDING")


def short(state):
    return {"FORMATION_MAKING_LINEAR": "FORMING LINE", "FORMATION_MAKING_CIRCLE": "FORMING CIRCLE", "TAKING_OFF": "TAKING OFF",
            "READY_DISARMED": "READY", "READY_ARMED": "ARMED", "NOT_READY": "NOT READY"}.get(state, state or "?")


PHASE_NAMES = {"TAKING_OFF": "TAKEOFF", "FORMATION_MAKING_CIRCLE": "FORMATION CIRCLE", "FORMATION_MAKING_LINEAR": "FORMATION LINE"}
NUMBERED = ("HOVER", "FORMATION CIRCLE", "FORMATION LINE", "WAVE", "TAKEOFF", "LANDING")
phase_count = collections.Counter()
try:                                           # a restarted swarm pane goes on numbering from the flight log
    import json
    with open(FLOG) as _f:
        for _raw in _f:
            _name = json.loads(_raw).get("phase", "")
            _m = re.match(r"(.+) (\d+)$", _name)
            if _m:
                phase_count[_m.group(1)] = max(phase_count[_m.group(1)], int(_m.group(2)))
except Exception:
    pass


def flog(rec):
    "one line of the flight log (FLOG); never stops a pane"
    rec["clock"] = time.strftime("%H:%M:%S")
    try:
        import json
        with open(FLOG, "a") as f:
            f.write(json.dumps(rec) + "\n")
    except Exception:
        pass


def flog_phase(state):
    name = PHASE_NAMES.get(state, short(state))
    if name in NUMBERED:
        phase_count[name] += 1
        name = "%s %d" % (name, phase_count[name])
    flog({"phase": name})


def event(text, colour=PLAIN, who=None, quiet=0.0):
    "who: the drone it is about (None = the whole swarm). The swarm pane takes swarm events and what other panes mark."
    src = getattr(SRC, "v", "det")
    if (mine is None and not LOGVIEW and src == "log") or (mine is not None and src == "det" and who == mine):
        flog({"who": who, "colour": colour, "text": text})
    if who is not None and who in drones and colour in (YELLOW, RED, ALERT):     # counted for the summary at landing
        drones[who]["counts"][re.sub(r"(\s+[·(>]|\s+[-+]?\d).*$", "", text)] += 1
    if mine is not None and who != mine and not (who is None and count == 1):    # one drone: its screen shows the swarm events too
        return
    key = re.sub(r"[-\d.]+", "N", text)
    now = time.strftime("%H:%M:%S")
    last = latest.get(who)
    if last and last[5] == key and events and last in events:     # the same message again: one line, "since ..." and a count
        if text.startswith("braking for") and min_gap(last[2]) <= min_gap(text):
            text = re.sub(r"^d\d+ ", "", last[2])                  # braking: keep the line with the smallest gap
        last[0], last[2], last[3] = now, text if mine is not None or who is None else "d%d %s" % (who, text), last[3] + 1
        return
    if mine is None and who is not None:
        text = "d%d %s" % (who, text)
    entry = [now, colour, text, 1, now, key]                      # clock, colour, text, count, first clock, key
    events.append(entry)
    latest[who] = entry


def min_gap(text):
    m = re.search(r"([-\d.]+) cm apart", text)
    return float(m.group(1)) if m else 1e9


def named(text):
    return sorted(set(int(n) for n in re.findall(r"drone(\d+)", text)))


def each(text, line, colour):
    "a swarm-level line that names drones: into the swarm pane once and into the pane of every named drone"
    ks = [k for k in named(line) if k in drones]
    if mine is None or not ks:
        event(text, colour)
    for k in ks:
        if mine == k:
            event(text, colour, k)
        elif mine is None:
            drones[k]["counts"][re.sub(r"(\s+[·(>]|\s+[-+]?\d).*$", "", text)] += 1


def cm(metres):
    return "%.0f cm" % (100.0 * float(metres))


def summary():
    "after landing: what happened to each drone, counted (swarm pane)"
    if mine is not None:
        return
    for k in ids:
        c = drones[k]["counts"]
        text = " · ".join("%s ×%d" % (what, n) for what, n in c.most_common(6)) or "nothing"
        event("summary: " + text, YELLOW if c else GREEN, k)


def on_log(msg):
    SRC.v = "log"
    try:
        handle_log(msg)
    finally:
        SRC.v = "det"


def handle_log(msg):
    if msg.name != "swarm_control_node":
        return
    line = msg.msg
    first = line.split("\n")[0]
    now = time.time()
    m = re.match(r"\[STATE\] >>> (\w+) STARTED", line)
    if m:
        if m.group(1) == "INIT":
            for k in ids:
                drones[k].update({key: v for key, v in new_drone().items() if key not in ("odom_times", "gaps_recent")})
            swarm.update(stage=None, queued=[])
        swarm["state"] = m.group(1)
        return
    m = re.match(r"\[FSM\] drone(\d+): (\w+) -> (\w+)", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["state"] = m.group(3)
            if m.group(3) == "TAKING_OFF":            # counters of the pane start again with each take-off
                drones[k]["counts"].clear()
                drones[k].update(gaps=0, relock0=drones[k]["relocks"] or 0)
            if mine is None and not LOGVIEW:              # every drone's own state change goes into the flight log
                flog({"who": k, "colour": GREEN, "text": "%s → %s" % (short(m.group(2)), short(m.group(3)))})
            if mine is not None or m.group(3) in ("LANDING", "LANDED"):      # the swarm pane shows every drone's landing
                SRC.v = "shown"                           # (already written above)
                event("%s → %s" % (short(m.group(2)), short(m.group(3))), GREEN, k)
        return
    m = re.match(r"\[FSM\] (\w+) -> (\w+)", line)
    if m:
        swarm.update(state=m.group(2), stage=None)
        if mine is None and not LOGVIEW:
            flog_phase(m.group(2))
        SRC.v = "shown"
        event("swarm %s → %s" % (short(m.group(1)), short(m.group(2))), GREEN)
        if m.group(2) == "LANDED":
            summary()
        return
    m = re.match(r"\[STAGE\] \w+: (?:\w+ -> )?(\w+) \(", line)
    if m:
        swarm["stage"] = m.group(1)
        if mine is None and not LOGVIEW:
            flog({"stage": m.group(1)})
        return
    m = re.match(r"queued: (.+?) \(runs", line)
    if m:
        swarm["queued"].append(m.group(1))
        event("queued: " + m.group(1), YELLOW)
        return
    m = re.match(r"running queued command: (.+)", line)
    if m:
        swarm["queued"] = swarm["queued"][1:]
        event("running queued: " + m.group(1))
        return
    # ---- faults
    m = re.match(r"WARN \[SAFETY\] FAULT drone(\d+): (\w+)(.*)", first)
    if m:
        k, code, rest = int(m.group(1)), m.group(2), m.group(3)
        if k not in drones:
            return
        d = drones[k]
        text = FAULT_NAMES.get(code, code.lower().replace("_", " "))
        if code == "LINK_LOST" and "connected == false" in rest:
            text = "radio down"
        age = re.search(r"is ([\d.]+) s old", rest)
        if age:
            text += " %s s" % age.group(1)
        z = re.search(r"z ([\d.]+) m is above", rest)
        if z:
            text += " %s m" % z.group(1)
        if code == "LOW_BATTERY" and d["volt"]:
            text += " %.2f V" % d["volt"]
        if d["fault_t"] is None:
            d["fault_t"] = now
        d.update(fault=text, fault_code=code, fault_land="landing at once" in line or d["fault_land"])
        event(text, RED, k)
        return
    m = re.match(r"\[SAFETY\] drone(\d+): cause cleared", line) or re.match(r"\[FAULT\] drone(\d+): .*cleared", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            d = drones[k]
            took = " (lasted %.1f s)" % (now - d["fault_t"]) if d["fault_t"] else ""
            event(BACK_NAMES.get(d["fault_code"], "fault cleared") + took + " · Controller back", GREEN, k)
            d.update(fault=None, fault_code=None, fault_t=None, fault_land=False)
        return
    m = re.match(r"ERROR KILL: drone(\d+) disarmed", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["killed"] = True
        event("KILLED", ALERT, k)
        return
    m = re.match(r"ERROR drone(\d+): LANDING due to (.*)", first)
    if m:
        cause = m.group(2)
        persisted = "fault persisted" in cause
        cause = cause.split(" (")[0]
        for code, name in FAULT_NAMES.items():
            cause = cause.replace(code, name)
        event("landing: " + cause + (" (lasted %.0f s)" % C["persist_s"] if persisted else ""), ALERT, int(m.group(1)))
        return
    # ---- camera view (geofence)
    m = re.match(r"\[SAFETY\] camera view: drone(\d+) is at the edge of the usable view \((-?\d+) cm inside\)", line)
    if m:
        event("near view edge %s cm" % m.group(2), YELLOW, int(m.group(1)), quiet=3)
        return
    m = re.match(r"\[SAFETY\] camera view: drone(\d+) has been ([\d.]+) m outside .*RETURN TO ORIGIN", line)
    if m:
        event("outside view %s · flying home to origin" % cm(m.group(2)), RED, int(m.group(1)))
        return
    m = re.match(r"\[SAFETY\] camera view: drone(\d+) (is back at the origin|return TIMED OUT)", line)
    if m:
        event("home · back in view" if "back" in m.group(2) else "home timed out", GREEN if "back" in m.group(2) else RED, int(m.group(1)))
        return
    # ---- separation guard (safety.yaml separation_guard): every distance is XY, centre to centre
    m = re.match(r"\[GUARD\] drone(\d+) braking for drone(\d+): ([\d.]+) cm apart", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k].update(barrier=int(m.group(2)), barrier_t=now)
        event("braking for drone%s · %.0f cm apart" % (m.group(2), float(m.group(3))), YELLOW, k)
        return
    m = re.match(r"\[GUARD\] drone(\d+) stopped \(braked ([\d.]+) s, closest ([\d.]+) cm to drone(\d+)", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k].update(barrier=None, barrier_t=None)
        event("stopped (braked %s s, closest %.0f cm to drone%s)" % (m.group(2), float(m.group(3)), m.group(4)), GREEN, k)
        return
    m = re.search(r"\[GUARD\] GOTO of drone(\d+) stopped \((drone\d+) braked for (drone\d+), ([\d.]+) cm", first)
    if m:
        event("GOTO stopped · %s braking for %s · %.0f cm" % (m.group(2), m.group(3), float(m.group(4))), YELLOW, int(m.group(1)))
        return
    m = re.search(r"\[GUARD\] GOTO of drone(\d+) resumed \((\d+) of (\d+)\)", first)
    if m:
        event("GOTO resumed (%s of %s)" % (m.group(2), m.group(3)), GREEN, int(m.group(1)))
        return
    m = re.search(r"\[GUARD\] GOTO of drone(\d+) cancelled: (.*?); it hovers", first)
    if m:
        event("GOTO cancelled · " + m.group(2), YELLOW, int(m.group(1)))
        return
    m = re.search(r"\[GUARD\] swarm holds \((drone\d+) braked for (drone\d+), ([\d.]+) cm", first)
    if m:
        event("swarm holds: %s braking for %s · %.0f cm" % (m.group(1), m.group(2), float(m.group(3))), YELLOW)
        return
    m = re.search(r"\[GUARD\] swarm resumed \(held ([\d.]+) s\)", first)
    if m:
        event("swarm resumed (held %s s)" % m.group(1), GREEN)
        return
    m = re.search(r"\[GUARD\] swarm hold ended after ([\d.]+) s", first)
    if m:
        event("swarm hold ended after %s s (not at rest apart)" % m.group(1), RED)
        return
    m = re.match(r"\[GUARD\] moving apart drone(\d+) and drone(\d+): ([\d.]+) cm -> ([\d.]+) cm", line)
    if m:
        a, b, d0, d1 = int(m.group(1)), int(m.group(2)), float(m.group(3)), float(m.group(4))
        event("moving apart from drone%d · %.0f → %.0f cm" % (b, d0, d1), YELLOW, a)
        event("moving apart from drone%d · %.0f → %.0f cm" % (a, d0, d1), YELLOW, b)
        return
    m = re.search(r"\[GUARD\] TOO CLOSE: drone(\d+) and drone(\d+) are ([\d.]+) cm apart", first)
    if m:
        a, b, gap = int(m.group(1)), int(m.group(2)), float(m.group(3))
        event("too close to drone%d · %.0f cm · landing" % (b, gap), ALERT, a)
        event("too close to drone%d · %.0f cm · landing" % (a, gap), ALERT, b)
        return
    m = re.search(r"\[GUARD\] formation paused \((drone\d+) braked for (drone\d+), ([\d.]+) cm", first)
    if m:
        freeze["t"] = now
        each("formation paused: %s braking for %s · %.0f cm" % (m.group(1), m.group(2), float(m.group(3))), first, YELLOW)
        return
    m = re.search(r"\[GUARD\] formation resumed \(paused ([\d.]+) s\): re-planning (\d+) of (\d+)", first)
    if m:
        freeze["t"] = None
        event("formation resumed (paused %s s) · re-planning (%s of %s)" % m.groups(), GREEN)
        return
    m = re.search(r"\[GUARD\] formation dropped \(paused ([\d.]+) s\)", first)
    if m:
        freeze["t"] = None
        event("formation dropped (paused %s s)" % m.group(1), RED)
        return
    m = re.search(r"\[GUARD\] wave held \((drone\d+) braked for (drone\d+), ([\d.]+) cm", first)
    if m:
        each("wave held: %s braking for %s · %.0f cm" % (m.group(1), m.group(2), float(m.group(3))), first, YELLOW)
        return
    m = re.search(r"\[GUARD\] wave restart (\d+) of (\d+) \(held ([\d.]+) s\)", first)
    if m:
        event("wave restarting (%s of %s, held %s s)" % m.groups(), GREEN)
        return
    m = re.search(r"\[GUARD\] wave stopped", first)
    if m:
        event("wave stopped by the guard", RED)
        return
    m = re.search(r"GOTO refused: the target is ([\d.]+) cm from (drone\d+)", first)
    if m:
        event("GOTO refused: target %.0f cm from %s" % (float(m.group(1)), m.group(2)), RED)
        return
    # ---- drone to drone (collision filter: the last line behind the guard)
    m = re.match(r"\[SAFETY\] barrier ON drone(\d+): too close to drone(\d+) \(gap ([-\d.]+) cm\)", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k].update(barrier=int(m.group(2)), barrier_t=now)
        centres = float(m.group(3)) + 100.0 * C["drone_diameter"]     # the filter logs the body gap: + one drone size = centre to centre
        event("braking for drone%s · %.0f cm apart" % (m.group(2), centres), YELLOW, k)
        return
    m = re.match(r"\[SAFETY\] barrier OFF drone(\d+)", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            dt = now - drones[k]["barrier_t"] if drones[k]["barrier_t"] else 0.0
            drones[k].update(barrier=None, barrier_t=None)
            if dt >= 0.5:                                 # a short touch of the brake: only the braking line (×n)
                event("braking off (lasted %.1f s)" % dt, GREEN, k)
        return
    m = re.match(r"\[SAFETY\] collision retreat: drone(\d+) held .*?against drone(\d+)", line)
    if m:
        event("moving away from drone%s" % m.group(2), YELLOW, int(m.group(1)), quiet=3)
        return
    m = re.match(r"(?:ERROR )?\[SAFETY\] PROXIMITY: drone(\d+) and drone(\d+) are ([\d.]+) cm apart", line)
    if m:
        a, b, gap = int(m.group(1)), int(m.group(2)), float(m.group(3))
        event("too close to drone%d · %.0f cm · landing" % (b, gap), ALERT, a)
        event("too close to drone%d · %.0f cm · landing" % (a, gap), ALERT, b)
        return
    # ---- formation
    m = re.search(r"\[SAFETY\] move frozen: (TOO_CLOSE|OFF_PATH|LAGGING): (.*)", first)
    if m:
        why, rest = m.group(1), m.group(2)
        freeze["t"] = freeze["t"] or now
        p = re.search(r"(drone\d+) and (drone\d+) are ([\d.]+) m apart", rest)
        f = re.search(r"braking (drone\d+) \(neighbour centre distance ([\d.]+)", rest)
        o = re.search(r"(drone\d+) is ([\d.]+) m from", rest)
        if p:
            text = "formation paused: %s–%s %s" % (p.group(1), p.group(2), cm(p.group(3)))
        elif f:
            text = "formation paused: %s braking %s" % (f.group(1), cm(f.group(2)))
        elif o:
            text = "formation paused: %s %s %s" % (o.group(1), "off path" if why == "OFF_PATH" else "lagging", cm(o.group(2)))
        else:
            text = "formation paused: " + why.lower().replace("_", " ")
        each(text, rest, YELLOW)
        return
    if "freeze released" in line:
        took = " (paused %.1f s)" % (now - freeze["t"]) if freeze["t"] else ""
        freeze["t"] = None
        each("formation resumed" + took, line, GREEN)
        return
    if "freeze too long" in line:
        took = " (paused %.0f s)" % (now - freeze["t"]) if freeze["t"] else ""
        freeze["t"] = None
        each("formation dropped" + took, line, RED)
        return
    m = re.search(r"replan (\d+)/(\d+)", first)
    if m:
        event("re-planning (%s of %s)" % (m.group(1), m.group(2)), YELLOW)
        return
    # ---- low level limits (live from the tracking topic; these lines are only for the event list)
    m = re.match(r"\[LIMIT\] drone(\d+): (.+?) below max again \(([\d.]+) s\)", line)
    if m:                                       # a limit held < limit_min_s was never shown: its end is not shown either
        k = int(m.group(1))
        if k in drones and drones[k]["lim_pending"].pop(m.group(2), None) is None:
            event("limit off: %s (lasted %s s)" % (m.group(2), m.group(3)), GREEN, k)
        return
    m = re.match(r"\[LIMIT\] drone(\d+): (.+)", line)
    if m:                                       # shown only once it has lasted limit_min_s (watch())
        k, what = int(m.group(1)), m.group(2)
        mm = re.match(r"(.+?) at max (.+)", what)
        name = mm.group(1) if mm else "throttle stick"
        text = "at max %s %s" % (mm.group(1), mm.group(2).replace(" deg", "°")) if mm else "at max throttle"
        if k in drones:
            drones[k]["lim_pending"][name] = (now, text)
        return
    # ---- landing, take-off
    m = re.match(r"drone(\d+): controlled landing: holding x/y .*?descending at ([\d.]+) m/s from z ([-\d.]+) m", line)
    if m:
        event("landing from %s m" % m.group(3), GREEN, int(m.group(1)))
        return
    m = re.match(r"drone(\d+): controlled landing: ([\d.]+) m above the floor .*?x/y error ([\d.]+) cm", line)
    if m:
        event("touchdown %s cm off" % m.group(3), GREEN, int(m.group(1)))
        return
    m = re.match(r"WARN drone(\d+): firmware LAND \((.*)\): throttle only", line)
    if m:
        event("firmware landing: %s" % m.group(2).split(",")[0].split(" (")[0], YELLOW, int(m.group(1)))
        return
    m = re.search(r"takeoff_timeout \(([\d.]+) s\)", first)
    if m:
        each("take-off timed out %s s" % m.group(1), first, RED)
        return
    m = re.search(r"(\w+) refused: (.*)", first)
    if m:
        why = m.group(2).split(" (")[0].split(";")[0]
        if len(why) > 50:
            why = why[:50].rsplit(" ", 1)[0] + " …"
        each("%s refused: %s" % (m.group(1), why), first, RED)
        return
    m = re.match(r"\[STATUS\] swarm (\w+)", line)
    if m:
        swarm["state"] = m.group(1)
        return
    m = re.match(r"\s+drone(\d+)\s+(\w+)\s+fault=(\w+)\s+ctrl=", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["state"] = m.group(2)
            if m.group(3).startswith("F2"):
                drones[k]["killed"] = True
        return
    if re.match(r"(WARN|ERROR) ", line):              # anything else that is a warning: its first line, short
        colour = RED if line.startswith("ERROR") else YELLOW
        text = re.sub(r"^(WARN|ERROR) ", "", first)
        if mine is not None:
            text = re.sub(r"^drone%d: " % mine, "", text)
        text = text.split(" (")[0]
        if len(text) > 55:
            text = text[:55].rsplit(" ", 1)[0] + " …"
        each(text, first, colour)


rclpy.init()
node = rclpy.create_node("monitor_%s" % (view if mine is None else "drone%d" % mine))
node.create_subscription(Log, "/rosout", on_log, 200)
for k in [] if LOGVIEW else ids if mine is None else [mine]:     # a drone pane listens to ITS drone only (4 panes x 4 drones x 100 Hz overloaded the PC)
    def odom(m, k=k):
        d, now = drones[k], time.time()
        p = m.pose.pose.position
        xyz = (p.x, p.y, p.z)
        if d["odom_t"] is not None and d["state"] in AIRBORNE:     # on the floor a gap or a jump is no anomaly
            gap = now - d["odom_t"]
            d["gaps_recent"].append((now, gap))
            if gap > C["odom_gap_s"]:
                d["gaps"] += 1
                lost = gap >= C["odom_lost_s"]
                event("ODOM %s %.2f s" % ("lost" if lost else "gap", gap), RED if lost else YELLOW, k)
                d["red_until"]["odom"] = now + C["hold_red_s"]
            if d["odom_p"] is not None and gap < 1.0:
                jump = math.dist(xyz, d["odom_p"])
                if jump > C["odom_jump_m"]:
                    event("ODOM jump %.0f cm" % (100 * jump), YELLOW, k)
        d["odom_t"], d["odom_p"] = now, xyz
        d["odom_times"].append(now)

    def camera(m, k=k):
        d, now = drones[k], time.time()
        if d["cam_lost_t"] is not None:
            d["red_until"]["cam"] = now + C["hold_red_s"]
            event("marker seen again (lost for %.1f s)" % (now - d["cam_lost_t"]), GREEN, k)
            d["cam_lost_t"] = None
        d["cam_t"] = now

    def diag(m, k=k):
        d = drones[k]
        for s in m.status:
            for kv in s.values:
                if kv.key == "resets":
                    n = int(kv.value)
                    if d["relocks"] is not None and n > d["relocks"] and d["state"] in AIRBORNE:
                        event("re-lock after loss (%d)" % (n - d["relock0"]), YELLOW, k)
                    d["relocks"] = n

    def fcu(m, k=k):
        d = drones[k]
        d["fcu_t"], d["fcu"] = time.time(), m

    def battery(m, k=k):
        drones[k]["volt"] = m.voltage

    def tracking(m, k=k):
        d, a = drones[k], m.data
        if len(a) < 15:
            return
        d["trk_t"] = time.time()
        d["pe"] = [100 * (a[4 + i] - a[1 + i]) for i in range(3)]                       # cm, actual - reference
        d["perr"] = math.dist(a[1:4], a[4:7])
        d["verr"] = math.dist(a[7:10], a[10:13])
        d["ye"] = math.degrees((a[14] - a[13] + math.pi) % (2.0 * math.pi) - math.pi)
        if len(a) >= 19:                       # 15..18: view depth, nearest drone, its distance, limit flags
            d["view"] = a[15] if math.isfinite(a[15]) else None
            d["near"] = int(a[16]) if a[16] >= 0 else None
            d["near_d"] = a[17] if math.isfinite(a[17]) else None
            d["lim_hist"].append((d["trk_t"], int(a[18])))

    node.create_subscription(Odometry, "/drone%d/odom" % k, odom, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/raw_aruco_detection/drone%d/odom" % k, camera, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, "/ekf2/drone%d/diag" % k, diag, 10)
    node.create_subscription(State, "/drone%d/magisros/state" % k, fcu, qos_profile_sensor_data)
    node.create_subscription(BatteryState, "/drone%d/magisros/battery" % k, battery, qos_profile_sensor_data)
    node.create_subscription(Float64MultiArray, "/drone%d/controller/tracking" % k, tracking, qos_profile_sensor_data)
asker = node.create_publisher(String, "/swarm/command", 10)
executor = SingleThreadedExecutor()
executor.add_node(node)
signal.signal(signal.SIGINT, signal.default_int_handler)
threading.Thread(target=executor.spin, daemon=True).start()


def steady(key, value, step):
    "the value on screen only moves when the real one has moved by at least step (no flicker from sensor noise)"
    if key not in shown or abs(value - shown[key]) >= step:
        shown[key] = value if abs(value) >= 0.005 else 0.0
    return shown[key]


def held(d, key, active):
    "red stays red hold_red_s after the cause went away, so a short dropout is still seen on the screen"
    now = time.time()
    if active:
        d["red_until"][key] = now + C["hold_red_s"]
    return active or now < d["red_until"].get(key, 0.0)


def age_shown(k, key, age):
    "an age on screen: in 0.05 s steps, never below 0.05 (a 30 Hz topic reads 0.05 s, steady)"
    return steady((k, key), max(0.05, round(age / 0.05) * 0.05), 0.05)


def watch(k):
    "once per refresh: the anomalies that are a missing message (no callback fires for them)"
    d, now = drones[k], time.time()
    for name, (t0, text) in list(d["lim_pending"].items()):     # a limit still held after limit_min_s: now it is an event
        if now - t0 >= C["limit_min_s"]:
            del d["lim_pending"][name]
            event(text, YELLOW, k)
    flying = d["trk_t"] is not None and now - d["trk_t"] < 1.5
    if d["cam_t"] is not None and d["cam_lost_t"] is None and now - d["cam_t"] > C["camera_lost_s"] and flying:
        d["cam_lost_t"] = d["cam_t"]
        event("marker lost > %.1f s" % C["camera_lost_s"], RED, k)
    if d["fcu_t"] is not None:
        age = now - d["fcu_t"]
        if age > C["radio_slow_s"] and d["radio_slow_t"] is None:
            d["radio_slow_t"] = d["fcu_t"]
            event("radio slow %.1f s" % age, YELLOW, k)
        elif age <= C["radio_slow_s"] and d["radio_slow_t"] is not None:
            event("radio back (slow for %.1f s)" % (d["fcu_t"] - d["radio_slow_t"]), GREEN, k)
            d["radio_slow_t"] = None
    if d["volt"] is not None and 0.5 < d["volt"] < C["battery_warn_v"] and not d["batt_warned"]:
        d["batt_warned"] = True
        event("battery %.2f V" % d["volt"], YELLOW, k)
    if flying and d["perr"] is not None:
        if d["perr"] > C["off_target_m"]:
            d["off_since"] = d["off_since"] or now
            d["off_max"] = max(d["off_max"], d["perr"])
            if d["off_t"] is None and now - d["off_since"] >= C["off_target_s"]:
                d["off_t"] = d["off_since"]
                event("off target %s" % cm(d["perr"]), YELLOW, k)
        elif d["perr"] < 0.8 * C["off_target_m"]:
            if d["off_t"] is not None:
                event("on target again (off for %.1f s, max %s)" % (now - d["off_t"], cm(d["off_max"])), GREEN, k)
            d.update(off_since=None, off_t=None, off_max=0.0)
    if flying and d["view"] is not None:
        if d["view"] < 0 and not d["outside"]:
            d["outside"] = True
            event("outside view %s" % cm(-d["view"]), RED, k)
        elif d["view"] >= 0 and d["outside"]:
            d["outside"] = False
            event("back inside view", GREEN, k)


def controller_text(k):
    d, now = drones[k], time.time()
    if not swarm["up"]:
        return "Controller: OFF", RED
    if d["killed"]:
        return "Controller: KILLED", ALERT
    if d["fault"] and d["fault_land"]:
        return "Controller: landing it · %s" % d["fault"], RED
    if d["fault"]:
        return "Controller: LET GO · fault %.1f/%.1f s" % (now - d["fault_t"], C["persist_s"]), RED
    if d["trk_t"] is not None and now - d["trk_t"] < 1.5:
        return "Controller: flying it", GREEN
    return "Controller: idle", PLAIN


def drone_rows(k):
    d, now = drones[k], time.time()
    L = lambda label, text: "%-14s %s" % (label, text)
    ctext, ccol = controller_text(k)
    rows = [("DRONE %d · %s" % (k, short(d["state"])), BOLD),
            (L("Controller", ctext.replace("Controller: ", "")), ccol if ccol != GREEN else PLAIN)]
    # ODOM
    if d["odom_t"] is None:
        rows.append((L("ODOM", "no data"), RED))
    else:
        age = now - d["odom_t"]
        worst = max([age] + [g for t, g in d["gaps_recent"] if now - t <= C["refresh_s"]])
        rate = steady((k, "rate"), sum(1 for t in d["odom_times"] if now - t <= 1.0), 3)
        if age >= C["odom_lost_s"]:
            rows.append((L("ODOM", "%.2f s old · LOST" % age), RED))
        else:
            colour = RED if held(d, "odom", False) else YELLOW if worst > C["odom_gap_s"] else PLAIN
            rows.append((L("ODOM", "%.2f s old · %d/s · %d gaps" % (age_shown(k, "odom", worst), rate, d["gaps"])), colour))
    # camera (camera profiles only: the raw detection exists)
    if d["cam_t"] is not None or d["relocks"] is not None:
        relocks = max(0, (d["relocks"] or 0) - d["relock0"])
        if d["cam_t"] is None:
            rows.append((L("camera sees it", "never · %d re-locks" % relocks), RED))
        else:
            age = now - d["cam_t"]
            if age > C["camera_lost_s"]:
                rows.append((L("camera sees it", "%.1f s ago · MARKER LOST" % age), RED))
            else:
                colour = YELLOW if age > C["camera_warn_s"] else RED if held(d, "cam", False) else PLAIN
                rows.append((L("camera sees it", "%.2f s ago · %d re-locks" % (age_shown(k, "cam", age), relocks)), colour))
    # radio
    s = d["fcu"]
    if s is None:
        rows.append((L("radio link", "no data"), RED))
    else:
        age = now - d["fcu_t"]
        if not s.connected:
            rows.append((L("radio link", "DOWN (no link)"), RED))
        elif age >= C["radio_lost_s"]:
            rows.append((L("radio link", "%.1f s old · LOST" % age), RED))
        else:
            slow = age > C["radio_slow_s"]
            rows.append((L("radio link", "%.2f s old · %s" % (age_shown(k, "radio", age), "SLOW" if slow else "OK")), YELLOW if slow else PLAIN))
    # battery and the flight board's own alarms
    low = bool(s is not None and s.low_battery)
    if d["volt"] is not None:
        volt = steady((k, "volt"), d["volt"], 0.05)
        rows.append((L("battery", "%.2f V%s" % (volt, " · LOW" if low else "")), RED if low else YELLOW if d["volt"] < C["battery_warn_v"] else PLAIN))
    flags = [name for name, on in (("CRASH flag", s.crash), ("SIGNAL LOSS flag", s.signal_loss)) if on] if s is not None else []
    if flags:
        rows.append((L("flight board", " · ".join(flags)), RED))
    flown = d["trk_t"] is not None and now - d["trk_t"] < 1.5      # view / nearest come from the controller: only while it flies the drone
    # camera view (geofence)
    if d["view"] is None or not flown:
        rows.append((L("camera view", "-"), GREY))
    else:
        v = steady((k, "view"), 100 * d["view"], 2)
        if v < 0:
            rows.append((L("camera view", "%.0f cm OUTSIDE edge" % -v), RED))
        else:
            rows.append((L("camera view", "%.0f cm inside edge" % v), YELLOW if v < 100 * C["field_width"] else PLAIN))
    # nearest drone
    if d["near"] is None or d["near_d"] is None or not flown:
        rows.append((L("nearest drone", "-"), GREY))
    else:
        near = steady((k, "near"), 100 * d["near_d"], 2)
        braking = d["barrier"] is not None
        rows.append((L("nearest drone", "drone%d at %.0f cm%s" % (d["near"], near, " · BRAKING" if braking else "")), RED if braking else PLAIN))
    # limits: shown when held in at least half of the last second (the althold throttle pulses touch the stick end for 0.1 s: not shown)
    recent = [bits for t, bits in d["lim_hist"] if now - t <= 1.0]
    at = [LIMIT_NAMES[b] for b in range(len(LIMIT_NAMES)) if recent and sum((bits >> b) & 1 for bits in recent) >= 0.5 * len(recent)]
    rows.append((L("at its limit", " · ".join(at) if at else "no"), YELLOW if at else PLAIN))
    # off target
    if d["pe"] is None or d["trk_t"] is None or now - d["trk_t"] > 1.5:
        rows.append((L("off target", "-"), GREY))
    else:
        p = steady((k, "perr"), 100 * d["perr"], 1.5)
        v = steady((k, "verr"), 100 * d["verr"], 3.0)
        y = steady((k, "ye"), d["ye"], 1.0)
        rows.append((L("off target", "%.0f cm · %.0f cm/s · %.1f°" % (p, v, y)), YELLOW if d["perr"] > C["off_target_m"] else PLAIN))
        rows.append((L("", "x %+.0f  y %+.0f  z %+.0f cm" % tuple(steady((k, "pe", i), d["pe"][i], 1.5) for i in range(3))), GREY))
    return rows


def header():
    for k in ids if mine is None else [mine]:
        watch(k)
    if mine is not None:
        return drone_rows(mine)
    rows = [("SWARM  %s%s" % (short(swarm["state"]), "  stage " + swarm["stage"] if swarm["stage"] else ""), BOLD),
            ("controller running" if swarm["up"] else "controller OFF", GREEN if swarm["up"] else RED),
            ("queued: %s" % (", ".join(swarm["queued"]) or "-"), GREY),
            (" id state           Controller    ODOM    radio   battery  nearest", GREY)]
    now = time.time()
    for k in ids:
        d = drones[k]
        ctext, ccol = controller_text(k)
        ctext = ctext.replace("Controller: ", "").split(" (")[0]
        odom = "-" if d["odom_t"] is None else "LOST" if now - d["odom_t"] >= C["odom_lost_s"] else "ok"
        s = d["fcu"]
        radio = "-" if s is None else "DOWN" if not s.connected else "LOST" if now - d["fcu_t"] >= C["radio_lost_s"] else "ok"
        batt = "-" if d["volt"] is None else "%.2f V" % steady((k, "volt"), d["volt"], 0.05)
        near = "-" if d["near"] is None or d["near_d"] is None else "d%d %.0f cm" % (d["near"], steady((k, "near"), 100 * d["near_d"], 2))
        bad = ccol in (RED, ALERT) or odom == "LOST" or radio in ("DOWN", "LOST")
        rows.append((" %2d %-15s %-13s %-7s %-7s %-8s %s" % (k, short(d["state"])[:15], ctext[:13], odom, radio, batt, near), RED if bad else PLAIN))
    return rows


scroll = {"off": 0}                            # lines scrolled back in the event list (0 = live, following the newest)


def read_keys():
    "mouse wheel (tmux passes it on: mouse reporting is switched on below) and q / End: scroll the event list"
    import termios, tty
    try:
        fd = sys.stdin.fileno()
        tty.setcbreak(fd)
    except (termios.error, ValueError, OSError):
        return
    buf = ""
    while True:
        try:
            ch = os.read(fd, 64).decode(errors="ignore")
        except OSError:
            return
        if not ch:
            return
        buf += ch
        sgr = r"\x1b\[<(\d+);\d+;\d+[Mm]"
        for m in re.finditer(sgr, buf):                    # SGR mouse: 64 = wheel up, 65 = wheel down
            b = int(m.group(1))
            if b == 64:
                scroll["off"] += 3
            elif b == 65:
                scroll["off"] = max(0, scroll["off"] - 3)
        rest = re.sub(sgr, "", buf)
        if "q" in rest or "\x1b[F" in rest or "\x1b[4~" in rest:
            scroll["off"] = 0
        cut = rest.rfind("\x1b")                           # keep only an unfinished sequence for the next read
        buf = rest[cut:] if cut >= 0 and len(rest) - cut < 16 else ""


def wait_refresh():
    "sleep until the next redraw: refresh_s, or at once when the wheel moved the list"
    off, t0 = scroll["off"], time.time()
    while time.time() - t0 < C["refresh_s"] and scroll["off"] == off:
        time.sleep(0.05)


def scrolled(rows, room):
    "the part of rows to show: the newest (live) or scroll['off'] lines back; -> (rows, banner or None)"
    off = min(scroll["off"], max(0, len(rows) - room))
    scroll["off"] = off
    if off == 0:
        return rows[-room:] if room > 0 else [], None
    return rows[-room - off:-off], "\x1b[1;30;43m SCROLLED ↑ %d — wheel down or q = live \x1b[0m" % off


def draw(previous):
    width, height = shutil.get_terminal_size((80, 24))
    lines = ["\x1b[%sm%s\x1b[0m" % (colour, text[:width]) for text, colour in header()][:height]
    room = height - len(lines) - 1
    if room > 0:
        lines.append("\x1b[90m%s\x1b[0m" % ("-- events " + "-" * width)[:width])
        tail = []
        for clock, colour, text, count, first, _ in list(events):
            stamp = clock[3:] if width < 50 else clock
            if count > 1:                       # repeated: one line, the latest time, how many times
                text = "%s ×%d" % (text, count)
            for part in textwrap.wrap(("%s %s" % (stamp, text)).strip(), width, subsequent_indent="  "):
                tail.append("\x1b[%sm%s\x1b[0m" % (colour, part))
        shown, banner = scrolled(tail, room - (1 if scroll["off"] else 0))
        if banner:
            lines.append(banner)
        lines += shown
    screen = "\x1b[H" + "\r\n".join(line + "\x1b[K" for line in lines) + "\x1b[J"
    if screen != previous:
        sys.stdout.write(screen)
        sys.stdout.flush()
    return screen


def run_log_view():
    "the flight log pane: [PHASE] headers of the swarm, under each the events (dN = drone N), repeats folded (×n)"
    import json
    items, offset, previous = [], 0, ""
    sys.stdout.write("\x1b[?25l\x1b[2J")
    while True:
        try:
            if os.path.getsize(FLOG) < offset:   # the file was emptied (a new controller session)
                items, offset = [], 0
            with open(FLOG) as f:
                f.seek(offset)
                new = f.read()
                offset = f.tell()
        except OSError:
            new = ""
        for raw in new.splitlines():
            try:
                r = json.loads(raw)
            except ValueError:
                continue
            if "phase" in r:
                items.append(["phase", r["clock"], r["phase"]])
            elif "stage" in r:
                items.append(["stage", r["clock"], r["stage"]])
            else:
                who, text = r.get("who"), r.get("text", "")
                key = (who, re.sub(r"[-\d.]+", "N", text))
                last = items[-1] if items else None
                if last and last[0] == "ev" and last[5] == key:
                    if not (text.startswith("braking for") and min_gap(last[4]) <= min_gap(text)):
                        last[4] = text
                    last[1], last[6] = r["clock"], last[6] + 1
                else:
                    items.append(["ev", r["clock"], who, r.get("colour", PLAIN), text, key, 1])
        width, height = shutil.get_terminal_size((80, 24))
        now_phase = next((it[2] for it in reversed(items) if it[0] == "phase"), "-")
        out = ["\x1b[1mFLIGHT LOG · now [%s]\x1b[0m\x1b[90m   dN = drone N\x1b[0m" % now_phase]
        body = []
        for it in items:
            if it[0] == "phase":
                body.append("\x1b[1;30;47m %s \x1b[0m \x1b[90m%s\x1b[0m" % ("[%s]" % it[2], it[1]))
            elif it[0] == "stage":
                body.append("\x1b[90m  · stage %s  %s\x1b[0m" % (it[2], it[1]))
            else:
                text = ("d%d " % it[2] if it[2] is not None else "") + it[4] + (" ×%d" % it[6] if it[6] > 1 else "")
                for part in textwrap.wrap("%s %s" % (it[1], text), max(20, width - 2), subsequent_indent="           "):
                    body.append("\x1b[%sm  %s\x1b[0m" % (it[3], part))
        shown, banner = scrolled(body, height - 1 - (1 if scroll["off"] else 0))
        if banner:
            out.append(banner)
        out += shown
        screen = "\x1b[H" + "\r\n".join(line + "\x1b[K" for line in out) + "\x1b[J"
        if screen != previous:
            sys.stdout.write(screen)
            sys.stdout.flush()
            previous = screen
        wait_refresh()


sys.stdout.write("\x1b[?1000h\x1b[?1006h")      # mouse reporting (SGR): tmux sends the wheel to the pane instead of scrolling it
sys.stdout.flush()
threading.Thread(target=read_keys, daemon=True).start()
if LOGVIEW:
    try:
        run_log_view()
    except KeyboardInterrupt:
        pass
    sys.stdout.write("\x1b[?1000l\x1b[?1006l\x1b[?25h\r\n")
    os._exit(0)
sys.stdout.write("\x1b[?25l\x1b[2J")
previous, up_since, asked = "", None, 0.0
try:
    while True:
        wait_refresh()                  # slow on purpose: readable, no flicker (monitor.yaml); the wheel redraws at once
        up = "swarm_control_node" in node.get_node_names()
        if up != swarm["up"]:
            if up:
                up_since = time.time()
                event("controller running", GREEN, mine)
            elif swarm["up"]:
                event("controller stopped", RED, mine)
                swarm.update(state=None, stage=None, queued=[])
                for k in ids:
                    drones[k].update(state=None, fault=None, fault_t=None, fault_land=False, barrier=None, barrier_t=None)
            swarm["up"] = up
        # opened late: ask once for the current state (the controller prints it as a table)
        if mine is None and up and swarm["state"] is None and time.time() - up_since > 6 and time.time() - asked > 10:
            asker.publish(String(data="STATUS"))
            asked = time.time()
        previous = draw(previous)
except KeyboardInterrupt:
    pass
sys.stdout.write("\x1b[?1000l\x1b[?1006l\x1b[?25h\r\n")
sys.stdout.flush()
os._exit(0)
PYTHON

pane() { # view
  while true; do
    if ensure_container; then
      clear
      docker exec -it "$NAME" /entrypoint.sh python3 -u -c "$MONITOR_PY" "$1" "$IDS" || true
    else
      echo "cannot start container $NAME (docker running?)"
    fi
    echo
    read -r -p "monitor closed, Enter reopens " _ || exit 0
  done
}

# ---------------------------------------------------------------- session

attach() {
  if [ -n "${NO_ATTACH:-}" ] || [ ! -t 1 ]; then
    echo "session '$SESSION' running: tmux attach -t $SESSION"
  elif [ -n "${TMUX:-}" ]; then
    exec tmux switch-client -t "=$SESSION"
  else
    exec tmux attach-session -t "=$SESSION"
  fi
}

monitor_cmd() { printf "DOMAIN=%s IDS=%s bash '%s' --pane %s" "$DOMAIN" "$IDS" "$SELF" "$1"; }

label() { tmux set-option -p -t "$1" @name "$2"; }

# splits the pane holding the drone ID[$2] into equal panes for ID[$2..$3]
drone_row() {
  local last=$1 k pct
  label "$last" "drone ${ID[$2]}"
  for ((k = $2 + 1; k <= $3; k++)); do
    pct=$((100 * ($3 - k + 1) / ($3 - k + 2)))
    last=$(tmux split-window -h -l "$pct%" -t "$last" -c "$REPO" -P -F '#{pane_id}' "$(monitor_cmd "${ID[k]}")")
    label "$last" "drone ${ID[k]}"
  done
}

multi() {
  command -v tmux >/dev/null || die "tmux is not installed (sudo apt install tmux)"
  if tmux has-session -t "=$SESSION" 2>/dev/null; then
    echo "already open (./swarm_controller.sh stop to restart)"
    attach
    return
  fi
  running magis-controller && die "controller already running"
  ensure_container || die "cannot start container $NAME"

  local cols lines p_swarm p_ctl p_row p_row2 half logdir
  cols=$(tput cols 2>/dev/null || echo 220)
  lines=$(tput lines 2>/dev/null || echo 55)
  [ "$cols" -ge 120 ] || cols=220
  [ "$lines" -ge 30 ] || lines=55
  logdir="$HOME/.magis/logs"
  mkdir -p "$logdir"

  tmux new-session -d -s "$SESSION" -x "$cols" -y "$lines" -c "$REPO" "$(monitor_cmd swarm)"
  tmux set-option -t "=$SESSION:" history-limit 50000
  p_swarm=$(tmux display-message -p -t "=$SESSION:" '#{pane_id}')
  p_row=$(tmux split-window -v -l 48% -t "$p_swarm" -c "$REPO" -P -F '#{pane_id}' "$(monitor_cmd "${ID[0]}")")
  docker exec "$NAME" sh -c ': > /tmp/magis_flight_log.jsonl' >/dev/null 2>&1 || true   # a new flight log
  p_log=$(tmux split-window -h -l 60% -t "$p_swarm" -c "$REPO" -P -F '#{pane_id}' "$(monitor_cmd log)")
  label "$p_swarm" "swarm status"
  label "$p_log" "flight log"
  # the controller itself runs in a second window (Ctrl-b n), its full output also in ~/.magis/logs/controller_*.log
  p_ctl=$(tmux new-window -d -t "=$SESSION:" -n controller -c "$REPO" -P -F '#{pane_id}')
  label "$p_ctl" "controller (raw output)"
  if [ "$COUNT" -le 5 ]; then
    drone_row "$p_row" 0 $((COUNT - 1))
  else                                    # two rows of drone panes
    half=$(((COUNT + 1) / 2))
    p_row2=$(tmux split-window -v -l 50% -t "$p_row" -c "$REPO" -P -F '#{pane_id}' "$(monitor_cmd "${ID[half]}")")
    drone_row "$p_row" 0 $((half - 1))
    drone_row "$p_row2" "$half" $((COUNT - 1))
  fi

  tmux set-option -t "=$SESSION:" mouse on
  tmux set-option -t "=$SESSION:" status-style "bg=green,fg=black"
  tmux set-option -t "=$SESSION:" status-left-length 200
  tmux set-option -t "=$SESSION:" status-left \
    " $PROFILE d$IDS d$DOMAIN | Ctrl-b n: raw controller output | Ctrl-b d leaves "
  tmux set-option -t "=$SESSION:" status-right ""
  tmux set-option -w -t "=$SESSION:" window-status-format ""
  tmux set-option -w -t "=$SESSION:" window-status-current-format ""
  tmux set-option -w -t "=$SESSION:" pane-border-status top
  tmux set-option -w -t "=$SESSION:" pane-border-format ' #{@name} '
  tmux pipe-pane -t "$p_ctl" -o "cat >> '$logdir/controller_$(date +%Y%m%d_%H%M%S).log'"

  echo "starting ..."
  sleep 4                                 # the monitors must be listening before the controller speaks
  tmux send-keys -t "$p_ctl" -l "$MAKE_CONTROLLER"
  tmux send-keys -t "$p_ctl" Enter
  tmux select-pane -t "$p_log"
  attach
}

start() { # drones: empty (all that are running) or ids
  command -v docker >/dev/null || die "docker is not installed"
  docker image inspect "$IMAGE" >/dev/null 2>&1 || die "no image $IMAGE: make docker"
  PROFILE="$(cat "$REPO/.magis_profile" 2>/dev/null || true)"
  [ -n "$PROFILE" ] && [ -f "$PROFILES_DIR/$PROFILE.yaml" ] || die "run swarm_up.sh first (wait for READY)"
  local env steps source argument sim have k want="$1"
  env="$(profile_value "$PROFILE" env)"
  steps=" $(profile_value "$PROFILE" steps | tr -d '[]' | tr ',' ' ') "
  [[ $steps == *" controller "* ]] || die "$PROFILE has no controller (no flying)"
  if [[ $steps == *" ekf_fusion "* ]]; then source=magis-ekf-fusion argument=drones     # the last step before the controller
  else source=magis-real argument=drone_ids; fi
  sim="$(domain_of "$source" || true)"
  [ -n "$sim" ] || die "run swarm_up.sh first (wait for READY)"
  DOMAIN="${ROS_DOMAIN_ID:-$sim}"
  if [ "$DOMAIN" != "$sim" ]; then
    printf '\033[93mdomain mismatch: drones on %s, you set %s\033[0m\n' "$sim" "$DOMAIN" >&2
    sleep 3
  fi
  have="$(drones_of "$source" "$argument")"
  [ -n "$have" ] || die "cannot tell the drones of $source"

  if [ -z "$want" ]; then
    IDS=$have
  else
    IDS=$want
  fi
  [[ $IDS =~ ^[0-9]+(,[0-9]+)*$ ]] || die "drones: ids like 1,3, got '$IDS'"
  IFS=, read -r -a ID <<<"$IDS"
  COUNT=${#ID[@]}
  [ "$COUNT" -le 10 ] || die "at most 10 drones"
  for k in "${ID[@]}"; do
    [[ ,$have, == *,$k,* ]] || die "drone $k is not running (running: $have)"
  done
  local drones_arg="IDS=$IDS"
  if [ "$env" != gazebo ] && grep -qE '^\s*script_enabled:\s*true' "$REPO/src/magis_swarm_control/config/mission.yaml"; then
    confirm "script_enabled: will ARM and FLY real drones. Continue?"
  fi
  controller_transport
  MAKE_CONTROLLER="make --no-print-directory _step_controller MAGIS_SCRIPT=1 PROFILE=$PROFILE $drones_arg ROS_DOMAIN_ID=$DOMAIN ${ROS_LOCALHOST_ONLY:+ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY} TTY=\"$CONTROLLER_TTY\""

  if [ "$COUNT" -eq 1 ]; then
    running magis-controller && die "controller already running"
    single "$drones_arg"
    return
  fi
  multi
}

# one drone: the drone screen here, the controller behind it (full log in a file); closing the screen stops the controller
single() { # IDS=k
  local logdir="$HOME/.magis/logs" log
  mkdir -p "$logdir"
  log="$logdir/controller_$(date +%Y%m%d_%H%M%S).log"
  ensure_container || die "cannot start container $NAME (docker running?)"
  (
    sleep 3                               # the screen must be listening before the controller speaks
    exec make --no-print-directory -C "$REPO" _step_controller MAGIS_SCRIPT=1 PROFILE="$PROFILE" "$1" ROS_DOMAIN_ID="$DOMAIN" ${ROS_LOCALHOST_ONLY:+ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY} \
      TTY="${CONTROLLER_TTY#-t }" </dev/null >"$log" 2>&1
  ) &
  trap 'stop_controller_quietly' EXIT
  echo "drone $IDS: starting the controller (log: $log), Ctrl-C stops it, domain $DOMAIN"
  clear
  docker exec -it "$NAME" /entrypoint.sh python3 -u -c "$MONITOR_PY" "$IDS" "$IDS" || true
}

stop_controller_quietly() {
  trap - EXIT
  if running magis-controller; then
    docker exec magis-controller pkill -INT -f 'ros2 launch' >/dev/null 2>&1 || true
    timeout 15 docker wait magis-controller >/dev/null 2>&1 || docker stop -t 5 magis-controller >/dev/null 2>&1 || true
  fi
  wait 2>/dev/null || true
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  echo "controller stopped"
}

stop() {
  local profile
  profile="$(cat "$REPO/.magis_profile" 2>/dev/null || true)"
  if running magis-controller; then
    if [ -f "$PROFILES_DIR/$profile.yaml" ] && [ "$(profile_value "$profile" env)" = real ]; then
      confirm "REAL drones: stopping leaves them uncontrolled. All landed? Stop?"
    fi
    docker exec magis-controller pkill -INT -f 'ros2 launch' >/dev/null 2>&1 || true
    timeout 15 docker wait magis-controller >/dev/null 2>&1 || docker stop -t 5 magis-controller >/dev/null 2>&1 || true
    timeout 10 bash -c 'while docker inspect magis-controller >/dev/null 2>&1; do sleep 0.3; done' || true
  fi
  tmux kill-session -t "=$SESSION" 2>/dev/null || true
  docker rm -f "$NAME" >/dev/null 2>&1 || true
  echo "controller stopped"
}

case "${1:-}" in
  --pane) pane "$2" ;;
  stop) stop ;;
  "" | [0-9]*) start "${1:-}" ;;
  *) sed -n '2,15p' "$SELF"; exit 1 ;;
esac
