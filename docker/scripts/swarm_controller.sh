#!/usr/bin/env bash
# The swarm controller of the running use case (gazebo-camera, real-camera or real-mocap). Run ./docker/scripts/swarm_up.sh first.
#
#   ./docker/scripts/swarm_controller.sh            all the drones that are running
#   ./docker/scripts/swarm_controller.sh 2          drone 2 only
#   ./docker/scripts/swarm_controller.sh 1,3        real: drones 1 and 3 (ArUco ids)
#   ./docker/scripts/swarm_controller.sh stop       stop the controller and close its screen
#
# 2 or more drones: a tmux session
#       top:     swarm status            |  controller (make controller, unfiltered)
#       bottom:  one pane per drone: its state, fault, battery, position, tracking error and events
# 1 drone: no tmux. This terminal shows the drone screen (state, fault, battery, position, errors, swarm and drone
#       events); the controller runs behind it, its full log in logs/system/. Ctrl-C stops both.
#
# ROS domain: ROS_DOMAIN_ID if set, else the one of the running use case. NO_ATTACH=1 creates the session only.
set -euo pipefail

SELF="$(readlink -f "$0")"
REPO="$(cd "$(dirname "$SELF")/../.." && pwd)"
SESSION="${GZ_CTL_SESSION:-swarmctl}"
NAME=magis-mon
IMAGE=magis-sim:foxy
PROFILES_DIR="$REPO/config/profiles"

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
    -e HOME=/home/magis -e ROS_DOMAIN_ID="$DOMAIN" -e MAGIS_WS="$REPO" -v "$REPO:$REPO:ro" -w "$REPO" \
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

view, ids = sys.argv[1], [int(k) for k in sys.argv[2].split(",")]
mine = None if view == "swarm" else int(view)
count = len(ids)
GREEN, YELLOW, RED, GREY, BOLD, PLAIN = "32", "93", "1;91", "90", "1", "0"
ALERT = "1;91;47"                              # bright red on white: a landing caused by an error
events = collections.deque(maxlen=300)         # [clock, colour, text, count, first clock, key]
latest = {}                                    # drone (None = swarm) -> its newest event
recent, shown = {}, {}
swarm = {"state": None, "stage": None, "queued": [], "up": None}


def new_drone():
    return {"state": None, "fault": None, "odom": None, "fcu": None, "volt": None, "track": None, "error": None,
            "terr": None, "yawprev": None, "yawrate": None, "barrier": None, "limits": {}}


def wrap(angle):
    "an angle difference in radians, into -pi .. pi (yaw 179 deg against -179 deg is 2 deg apart, not 358)"
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


drones = {k: new_drone() for k in ids}


def short(state):
    return {"FORMATION_MAKING_LINEAR": "FORMING LINE", "FORMATION_MAKING_CIRCLE": "FORMING CIRCLE"}.get(state, state or "?")


def event(text, colour=PLAIN, who=None, quiet=0.0):
    "who: the drone it is about (None = the whole swarm). The swarm pane takes swarm events and what other panes mark."
    if mine is not None and who != mine and not (who is None and count == 1):    # one drone: its screen shows the swarm events too
        return
    key = re.sub(r"[-\d.]+", "N", text)
    now = time.strftime("%H:%M:%S")
    last = latest.get(who)
    if last and last[5] == key and events and last in events:     # the same message again: one line, "since ..." and a count
        last[2], last[3] = text, last[3] + 1
        return
    if mine is None and who is not None:
        text = "drone%d: %s" % (who, text)
    entry = [now, colour, text, 1, now, key]                      # clock, colour, text, count, first clock, key
    events.append(entry)
    latest[who] = entry


def on_log(msg):
    if msg.name != "swarm_control_node":
        return
    line = msg.msg
    m = re.match(r"\[STATE\] >>> (\w+) STARTED", line)
    if m:
        if m.group(1) == "INIT":
            for k in ids:
                drones[k].update(state=None, fault=None, track=None, terr=None, yawprev=None, yawrate=None, barrier=None, limits={})
            swarm.update(stage=None, queued=[])
        swarm["state"] = m.group(1)
        return
    m = re.match(r"\[FSM\] drone(\d+): (\w+) -> (\w+) \((.*)\)", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["state"] = m.group(3)
            if mine is not None or m.group(3) in ("LANDING", "LANDED"):      # the swarm pane shows every drone's landing
                event("%s -> %s (%s)" % (short(m.group(2)), short(m.group(3)), m.group(4)), GREEN, k)
        return
    m = re.match(r"\[FSM\] (\w+) -> (\w+) \((.*)\)", line)
    if m:
        swarm.update(state=m.group(2), stage=None)
        event("%s -> %s (%s)" % (short(m.group(1)), short(m.group(2)), m.group(3)), GREEN)
        return
    m = re.match(r"\[STAGE\] \w+: (?:\w+ -> )?(\w+) \(", line)
    if m:
        swarm["stage"] = m.group(1)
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
    m = re.match(r"WARN \[SAFETY\] FAULT drone(\d+): (\w+)(.*)", line)
    if m:
        k = int(m.group(1))
        if k in drones and drones[k]["fault"] != "KILLED":
            drones[k]["fault"] = m.group(2)
        event("FAULT " + m.group(2).lower() + (m.group(3) if mine is not None else ""), RED, k, quiet=2)
        return
    m = re.match(r"\[SAFETY\] drone(\d+): cause cleared", line) or re.match(r"\[FAULT\] drone(\d+): .*cleared", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["fault"] = None
        event("fault cleared", GREEN, k, quiet=2)
        return
    m = re.match(r"ERROR KILL: drone(\d+) disarmed", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["fault"] = "KILLED"
        event("KILLED", RED, k)
        return
    m = re.match(r"\[SAFETY\] boundary limit on drone(\d+):", line)
    if m:
        what = " and ".join(w for w, key in (("wall", "arena wall"), ("geofence pyramid", "geofence pyramid")) if key in line)
        event("%s limit" % (what or "boundary"), YELLOW, int(m.group(1)), quiet=3)
        return
    m = re.match(r"\[SAFETY\] barrier ON drone(\d+): too close to drone(\d+) \(gap ([-\d.]+) cm\)", line)
    if m:                                       # the collision filter takes over: the drone brakes
        k = int(m.group(1))
        if k in drones:
            drones[k]["barrier"] = (int(m.group(2)), float(m.group(3)))
        event("barrier: drone%s at %.0f cm" % (m.group(2), float(m.group(3))), YELLOW, k)
        return
    m = re.match(r"\[SAFETY\] barrier OFF drone(\d+)", line)
    if m:
        k = int(m.group(1))
        if k in drones:
            drones[k]["barrier"] = None
        event("barrier clear", GREEN, k)
        return
    m = re.match(r"\[LIMIT\] drone(\d+): (.+?) below max again \(([\d.]+) s\)", line)
    if m:                                       # the low level came off a maximum
        k = int(m.group(1))
        if k in drones:
            drones[k]["limits"].pop(m.group(2), None)
        event("%s ok (%s s)" % (m.group(2), m.group(3)), GREEN, k)
        return
    m = re.match(r"\[LIMIT\] drone(\d+): (.+)", line)
    if m:                                       # the low level reached a maximum
        k = int(m.group(1))
        if k in drones:
            drones[k]["limits"][re.split(r" at ", m.group(2))[0]] = m.group(2)
        event(m.group(2), YELLOW, k)
        return
    m = re.match(r"(?:ERROR )?\[SAFETY\] PROXIMITY: drone(\d+) and drone(\d+) are ([\d.]+) cm apart \(limit (\d+) cm\)", line)
    if m:                                       # two drones too close in the air: both land (their own LANDING lines follow)
        for k in (int(m.group(1)), int(m.group(2))):
            if k in drones:
                drones[k]["fault"] = "PROXIMITY"
        event("TOO CLOSE: drone%s and drone%s %s cm apart (limit %s cm), both land" % (m.group(1), m.group(2), m.group(3), m.group(4)), ALERT)
        return
    m = re.match(r"ERROR drone(\d+): LANDING due to (.*)", line)
    if m:                                       # landing because of an error: the one thing that must not be missed
        event("LANDING due to " + m.group(2), ALERT, int(m.group(1)))
        return
    m = re.match(r"drone(\d+): controlled landing: holding x/y .*?descending at ([\d.]+) m/s from z ([-\d.]+) m", line)
    if m:
        event("landing from %s m, %s m/s" % (m.group(3), m.group(2)), GREEN, int(m.group(1)))
        return
    m = re.match(r"drone(\d+): controlled landing: ([\d.]+) m above the floor .*?x/y error ([\d.]+) cm", line)
    if m:
        event("touchdown %s cm off, disarm" % m.group(3), GREEN, int(m.group(1)))
        return
    m = re.match(r"WARN drone(\d+): firmware LAND \((.*)\): throttle only", line)
    if m:
        event("firmware landing: %s" % m.group(2), YELLOW, int(m.group(1)))
        return
    m = re.match(r"\[SAFETY\] collision retreat: drone(\d+) held .*?against drone(\d+)", line)
    if m:
        event("retreating from drone%s" % m.group(2), YELLOW, int(m.group(1)), quiet=3)
        return
    m = re.match(r"\[TRACK\] drone(\d+) pos err rms ([\d.]+) max ([\d.]+)", line)
    if m:
        if int(m.group(1)) in drones:
            drones[int(m.group(1))]["track"] = (100 * float(m.group(2)), 100 * float(m.group(3)))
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
            fault = m.group(3)
            drones[k]["fault"] = None if fault == "NONE" else ("KILLED" if fault.startswith("F2") else drones[k]["fault"] or fault)
        return
    if re.match(r"(WARN|ERROR) |\[(STOP|GOTO|WAVE|FORMATION|SAFETY)\]", line):
        colour = RED if line.startswith("ERROR") or "refused" in line else YELLOW if re.match(r"WARN|\[(STOP|SAFETY)\]", line) else PLAIN
        line = re.sub(r"^(WARN|ERROR) ", "", line)
        named = sorted(set(int(n) for n in re.findall(r"drone(\d+)", line)))
        if mine is None:
            event(line, colour, quiet=3)
        elif mine in named:
            event(line, colour, mine, quiet=3)


rclpy.init()
node = rclpy.create_node("monitor_%s" % (view if mine is None else "drone%d" % mine))
node.create_subscription(Log, "/rosout", on_log, 200)
for k in ids if mine is None else [mine]:
    def odom(m, d=drones[k]):
        p = m.pose.pose.position
        d["odom"] = (time.time(), p.x, p.y, p.z)

    def fcu(m, d=drones[k]):
        d["fcu"] = (time.time(), m)

    def battery(m, d=drones[k]):
        d["volt"] = m.voltage

    def tracking(m, d=drones[k]):
        a = m.data
        if len(a) >= 7:
            d["error"] = (time.time(), 100 * math.dist(a[1:4], a[4:7]))
        # /droneK/controller/tracking = [time, ref xyz, actual xyz, ref velocity xyz, actual velocity xyz, ref yaw, actual yaw]
        # every error is ACTUAL - REFERENCE (the reference comes from the high level controller; the actual from /droneK/odom)
        if len(a) >= 15:
            pos = [100 * (a[4 + i] - a[1 + i]) for i in range(3)]                       # cm
            vel = [100 * (a[10 + i] - a[7 + i]) for i in range(3)]                      # cm/s
            yaw = math.degrees(wrap(a[14] - a[13]))                                     # deg
            before = d["yawprev"]
            if before and 0.0 < a[0] - before[0] < 0.5:                                 # yaw rate = change of the wrapped yaw per second
                dt = a[0] - before[0]
                inst = math.degrees(wrap(a[14] - before[2]) / dt - wrap(a[13] - before[1]) / dt)   # actual rate - reference rate
                d["yawrate"] = inst if d["yawrate"] is None else 0.7 * d["yawrate"] + 0.3 * inst    # light smoothing
            d["yawprev"] = (a[0], a[13], a[14])
            d["terr"] = (time.time(), pos, vel, yaw)

    node.create_subscription(Odometry, "/drone%d/odom" % k, odom, qos_profile_sensor_data)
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


def facts(k):
    d, now = drones[k], time.time()
    f = {"state": short(d["state"]), "fault": d["fault"]}
    if d["fcu"] and now - d["fcu"][0] < 1.5 and d["fcu"][1].connected:
        s = d["fcu"][1]
        f["link"], f["armed"] = True, s.armed
        f["flags"] = [name for name, on in (("CRASH", s.crash), ("SIGNAL LOSS", s.signal_loss), ("LOW BATTERY", s.low_battery)) if on]
    else:
        f["link"], f["armed"], f["flags"] = False, None, []
    if d["odom"] and now - d["odom"][0] < 1.0:
        f["pos"] = tuple(steady((k, i), d["odom"][i + 1], 0.03) for i in range(3))
    else:
        f["pos"] = None
    f["error"] = steady((k, "err"), d["error"][1], 1.5) if d["error"] and now - d["error"][0] < 0.6 else None
    te = d["terr"]
    if te and now - te[0] < 0.6:                       # the per-axis errors, actual - reference; steady = no flicker from noise
        f["pe"] = [steady((k, "pe", i), te[1][i], 1.5) for i in range(3)]       # cm
        f["ve"] = [steady((k, "ve", i), te[2][i], 3.0) for i in range(3)]       # cm/s
        f["ye"] = steady((k, "ye"), te[3], 1.0)                                  # deg
        f["yre"] = steady((k, "yre"), d["yawrate"] or 0.0, 2.0)                  # deg/s
    else:
        f["pe"] = f["ve"] = f["ye"] = f["yre"] = None
    f["volt"] = None if d["volt"] is None else steady((k, "volt"), d["volt"], 0.1)
    f["track"] = d["track"]
    return f


def header():
    up = swarm["up"]
    controller = ("controller running", GREEN) if up else ("controller OFF", RED)
    if mine is None:
        all_facts = {k: facts(k) for k in ids}
        linked = sum(1 for f in all_facts.values() if f["link"] and f["pos"])
        rows = [("SWARM  %s%s" % (short(swarm["state"]), "  stage " + swarm["stage"] if swarm["stage"] else ""), BOLD),
                controller,
                ("%d/%d drones linked   queued: %s" % (linked, count, ", ".join(swarm["queued"]) or "-"),
                 PLAIN if linked == count else YELLOW),
                (" id state           fault        armed     x     y     z   err", GREY)]
        barrier = ["drone%d vs drone%d (%.0f cm)" % (k, drones[k]["barrier"][0], drones[k]["barrier"][1]) for k in ids if drones[k]["barrier"]]
        atmax = ["drone%d: %s" % (k, ", ".join(drones[k]["limits"])) for k in ids if drones[k]["limits"]]
        for k, f in all_facts.items():
            pos = "%5.2f %5.2f %5.2f" % f["pos"] if f["pos"] else " no odometry   "
            armed = "LINK" if not f["link"] else "yes" if f["armed"] else "no"
            err = "%.0fcm" % f["error"] if f["error"] is not None else "-"
            colour = RED if f["fault"] or not f["link"] or not f["pos"] else YELLOW if f["flags"] else PLAIN
            rows.append((" %2d %-15s %-12s %-5s %s %5s" % (k, f["state"][:15], (f["fault"] or "-")[:12], armed, pos, err), colour))
        rows.append(("barrier  " + ("; ".join(barrier) or "-"), RED if barrier else GREY))
        rows.append(("at max   " + ("; ".join(atmax) or "-"), YELLOW if atmax else GREY))
        return rows
    f = facts(mine)
    rows = [("DRONE %d" % mine, BOLD)]
    if not up:
        rows.append(controller)
    if count == 1 and up:
        rows.append(("swarm    %s%s" % (short(swarm["state"]), "  stage " + swarm["stage"] if swarm["stage"] else ""), BOLD))
    rows += [("state    " + f["state"], PLAIN),
             ("fault    " + (f["fault"] or "none"), RED if f["fault"] else GREEN),
             ("link     " + ("ok" if f["link"] else "LOST"), PLAIN if f["link"] else RED),
             ("armed    " + ("-" if f["armed"] is None else "yes" if f["armed"] else "no"), PLAIN),
             ("battery  " + ("-" if f["volt"] is None else "%.1f V" % f["volt"]), PLAIN),
             ("barrier  " + ("ON vs drone%d (%.0f cm)" % drones[mine]["barrier"] if drones[mine]["barrier"] else "off"),
              RED if drones[mine]["barrier"] else GREEN),
             ("at max   " + (", ".join(drones[mine]["limits"]) or "-"), YELLOW if drones[mine]["limits"] else GREEN)]
    if f["flags"]:
        rows.append(("         " + ", ".join(f["flags"]), RED))
    if f["pos"]:
        rows.append(("x y z    %.2f %.2f %.2f" % f["pos"], PLAIN))
    else:
        rows.append(("x y z    NO ODOMETRY", RED))
    def n0(v):
        v = int(round(v))
        return "%+d" % v if v else "0"

    def n1(v):
        v = round(v, 1) + 0.0
        return "%+.1f" % v if v else "0.0"

    if f["pe"] is None:
        rows += [("pos err  -", PLAIN), ("vel err  -", PLAIN), ("yaw err  -", PLAIN)]
    else:
        total = "" if f["error"] is None else "   (%.0f)" % f["error"]
        rows.append(("pos err  x %s  y %s  z %s cm%s" % (n0(f["pe"][0]), n0(f["pe"][1]), n0(f["pe"][2]), total), PLAIN))
        rows.append(("vel err  x %s  y %s  z %s cm/s" % (n0(f["ve"][0]), n0(f["ve"][1]), n0(f["ve"][2])), PLAIN))
        rows.append(("yaw err  %s deg   rate %s deg/s" % (n1(f["ye"]), n1(f["yre"])), PLAIN))
    rows.append(("(errors = actual - reference)", GREY))
    if f["track"]:
        rows.append(("last log rms %.0f, max %.0f cm" % f["track"], GREY))
    return rows


def draw(previous):
    width, height = shutil.get_terminal_size((80, 24))
    lines = ["\x1b[%sm%s\x1b[0m" % (colour, text[:width]) for text, colour in header()][:height]
    room = height - len(lines) - 1
    if room > 0:
        lines.append("\x1b[90m%s\x1b[0m" % ("-- events " + "-" * width)[:width])
        tail = []
        for clock, colour, text, count, first, _ in list(events)[-room:]:
            stamp = clock[3:] if width < 50 else clock
            if count > 1:                       # repeated: no new line, just how long it has been going on
                stamp, text = "", "%s (running since %s)" % (text, first[3:] if width < 50 else first)
            for part in textwrap.wrap(("%s %s" % (stamp, text)).strip(), width, subsequent_indent="  "):
                tail.append("\x1b[%sm%s\x1b[0m" % (colour, part))
        lines += tail[-room:]
    screen = "\x1b[H" + "\r\n".join(line + "\x1b[K" for line in lines) + "\x1b[J"
    if screen != previous:
        sys.stdout.write(screen)
        sys.stdout.flush()
    return screen


sys.stdout.write("\x1b[?25l\x1b[2J")
previous, up_since, asked = "", None, 0.0
try:
    while True:
        time.sleep(0.5)
        up = "swarm_control_node" in node.get_node_names()
        if up != swarm["up"]:
            if up:
                up_since = time.time()
                event("controller running", GREEN, mine)
            elif swarm["up"]:
                event("controller stopped", RED, mine)
                swarm.update(state=None, stage=None, queued=[])
                for k in ids:
                    drones[k].update(state=None, fault=None, track=None, terr=None, yawprev=None, yawrate=None, barrier=None, limits={})
            swarm["up"] = up
        # opened late: ask once for the current state (the controller prints it as a table)
        if mine is None and up and swarm["state"] is None and time.time() - up_since > 6 and time.time() - asked > 10:
            asker.publish(String(data="STATUS"))
            asked = time.time()
        previous = draw(previous)
except KeyboardInterrupt:
    pass
sys.stdout.write("\x1b[?25h\r\n")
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
    echo "already open (./docker/scripts/swarm_controller.sh stop to restart)"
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
  logdir="$REPO/logs/system"
  mkdir -p "$logdir"

  tmux new-session -d -s "$SESSION" -x "$cols" -y "$lines" -c "$REPO" "$(monitor_cmd swarm)"
  tmux set-option -t "=$SESSION:" history-limit 50000
  p_swarm=$(tmux display-message -p -t "=$SESSION:" '#{pane_id}')
  p_row=$(tmux split-window -v -l 48% -t "$p_swarm" -c "$REPO" -P -F '#{pane_id}' "$(monitor_cmd "${ID[0]}")")
  p_ctl=$(tmux split-window -h -l 60% -t "$p_swarm" -c "$REPO" -P -F '#{pane_id}')
  label "$p_swarm" "swarm status"
  label "$p_ctl" "controller"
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
    " $PROFILE d$IDS d$DOMAIN | Ctrl-b d leaves "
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
  tmux select-pane -t "$p_ctl"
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
  if [ "$env" != gazebo ] && grep -qE '^\s*script_enabled:\s*true' "$REPO/config/swarm/mission.yaml"; then
    confirm "script_enabled: will ARM and FLY real drones. Continue?"
  fi
  controller_transport
  MAKE_CONTROLLER="make --no-print-directory _step_controller MAGIS_SCRIPT=1 PROFILE=$PROFILE $drones_arg ROS_DOMAIN_ID=$DOMAIN TTY=\"$CONTROLLER_TTY\""

  if [ "$COUNT" -eq 1 ]; then
    running magis-controller && die "controller already running"
    single "$drones_arg"
    return
  fi
  multi
}

# one drone: the drone screen here, the controller behind it (full log in a file); closing the screen stops the controller
single() { # IDS=k
  local logdir="$REPO/logs/system" log
  mkdir -p "$logdir"
  log="$logdir/controller_$(date +%Y%m%d_%H%M%S).log"
  ensure_container || die "cannot start container $NAME (docker running?)"
  (
    sleep 3                               # the screen must be listening before the controller speaks
    exec make --no-print-directory -C "$REPO" _step_controller MAGIS_SCRIPT=1 PROFILE="$PROFILE" "$1" ROS_DOMAIN_ID="$DOMAIN" \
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
