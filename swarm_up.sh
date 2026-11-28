#!/usr/bin/env bash
# One use case (the make profiles) in a tmux session: every step of the profile in its own pane, plus the topic checklist.
# A step's make command is typed into its pane only after the previous step's topics are flowing.
#
#   ./swarm_up.sh real_mocap     1,2,3    mocap: the position comes from the mocap.  Checks: mocap pose + velocity of these drones, their magisros topics
#   ./swarm_up.sh real_camera    1,3      camera: the position comes from the camera + EKF.  Checks: the camera, the detector, magisros topics of these drones
#   ./swarm_up.sh gazebo_camera  1,2      simulation (drones 1..N in sequence, at most 4), the same checks as real_camera
#   ./swarm_up.sh real_mocap_camera 1,2   camera + EKF fly the drones, the mocap only watches (for the graphs): checks of both
#   ./swarm_up.sh vision_test    1,2      accuracy test, no flight: mocap (camera + these drones), camera, magisros, EKF; each drone compared separately
#   ./swarm_up.sh                         the saved use case (make use)
#   ./swarm_up.sh stop                    stop everything (also the controller and the command panes)
#
# The list = the drones of THIS experiment (1 to 4, drone K carries ArUco id K): 1,2,3  or  1 2 3  or  drone1,drone2. Their addresses come from their
# entries in src/magis_bringup/config/drones.yaml; the others are left alone. Other bodies in the mocap packets are ignored. (Short words work too:
# mocap, camera, gazebo, vision.) Without a list: the enabled drones of drones.yaml (Gazebo: 2 drones).
#
#   Make settings follow the use case and go to every step:  ./swarm_up.sh real_camera 1,3 TOF=true MODE=browser
#   Settings of this script: ROS_DOMAIN_ID=21 GATE_TIMEOUT=120 NO_ATTACH=1, gazebo also SPACING=0.6 GUI=true
#
# Next: ./swarm_controller.sh (not in vision_test; there ./vision_compare.sh), then ./swarm_commands.sh.
# Panes show their start-up, then only changes, warnings and errors; the checklist redraws only when something changes.
# Full output: ~/.magis/logs/<use case>_<time>/
# In tmux: click a pane to select it, scroll with the mouse, Ctrl-b d leaves (everything keeps running).
set -euo pipefail

SELF="$(readlink -f "$0")"
REPO="$(dirname "$SELF")"
export SESSION="${GZ_SESSION:-swarm}"
CMD_SESSION="${GZ_CMD_SESSION:-swarmcmd}"
CTL_SESSION="${GZ_CTL_SESSION:-swarmctl}"
PROFILES_DIR="$REPO/src/magis_bringup/profiles"
# every container a use case can start, in the order they are stopped
ALL_CONTAINERS="magis-controller magis-eval magis-record magis-replay magis-ekf-fusion magis-drones-sim magis-real \
magis-camera magis-gazebo magis-mocap magis-bag"     # magis-bag last: it records the shutdown too

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-21}"
export SPACING="${SPACING:-0.6}"       # gazebo: metres between drones at spawn; the planner needs more than 0.40
export GUI="${GUI:-true}"
export GATE_TIMEOUT="${GATE_TIMEOUT:-120}"

die() { echo "swarm_up: $*" >&2; exit 1; }
alive() { tmux has-session -t "=$SESSION" 2>/dev/null; }
running() { docker ps --format '{{.Names}}' | grep -qx "$1"; }

status() { # colour text
  tmux set-option -t "=$SESSION:" status-style "bg=$1,fg=black" 2>/dev/null || true
  tmux set-option -t "=$SESSION:" status-left " $2 " 2>/dev/null || true
}

type_in() { # pane command
  tmux send-keys -t "$1" -l "$2"
  tmux send-keys -t "$1" Enter
}

profile_value() { # profile key
  sed -n "s/^$2: *\([^#]*[^# ]\).*/\1/p" "$PROFILES_DIR/$1.yaml" | head -1
}

# what the Makefile itself would use for a variable, with the same settings
make_value() { # variable [make settings...]
  local var=$1
  shift
  (cd "$REPO" && make -s --no-print-directory --eval 'swarm-print: ; @echo $('"$var"')' swarm-print "$@" </dev/null)
}

# shared-memory files left by programs that were killed can stop new programs from receiving topics
clean_shared_memory() {
  command -v fuser >/dev/null || return 0
  [ -z "$(docker ps -q --filter name=magis-)$(docker ps -q --filter name=drona-web)" ] || return 0
  local f
  for f in /dev/shm/*fastrtps*; do
    [ -O "$f" ] || continue
    fuser -s "$f" 2>/dev/null || rm -f "$f"
  done
}

# Nothing of ours runs yet, so any robot topic seen on this ROS domain comes from SOMEBODY ELSE: usually another computer on the same
# network running this repository on the same domain. Two simulations on one domain break each other (two /clock, two /spawn_entity: the
# drones never appear, the camera pictures stop). Refuse to start, and say what to do.   SKIP_DOMAIN_CHECK=1 starts anyway.
check_domain_free() {
  [ -z "${SKIP_DOMAIN_CHECK:-}" ] || return 0
  docker image inspect magis-sim:foxy >/dev/null 2>&1 || return 0
  echo "checking that nobody else is using ROS domain $ROS_DOMAIN_ID ..."
  local seen
  seen="$(docker run --rm --init --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" \
    --name magis-gate-domain magis-sim:foxy bash -c 'source /opt/ros/foxy/setup.bash && timeout 30 ros2 topic list --no-daemon --spin-time 5' 2>/dev/null |
    grep -E '^/(clock$|gazebo/|real/|ekf2/|drone[0-9]+/|swarm/)' || true)"
  [ -z "$seen" ] && return 0
  echo "swarm_up: ROS domain $ROS_DOMAIN_ID is ALREADY IN USE by something that is not this run, for example:" >&2
  printf '%s\n' "$seen" | head -6 | sed 's/^/    /' >&2
  die "not started. Probably another computer on this network (ask your team), or a program left running here. Use your own domain:  ./swarm_up.sh <experiment> <drones> ROS_DOMAIN_ID=37   (SKIP_DOMAIN_CHECK=1 to start anyway)"
}

# ---------------------------------------------------------------- stop

stop_all() {
  local c saved env=""
  saved="$(cat "$REPO/.magis_profile" 2>/dev/null || true)"
  [ -n "$saved" ] && [ -f "$PROFILES_DIR/$saved.yaml" ] && env="$(profile_value "$saved" env)"
  if [ "$env" = real ] && [ -z "${FORCE:-}" ] && { running magis-controller || running magis-real; }; then
    echo "REAL DRONES are connected: stopping cuts their control link. Land and disarm them first."
    [ -t 0 ] || die "not stopped (FORCE=1 ./swarm_up.sh stop to stop anyway)"
    read -r -p "Are all drones landed and disarmed? Stop now? [y/N] " c
    [[ $c == [yY]* ]] || die "not stopped"
  fi
  for c in $ALL_CONTAINERS; do   # Ctrl-C first, so ROS shuts down cleanly
    running "$c" || continue
    echo "stopping $c"
    docker exec "$c" pkill -INT -f 'ros2 (launch|bag|run)' >/dev/null 2>&1 || true
    timeout 15 docker wait "$c" >/dev/null 2>&1 || docker stop -t 5 "$c" >/dev/null 2>&1 || true
  done
  if running magis-monitor; then
    docker exec magis-monitor pkill -INT -f start_ros.py >/dev/null 2>&1 || true
    timeout 8 docker wait magis-monitor >/dev/null 2>&1 || true
  fi
  for c in magis-monitor magis-view magis-cmd magis-mon magis-vcmp $(docker ps --format '{{.Names}}' | grep '^magis-gate-' || true); do
    running "$c" && { docker stop -t 3 "$c" >/dev/null 2>&1 || true; }
  done
  tmux kill-session -t "=$CMD_SESSION" 2>/dev/null || true
  tmux kill-session -t "=${GZ_CMP_SESSION:-visioncmp}" 2>/dev/null || true
  tmux kill-session -t "=$CTL_SESSION" 2>/dev/null || true
  tmux kill-session -t "=$SESSION" 2>/dev/null || true
  clean_shared_memory
  echo "stopped"
}

# ---------------------------------------------------------------- pane output: only what matters

read -r -d '' FILTER_PY <<'PYTHON' || true
import collections, os, re, signal, sys, time

step, logdir, env = sys.argv[1], sys.argv[2], sys.argv[3]
signal.signal(signal.SIGINT, signal.SIG_IGN)     # Ctrl-C stops the make command; this ends when its output ends
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07|\x1b[()][A-Z0-9]")
log = open(os.path.join(logdir, step + ".log"), "ab", buffering=0)
GREEN, YELLOW, RED, GREY, BOLD = "32", "33", "31", "90", "1"


def out(text=""):
    sys.stdout.write(text + "\r\n")              # \r: docker leaves the terminal in raw mode
    sys.stdout.flush()


def say(text, colour="0"):
    out("\033[90m%s\033[0m  \033[%sm%s\033[0m" % (time.strftime("%H:%M:%S"), colour, text))


def checklist():
    "redraws the topic monitor's board only when it differs from the one on screen"
    pending, shown = b"", None
    while True:
        chunk = os.read(sys.stdin.fileno(), 65536)
        if not chunk:
            break
        pending += chunk
        while b"\x1b[J" in pending:              # the monitor ends every frame with this
            frame, pending = pending.split(b"\x1b[J", 1)
            text = frame.decode("utf-8", "replace")
            if "\x1b[H" not in text:
                continue
            text = text.rsplit("\x1b[H", 1)[1].replace("\r", "").replace("\x1b[K", "").rstrip("\n")
            plain = ANSI.sub("", text)
            if plain == shown:
                continue
            shown = plain
            now = time.strftime("%H:%M:%S")
            sys.stdout.write("\x1b[H\x1b[2J" + text.replace("\n", "\r\n") + "\r\n\r\n\x1b[90mlast change %s\x1b[0m\r\n" % now)
            sys.stdout.flush()
            log.write(("--- %s\n%s\n" % (now, plain)).encode())
    if shown is None:
        say("the topic checklist did not start:", RED)
        for line in ANSI.sub("", pending.decode("utf-8", "replace")).splitlines()[-8:]:
            out(line)
    else:
        say("topic checklist stopped", YELLOW)


ISSUE = re.compile(r"\[(WARN|WARNING|ERROR|FATAL|Wrn|Err)\]|Traceback \(most recent|process has died|Segmentation fault|"
                   r"^docker: |Error response from daemon|^make(\[\d+\])?: \*\*\*|stopped: stopping both|^WARNING:|"
                   r"is already running|No rule to make|not a step of the profile|no profile chosen|no USB camera found|must be (usb|true)")
BENIGN = re.compile(r"Couldn't locate specified \.ini|XDG_RUNTIME_DIR not set|Deleting a connection right after creation|echo \"")
once, recent = set(), {}
state = {"markers": None, "slow": False, "total": 0, "camera_low": False, "mocap_bad": False}
position, fcu, physics, lost, silent = {}, set(), set(), {}, set()


def first(key):
    if key in once:
        return False
    once.add(key)
    return True


def issue(line):
    short = re.sub(r"^\[[\w.\-]+-\d+\] ", "", line)
    match = re.match(r"\[(\w+)\] (?:\[[\d.]+\] )?\[([^\]]+)\]:? (.*)", short)
    if match:
        text = re.sub(r"^\[drone\d+\] ", "", match.group(3))
        short = "%s %s: %s" % (match.group(1).upper(), match.group(2), text)
    colour = YELLOW if re.search(r"\[(WARN|WARNING|Wrn)\]", line) else RED
    key = re.sub(r"\d+(\.\d+)?", "N", short)
    seen = recent.get(key)
    if seen and time.time() - seen[0] < 30:      # the same message again and again: count it instead
        seen[1] += 1
        return
    say(short + ("   (+%d more like it)" % seen[1] if seen and seen[1] else ""), colour)
    recent[key] = [time.time(), 0]


def camera(line):
    if re.match(r"(camera: mode|browser: open|camera pose:) ", line):
        say(re.sub(r"  \(camera settings from .*\)$", "", line))
        return True
    m = re.search(r"\[[\w.]+\]: (/dev/\S+: \d+x\d+ @ .*)", line)
    if m:
        say("camera opened: " + m.group(1), GREEN)
        return True
    if re.search(r"publishing \S+/\{image_raw", line):
        say("camera publishing images", GREEN)
        return True
    m = re.search(r"cam\d+: (open http\S+ .*)", line)
    if m:
        say(m.group(1), YELLOW)
        return True
    m = re.search(r"\[INFO\].*cam\d+: ([\d.]+) fps", line)
    if m:                                        # the camera driver's rate report
        rate = float(m.group(1))
        if first("driver"):
            say("camera running at %.0f fps" % rate, GREEN)
        elif rate < 10 and not state["camera_low"]:
            say("WARN camera slow: %.0f fps" % rate, YELLOW)
            state["camera_low"] = True
        elif rate >= 12 and state["camera_low"]:
            say("camera speed back: %.0f fps" % rate, GREEN)
            state["camera_low"] = False
        return True
    m = re.search(r"^gazebo: world (\S+), gui (\w+)", line)
    if m:
        say("starting Gazebo: world %s, window %s" % m.groups())
    elif "Successfully spawned entity [cam" in line:
        say("camera placed in the room")
    elif "intrinsics from camera_info" in line:
        say("camera images arriving: " + re.search(r"camera_info (\d+x\d+)", line).group(1), GREEN)
    elif re.search(r"marker (\d+) -> /raw_aruco", line):
        k = re.search(r"marker (\d+) -> /raw_aruco", line).group(1)
        if first("marker" + k):
            say("marker %s found" % k, GREEN)
    else:
        m = re.search(r"cam\d+: ([\d.]+) frames/s, marker seen in (\d+)% of frames", line)
        if not m:
            return False
        rate, seen = float(m.group(1)), int(m.group(2))
        per = re.search(r"per marker: (.*)$", line)
        per = "   per marker: " + re.sub(r"(\d+):(\d+%)", r"id \1 \2", per.group(1)) if per and per.group(1) != "none" else ""
        if first("detector"):
            say("detector running")
        good = seen >= 90
        if good and state["markers"] is None:
            say("markers detected: at least one in %d%% of the frames, %.0f frames/s%s" % (seen, rate, per), GREEN)
        elif good and state["markers"] is False:
            say("markers detected again: at least one in %d%% of the frames%s" % (seen, per), GREEN)
        elif not good and state["markers"]:
            say("WARN markers detected in only %d%% of the frames (%.0f frames/s)%s" % (seen, rate, per), YELLOW)
        if good or state["markers"] is not None:
            state["markers"] = good
        if state["markers"] is not None and rate < 10 and not state["slow"]:
            say("WARN detector slow: %.0f frames/s" % rate, YELLOW)
            state["slow"] = True
        elif state["slow"] and rate >= 12:
            say("detector speed back: %.0f frames/s" % rate, GREEN)
            state["slow"] = False
    return True


def odometry(line):
    "drone_odom_publisher: who feeds /droneK/odom, and when that input stops and returns"
    m = re.search(r"\[drone_odom_publisher\]: (drone\d+): .* -> /drone\d+/odom", line)
    if m:
        say("%s  publishing /%s/odom" % (m.group(1), m.group(1)))
        return True
    m = re.search(r"\[drone_odom_publisher\]: (drone\d+): (no \w+ input|\w+ input ok)", line)
    if m:
        if m.group(2).startswith("no "):
            silent.add(m.group(1))
            say("%s  %s: no odometry" % (m.group(1), m.group(2)), RED)
        elif m.group(1) in silent:
            silent.discard(m.group(1))
            say("%s  odometry back" % m.group(1), GREEN)
        return True
    return False


def connected(drone):
    ready = fcu & physics if env == "gazebo" else fcu
    if drone in ready and first(drone + "connected"):
        say("%s  CONNECTED (%s)" % (drone, "flight controller + physics" if env == "gazebo" else "flight controller"), GREEN)
        done = len(ready)
        if state["total"] and done == state["total"] and first("all"):
            say("all %d drone(s) connected" % done, "1;32")


def drones(line):
    if odometry(line):
        return True
    if re.match(r"(mode:|odometry source:) ", line):
        say(line)
        return True
    m = re.match(r"drones: (\S+)$", line)
    if m:
        state["total"] = len(m.group(1).split(","))
        say("connecting to " + m.group(1))
        return True
    m = re.search(r"\[(drone\d+)\.magisros\]: waiting for FCU at (.*)", line)
    if m:
        if first(m.group(1) + "waiting"):
            say("%s  waiting for the flight controller at %s" % m.groups(), YELLOW)
        return True
    m = re.search(r"\[(drone\d+)\.magisros\]: .*FCU link lost", line)
    if m:
        fcu.discard(m.group(1))
        once.difference_update({m.group(1) + "connected", m.group(1) + "waiting", "all"})
        return False                             # the warning itself is printed as it is
    m = re.search(r"^gazebo: placing (\d+) drone", line)
    if m:
        state["total"] = int(m.group(1))
        say("placing %s drone(s) into Gazebo" % m.group(1))
        return True
    m = re.search(r"\[magis_bringup\] (drone\d+): spawn \(([^)]*)\)", line)
    if m:
        position[m.group(1)] = m.group(2)
        return True
    m = re.search(r"Successfully spawned entity \[(drone\d+)\]", line)
    if m:
        say("%s  placed at (%s)" % (m.group(1), position.get(m.group(1), "?")))
        return True
    m = re.search(r"\[sitl_(drone\d+)-\d+\] \[SITL\] physics backend (connected|stopped)", line)
    if m:
        if m.group(2) == "connected":
            physics.add(m.group(1))
            connected(m.group(1))
        else:
            physics.discard(m.group(1))
            once.discard(m.group(1) + "connected")
            say("%s  physics stopped answering" % m.group(1), RED)
        return True
    m = re.search(r"\[(drone\d+)\.magisros\]: FCU connected", line)
    if m:
        fcu.add(m.group(1))
        connected(m.group(1))
        return True
    m = re.search(r"\[INFO\].*\[(drone\d+)\.magisros\]: \[drone\d+\] (.*)", line)
    if m:                                        # what the drone did: arm, take-off, land, disarm
        if not m.group(2).startswith("fcu_url"):
            say("%s  %s" % (m.group(1), m.group(2).replace(" (service)", "")))
        return True
    return False


def ekf_fusion(line):
    if odometry(line):
        return True
    if line.startswith("camera pose:"):
        say(line)
        return True
    m = re.search(r"^ekf fusion(?: \(gazebo\))?: (.*)", line)
    if m:
        say("starting: " + re.sub(r"  \(settings: .*\)$", "", m.group(1)))
        return True
    m = re.search(r"\[(\d{9,}\.\d+)\] \[(drone\d+)\.ekf2_px4\]: drone\d+ \[px4\]: (\w+)", line)
    if m:
        when, drone, mode = float(m.group(1)), m.group(2), m.group(3)
        if mode == "TRACKING":
            if drone in lost:
                say("%s  TRACKING again (was lost %.1f s)" % (drone, when - lost.pop(drone)), GREEN)
            elif first(drone + "tracking"):
                say("%s  TRACKING" % drone, GREEN)
        elif mode == "LOST":
            lost[drone] = when
            say("%s  LOST: no position from the camera" % drone, RED)
        elif mode != "COASTING":                 # COASTING = a short gap, usually over within a frame or two
            say("%s  %s" % (drone, mode), YELLOW)
        return True
    return False


def mocap(line):
    m = re.search(r"listening on (udp://\S+): ", line)
    if m:
        say("listening on " + m.group(1))
        return True
    m = re.search(r"\[INFO\].* from ([\d.,]+) \| (.*) \| packets \d+, lost (\d+)", line)
    if m:                                        # the receiver's report every 5 s: shown first, and after a problem
        if first("packets") or state["mocap_bad"]:
            say("packets from %s: OK" % m.group(1), GREEN)
            for body in m.group(2).split(" | "):
                out("            " + re.sub(r" at \(.*\)$", "", body))
            state["mocap_bad"] = False
        return True
    if re.search(r"^(\[[\w.\-]+\])?\s+PROBLEM:", line):
        issue(line.strip())
        return True
    if re.search(r"\[WARN\]", line):
        state["mocap_bad"] = True
    return False


def pane():
    gazebo = env == "gazebo"
    titles = {"mocap": "MOCAP: UDP receiver",
              "camera": "CAMERA: %s + marker detector" % ("Gazebo" if gazebo else "camera driver"),
              "drones": "DRONES: %smagisros" % ("simulated firmware + " if gazebo else ""),
              "ekf_fusion": "EKF: position filter"}
    rules = {"mocap": mocap, "camera": camera, "drones": drones, "ekf_fusion": ekf_fusion}[step]
    sys.stdout.write("\x1b[H\x1b[2J")
    out("\033[1m%s\033[0m" % titles[step])
    out("\033[90mstart-up, then only changes, warnings and errors | full log: %s/%s.log\033[0m" % (logdir.replace(os.path.expanduser("~"), "~"), step))
    last = collections.deque(maxlen=12)
    stopped, trace = False, None
    for raw in iter(sys.stdin.buffer.readline, b""):
        log.write(raw)
        line = ANSI.sub("", raw.decode("utf-8", "replace")).replace("\r", "").rstrip()
        if not line:
            continue
        if not re.match(r"\s|docker --context", line):       # not the command that make echoes
            last.append(line)
        if "user interrupted with ctrl-c" in line or re.search(r"make(\[\d+\])?: \*\*\*.*(Error (130|137|143)|Interrupt)", line):
            if not stopped:
                say("stopping ...", YELLOW)
            stopped = True
        if stopped:
            continue
        if trace:                                # the lines of a Python traceback, up to the error itself
            if line.startswith(trace):
                rest = line[len(trace):]
                out("\033[31m  %s\033[0m" % rest)
                if not rest.startswith(" "):
                    trace = None
                continue
            trace = None
        if rules(line):
            continue
        if ISSUE.search(line) and not BENIGN.search(line):
            issue(line)
            if "Traceback (most recent" in line:
                trace = line[:line.index("Traceback")]
    if stopped:
        say("stopped   (arrow up + Enter runs it again)", YELLOW)
    else:
        say("THIS STEP ENDED UNEXPECTEDLY. Its last lines:", "1;31")
        for line in last:
            out(line)


checklist() if step == "checklist" else pane()
PYTHON

# ---------------------------------------------------------------- start, background half

orchestrate() { # logdir env checklist_pane step=pane...  [-- make settings...]
  local logdir=$1 env=$2 p_topics=$3
  shift 3
  local -a pairs=() settings=()
  while [ $# -gt 0 ] && [ "$1" != -- ]; do pairs+=("$1"); shift; done
  [ $# -gt 0 ] && shift
  settings=("$@")
  local make="make --no-print-directory" common="" arg pair step pane cmd width n=0 total=${#pairs[@]}
  for arg in "${settings[@]}"; do common+=" $(printf '%q' "$arg")"; done
  local filter="2>&1 | ./$(basename "$SELF") _filter"

  if [ -f "$logdir/analysis_run" ]; then     # the recording of this test starts first, so the start-up is in it too
    (cd "$REPO" && setsid $make _record_run ANALYSIS_RUN="$(cat "$logdir/analysis_run")" "${settings[@]}" </dev/null >"$logdir/bag.log" 2>&1 &)
  fi
  sleep 1
  width=$(tmux display-message -p -t "$p_topics" '#{pane_width}')
  type_in "$p_topics" "$make _monitor$common TTY=\"-t -e COLUMNS=$width\" $filter checklist '$logdir' $env"
  for pair in "${pairs[@]}"; do
    step=${pair%%=*}
    pane=${pair#*=}
    alive || exit 1
    n=$((n + 1))
    cmd="make $step$common"
    if [ "$env" = gazebo ]; then
      [ "$step" = camera ] && cmd+=" GUI=$GUI"
      [ "$step" = drones ] && [[ " $common" != *" ARGS="* ]] && cmd+=" ARGS=\"spacing:=$SPACING\""
    fi
    status yellow "step $n/$total: $step starting ..."
    type_in "$pane" "$cmd $filter $step '$logdir' $env"
    if ! (cd "$REPO" && $make _gate GATE_STEP="$step" GATE_TIMEOUT="$GATE_TIMEOUT" "${settings[@]}" </dev/null 2>&1) |
        while IFS= read -r line; do
          echo "$line" >>"$logdir/gate_$step.log"
          case $line in waiting*|"$step"*) status yellow "step $n/$total: $line" ;; esac
        done; then
      local why
      why="$(grep -E '^ *(FAILED|look at)' "$logdir/gate_$step.log" 2>/dev/null | tr '\n' ' ')"
      status red "STOPPED at '$step': ${why:-the topics did not come} | read that pane and $logdir/gate_$step.log | ./swarm_up.sh stop"
      exit 1
    fi
    if [ "$step" = camera ]; then   # the camera picture with the detected markers: its own window, minimise it and open it when wanted
      (cd "$REPO" && setsid $make view "${settings[@]}" </dev/null >"$logdir/view.log" 2>&1 &)
    fi
  done

  alive || exit 1
  if [ -f "$logdir/no_controller" ]; then
    status green "READY (ROS domain $ROS_DOMAIN_ID) | next: ./swarm_commands.sh (eval, record, report) | stop: ./swarm_up.sh stop"
  else
    status green "READY (ROS domain $ROS_DOMAIN_ID) | next: ./swarm_controller.sh, then ./swarm_commands.sh | stop: ./swarm_up.sh stop"
  fi
  echo "ready" >"$logdir/READY"
}

# ---------------------------------------------------------------- start, foreground half

attach() {
  if [ -n "${NO_ATTACH:-}" ] || [ ! -t 1 ]; then
    echo "session '$SESSION' is running; look at it with:  tmux attach -t $SESSION"
  elif [ -n "${TMUX:-}" ]; then
    exec tmux switch-client -t "=$SESSION"
  else
    exec tmux attach-session -t "=$SESSION"
  fi
}

start() { # use case, then drone count and make settings
  local profile=$1 arg count="${COUNT:-}"
  shift
  command -v tmux >/dev/null || die "tmux is not installed (sudo apt install tmux)"
  command -v docker >/dev/null || die "docker is not installed"
  [ -f "$PROFILES_DIR/$profile.yaml" ] || die "no such profile: $profile"
  [[ $ROS_DOMAIN_ID =~ ^[0-9]+$ ]] || die "ROS_DOMAIN_ID must be a number"
  [ -f "$REPO/install/setup.bash" ] || die "the workspace is not built: run  make build"
  local -a user=()
  local listed=""
  for arg in "$@"; do
    case $arg in
      [0-9]*|drone[0-9]*) listed+=",${arg//drone/}" ;;     # the drones of this experiment: 1,2,3  or  1 2 3  or  drone1,drone2
      COUNT=*) count=${arg#COUNT=} ;;
      ROS_DOMAIN_ID=*) export ROS_DOMAIN_ID=${arg#*=} ;;
      GUI=*) export GUI=${arg#*=} ;;
      SPACING=*) export SPACING=${arg#*=} ;;
      GATE_TIMEOUT=*) export GATE_TIMEOUT=${arg#*=} ;;
      SKIP_DOMAIN_CHECK=*) SKIP_DOMAIN_CHECK=${arg#*=} ;;
      RUN_NAME=*) RUN_NAME=${arg#*=} ;;                  # a name for this test: analysis/<case>/<time>_<name>
      BAG_IMAGES=*) export BAG_IMAGES=${arg#*=} ;;       # all | debug (default: no camera pictures in the recording)
      [A-Z]*=*) user+=("$arg") ;;
      *) die "do not understand '$arg' (the drones, e.g. 1,2,3, or NAME=value)" ;;
    esac
  done
  listed=${listed#,}
  local -a want=()
  if [ -n "$listed" ]; then
    [[ $listed =~ ^[0-9]+(,[0-9]+)*$ ]] || die "the drones must be numbers like 1,2,3 or drone1,drone2 (got '$listed')"
    IFS=, read -r -a want <<<"$listed"
    [ "${#want[@]}" -le 4 ] || die "at most 4 drones (got ${#want[@]}: $listed)"
    [ "$(printf '%s\n' "${want[@]}" | sort -u | wc -l)" -eq "${#want[@]}" ] || die "a drone is listed twice ($listed)"
    for k in "${want[@]}"; do [ "$k" -ge 1 ] && [ "$k" -le 4 ] || die "the drones are numbered 1 to 4 (got $k)"; done
  fi
  if alive; then
    echo "already started (./swarm_up.sh stop to restart)"
    attach
    return
  fi
  local c
  for c in $ALL_CONTAINERS; do
    running "$c" && die "container $c is already running: ./swarm_up.sh stop  (or make stop) first"
  done

  local env steps step has_controller=""
  env="$(profile_value "$profile" env)"
  steps=" $(profile_value "$profile" steps | tr -d '[]' | tr ',' ' ') "
  [[ $steps == *" controller "* ]] && has_controller=1
  local -a pipeline=() settings=("PROFILE=$profile" "ROS_DOMAIN_ID=$ROS_DOMAIN_ID")
  for step in mocap camera drones ekf_fusion; do
    [[ $steps == *" $step "* ]] && pipeline+=("$step")
  done
  [ ${#pipeline[@]} -gt 0 ] || die "the profile $profile has no step to start"
  if [ "$env" = gazebo ]; then
    if [ -n "$listed" ]; then     # the simulation and the controller number the drones 1..N: the list must be that sequence
      [ "$listed" = "$(seq -s, 1 "${#want[@]}")" ] || die "gazebo: the drones must be a sequence from 1 (1 or 1,2 or 1,2,3 or 1,2,3,4), got $listed"
      count=${#want[@]}
    fi
    count=${count:-2}
    [[ $count =~ ^[0-9]+$ ]] && [ "$count" -ge 1 ] && [ "$count" -le 4 ] || die "gazebo: 1 to 4 drones, got '$count'"
    settings+=("COUNT=$count")
  else
    [ -z "$count" ] || die "$profile uses real drones: list them (./swarm_up.sh $profile 1,3), COUNT is for Gazebo only"
    if [ -n "$listed" ]; then     # the listed drones use their own entries of drones.yaml (address, aruco id); the others are left alone
      python3 -I "$REPO/src/magis_bringup/scripts/drones.py" validate "$REPO/src/magis_bringup/config/drones.yaml" "$listed" || exit 1
      settings+=("IDS=$listed")
    fi
  fi
  settings+=("${user[@]}")

  local ids
  ids="$(make_value CTRL_IDS "${settings[@]}")"
  [ -n "$ids" ] || die "no drones: enable one in src/magis_bringup/config/drones.yaml, or give IDS= / FCU="
  if [[ " ${pipeline[*]} " == *" mocap "* ]]; then   # what can never become true is refused before anything starts
    local bad
    bad="$(python3 -I -c 'import sys; sys.path.insert(0, sys.argv[1]); import start_gates as g
p = g.load_profile(sys.argv[2], sys.argv[3]); env, steps, ctrl = g.pipeline_of(p)
print(g.problems(env, steps, g.parse_ids(sys.argv[4]), g.parse_bodies(sys.argv[5]), g.is_vision(p)))' \
      "$REPO/src/magis_bringup/scripts" "$REPO" "$profile" "$ids" "$(make_value BODIES "${settings[@]}")")"
    [ -z "$bad" ] || die "cannot start: $bad"
  fi
  local missing                                         # calibration files a profile cannot do without (needs_files)
  missing="$(python3 -I -c 'import sys; sys.path.insert(0, sys.argv[1]); import start_gates as g
print(g.missing_files(sys.argv[2], g.load_profile(sys.argv[2], sys.argv[3])))' "$REPO/src/magis_bringup/scripts" "$REPO" "$profile")"
  [ -z "$missing" ] || die "cannot start: $missing"

  check_domain_free
  (cd "$REPO" && make --no-print-directory use "$profile")
  clean_shared_memory
  local logdir="$HOME/.magis/logs/${profile}_$(date +%Y%m%d_%H%M%S)"
  # every test is recorded by itself: analysis/<case>/<time>[_<name>]/bag (all topics) + run.txt; ./analyze.sh <case> makes the graphs
  local case_dir run_dir
  case $profile in
    real-mocap) case_dir=real_mocap ;;
    real-camera) case_dir=real_camera ;;
    gazebo-camera) case_dir=gazebo_camera ;;
    real-mocap-camera) case_dir=real_mocap_camera ;;
    *) case_dir=vision_test ;;
  esac
  run_dir="$REPO/analysis/$case_dir/$(date +%Y%m%d_%H%M%S)${RUN_NAME:+_${RUN_NAME//[^A-Za-z0-9_.-]/_}}"
  mkdir -p "$run_dir"
  printf 'case=%s\ndrones=%s\ndomain=%s\nprofile=%s\nstarted=%s\ncameras_file=%s\n' "$case_dir" "$ids" "$ROS_DOMAIN_ID" "$profile" \
    "$(date -Is)" "$(profile_value "$profile" cameras_file)" >"$run_dir/run.txt"
  mkdir -p "$logdir"
  echo "$run_dir" >"$logdir/analysis_run"
  [ -n "$has_controller" ] || : >"$logdir/no_controller"

  # one pane per step plus the topic checklist, tiled in start order
  local cols lines p_last p_topics i
  local -a names=() panes=()
  for step in "${pipeline[@]}"; do names+=("make $step"); done
  names+=("topic checklist (live)")
  cols=$(tput cols 2>/dev/null || echo 220)
  lines=$(tput lines 2>/dev/null || echo 55)
  [ "$cols" -ge 120 ] || cols=220
  [ "$lines" -ge 30 ] || lines=55
  tmux new-session -d -s "$SESSION" -x "$cols" -y "$lines" -c "$REPO"
  tmux set-option -t "=$SESSION:" history-limit 50000
  p_last=$(tmux display-message -p -t "=$SESSION:" '#{pane_id}')
  panes=("$p_last")
  for ((i = 1; i < ${#names[@]}; i++)); do
    p_last=$(tmux split-window -t "$p_last" -c "$REPO" -P -F '#{pane_id}')
    panes+=("$p_last")
    tmux select-layout -t "=$SESSION:" tiled >/dev/null
  done

  tmux set-option -t "=$SESSION:" mouse on
  tmux set-option -t "=$SESSION:" status-left-length 250
  tmux set-option -t "=$SESSION:" status-right ""
  tmux set-option -w -t "=$SESSION:" window-status-format ""
  tmux set-option -w -t "=$SESSION:" window-status-current-format ""
  tmux set-option -w -t "=$SESSION:" pane-border-status top
  tmux set-option -w -t "=$SESSION:" pane-border-format ' #{@name} '
  for ((i = 0; i < ${#names[@]}; i++)); do
    tmux set-option -p -t "${panes[i]}" @name "${names[i]}"
  done
  local -a pairs=()
  for ((i = 0; i < ${#pipeline[@]}; i++)); do
    pairs+=("${pipeline[i]}=${panes[i]}")
    [ "$i" -gt 0 ] && type_in "${panes[i]}" "echo 'waiting: the steps start one by one'"
  done
  p_topics=${panes[${#pipeline[@]}]}
  status yellow "starting $profile: drones $ids, ROS domain $ROS_DOMAIN_ID, logs $logdir"

  setsid bash "$SELF" _orchestrate "$logdir" "$env" "$p_topics" "${pairs[@]}" -- "${settings[@]}" \
    </dev/null >"$logdir/orchestrator.log" 2>&1 &
  echo "$profile: drones $ids, ROS domain $ROS_DOMAIN_ID, logs in $logdir"
  echo "recording this test (all topics) into ${run_dir#$REPO/}/bag  ->  ./analyze.sh $case_dir"
  attach
}

use_case() { # word -> profile name, empty if the word is not a use case
  case $1 in
    gazebo | gazebo_camera | gazebo-camera) echo gazebo-camera ;;
    camera | real_camera | real-camera) echo real-camera ;;
    mocap | real_mocap | real-mocap) echo real-mocap ;;
    vision | vision_test | vision-test | real-vision-test) echo real-vision-test ;;
    mocap_camera | real_mocap_camera | real-mocap-camera) echo real-mocap-camera ;;
  esac
}

case "${1:-}" in
  stop) stop_all ;;
  _orchestrate) shift; orchestrate "$@" ;;
  _filter) shift; exec python3 -I -u -c "$FILTER_PY" "$@" ;;
  -h | --help | help) sed -n '2,20p' "$SELF" ;;
  *)
    profile="$(use_case "${1:-}")"
    if [ -n "$profile" ]; then
      shift
    else
      profile="$(cat "$REPO/.magis_profile" 2>/dev/null || true)"
      if [ -z "$profile" ]; then
        sed -n '2,20p' "$SELF"
        exit 1
      fi
    fi
    start "$profile" "$@" ;;
esac
