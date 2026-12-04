#!/usr/bin/env bash
# The commands of the running use case in one tmux session: one pane per command, the command already typed.
# Click a pane (or Ctrl-b + arrows), type only its values, press Enter. The prompt comes back for the next time.
#
#   ./docker/scripts/swarm_commands.sh          open (after ./docker/scripts/swarm_up.sh, and ./docker/scripts/swarm_controller.sh for the flying use cases)
#   ./docker/scripts/swarm_commands.sh stop     close the command panes (everything else keeps running)
#
# Flying use cases: ARM TAKEOFF FORMATION WAVE LAND STOP GOTO STATUS KILL. Enter sends at once, also to real drones.
# real-vision-test: make eval / record / runs / report / replay / mocap_extrinsics.
# ROS domain: ROS_DOMAIN_ID if set, else the one of the running use case, else 21. NO_ATTACH=1 creates the session only.
set -euo pipefail

SELF="$(readlink -f "$0")"
REPO="$(cd "$(dirname "$SELF")/../.." && pwd)"
SESSION="${GZ_CMD_SESSION:-swarmcmd}"
NAME=magis-cmd
IMAGE=magis-sim:foxy
# pane order, left to right and top to bottom
COMMANDS="ARM TAKEOFF FORMATION WAVE LAND STOP GOTO STATUS KILL"
VISION_COMMANDS="eval record runs report replay mocap_extrinsics"

die() { printf '\033[1;91mswarm_commands: %s\033[0m\n' "$*" >&2; exit 1; }

domain_of() { # container -> its ROS_DOMAIN_ID, empty if it is not running
  docker inspect "$1" --format '{{range .Config.Env}}{{println .}}{{end}}' 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p'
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

# the container the panes run in: knows this workspace and sits on the right ROS domain
ensure_container() {
  local have
  have="$(domain_of "$NAME" || true)"
  [ "$have" = "$DOMAIN" ] && return 0
  [ -n "$have" ] && docker rm -f "$NAME" >/dev/null 2>&1
  docker run -d --rm --init --name "$NAME" --network host --ipc host --user "$(id -u):$(id -g)" \
    -e HOME=/home/magis -e ROS_DOMAIN_ID="$DOMAIN" -e MAGIS_WS="$REPO" -v "$REPO:$REPO:ro" -w "$REPO" \
    -e FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/udp.xml "$IMAGE" bash -c "$UDP_ONLY" >/dev/null 2>&1 || true
  sleep 1
  [ "$(domain_of "$NAME" || true)" = "$DOMAIN" ]
}

# ---------------------------------------------------------------- the program of one pane (runs in the container)

read -r -d '' PANE_PY <<'PYTHON' || true
import collections, os, re, readline, signal, sys, threading, time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.msg import Log
from std_msgs.msg import String

# word: (values, hint, values required)
SPECS = {
    "ARM": ("", "press Enter", False),
    "TAKEOFF": ("[height m]", "Enter = default height, or e.g. 1.0", False),
    "FORMATION": ("<n> <circle [radius m]|line [gap m] [angle deg]>", "e.g. 3 line, 3 line 0.6 (gap between neighbours, centre to centre, metres), 3 line 0.6 45 (line at 45 deg from +x, counter-clockwise; gap 0 = default), 3 circle, or 3 circle 0.4 (ring radius in metres)", True),
    "WAVE": ("[k [v]|spin|bob|circle]", "Enter = formation wave; spin [v] [laps] = circle formation only turns, no up and down (v 1 = 12 s per lap); circular: k = shape (k N/2 bobs per lap), v = speed (1 = fastest the drones follow; 1.3 faster, 0.7 slower), e.g. 3 1.2. Line: k = shape (phase step between neighbours k times; 2 = two crests along the line), v = speed (period / v; refused above max_speed), e.g. 2 1.5. One drone alone: bob [height m] [s/cycle] [cycles]  or  circle [radius m] [s/lap] [laps]", False),
    "LAND": ("", "press Enter", False),
    "STOP": ("", "Enter: stop the move", False),
    "GOTO": ("<drone> <x> <y> <z>  or  <drone a> <drone b>", "e.g. 1 0.3 0.0 1.0", True),
    "STATUS": ("", "press Enter", False),
    "KILL": ("[drone]", "Enter = ALL, or e.g. 2. Motors cut, drone falls", False),
}
word = sys.argv[1]
values, hint, required = SPECS[word]
domain = os.environ.get("ROS_DOMAIN_ID", "0")
colour = "1;91" if word == "KILL" else "32"


def paint(code, text):
    return "\033[%sm%s\033[0m" % (code, text)


rclpy.init()
node = rclpy.create_node("operator_%s" % word.lower())
publisher = node.create_publisher(String, "/swarm/command", 10)
replies = collections.deque(maxlen=200)       # the controller's latest log lines
node.create_subscription(Log, "/rosout", lambda m: replies.append(m.msg) if m.name == "swarm_control_node" else None, 200)
executor = SingleThreadedExecutor()
executor.add_node(node)
signal.signal(signal.SIGINT, signal.default_int_handler)
# reads the log all the time, also while the prompt waits for you: a pane left idle must not fall behind
threading.Thread(target=executor.spin, daemon=True).start()


def controller_seen(seconds):
    end = time.time() + seconds
    while "swarm_control_node" not in node.get_node_names():
        if time.time() > end:
            return False
        time.sleep(0.1)
    return True


def send(command):
    up = controller_seen(2.0)
    if not up and word != "KILL":
        print(paint("1;91", "not sent: no controller (domain %s)" % domain))
        return
    replies.clear()
    publisher.publish(String(data=command))
    print("sent: " + command)
    if not up:
        print(paint("93", "no controller seen, may be lost"))
    time.sleep(1.5)
    if word == "STATUS":
        wanted = r"^\[STATUS\]|^\s+drone\d+\s"
    else:
        wanted = r"^(WARN|ERROR)|refused|usage|^queued|^\[FSM\] [A-Z_]+ ->|^\[STOP\]|^\[GOTO\]|^\[WAVE\]"
    shown = [line for line in list(replies) if re.search(wanted, line)]
    for line in shown[:8]:
        print(paint("1;91" if re.search(r"^ERROR|refused|usage", line) else "93" if line.startswith("WARN") else "36", "  " + re.sub(r"^(WARN|ERROR) ", "", line)))
    if not shown:
        print(paint("90", "  no reply"))


print(paint("1;" + colour, "%s %s" % (word, values)))
print(paint("90", "%s   [ROS domain %s]" % (hint, domain)))
prompt = "\001\033[1;%sm\002%s \001\033[0m\002" % (colour, word)
while True:
    try:
        text = input(prompt).strip()
    except KeyboardInterrupt:
        print()
        continue
    except EOFError:
        break
    # tolerate re-typing the pane's own word (a common habit: "TAKEOFF 0.5" instead of just "0.5" in a pane
    # already labelled TAKEOFF) by dropping one leading copy before building the command, instead of sending
    # it twice (which TAKEOFF silently misreads as "no height" -> default altitude, and every other command
    # refuses outright with a usage error)
    first, _, rest = text.partition(" ")
    if first.upper() == word:
        text = rest.strip()
    if required and not text:
        print(paint("93", "needs: %s" % values))
        continue
    send((word + " " + text).strip())
os._exit(0)
PYTHON

pane() { # command word
  while true; do
    if ensure_container; then
      clear
      docker exec -it "$NAME" /entrypoint.sh python3 -u -c "$PANE_PY" "$1" || true
    else
      echo "cannot start container $NAME (docker running?)"
    fi
    echo
    read -r -p "pane closed, Enter reopens " _ || exit 0
  done
}

# ---------------------------------------------------------------- one pane of the accuracy test: a make command, on this computer

# the drones of the running accuracy test
running_ids() {
  docker inspect magis-ekf-fusion --format '{{join .Config.Cmd " "}}' 2>/dev/null |
    grep -oE 'drones:=[0-9,]+' | head -1 | sed 's/.*:=//' || true
}

vision_pane() { # make target
  local target=$1 key="" hint ids line
  local -a words=() args=()
  local words_text state
  case $target in
    eval) key=NAME hint="run name e.g. static_01 [PLOT=false]; Ctrl-C ends" ;;
    record) key=NAME hint="run name: records the inputs; Ctrl-C ends" ;;
    runs) hint="press Enter: list the runs" ;;
    report) key=RUN hint="latest, a number of 'runs', or a name  [SEGMENT=12:40]" ;;
    replay) key=RUN hint="a recorded run  [SET=\"key=value\"] [RATE=1.0]" ;;
    mocap_extrinsics) key=RUN hint="the calibration run, e.g. calib_..." ;;
  esac
  trap : INT                              # Ctrl-C ends the make command, not this pane
  clear
  printf '\033[1;32mmake %s\033[0m\n\033[90m%s   [ROS domain %s]\033[0m\n' "$target ${key:+$key=}" "$hint" "$DOMAIN"
  while true; do
    line="" state=0
    IFS= read -e -r -p "make $target ${key:+$key=}" line || state=$?
    if [ "$state" -gt 128 ]; then echo; continue; elif [ "$state" -ne 0 ]; then break; fi
    [ -n "$line" ] && history -s "$line"
    # split like a shell would (SET="a=1 b=2" stays one word); nothing typed is ever executed
    if ! words_text="$(python3 -I -c 'import shlex, sys; print("\n".join(shlex.split(sys.argv[1])))' "$line" 2>/dev/null)"; then
      echo "cannot read the line (unmatched quote?)"
      continue
    fi
    words=()
    [ -z "$words_text" ] || mapfile -t words <<<"$words_text"
    args=()
    if [ -n "$key" ] && [ ${#words[@]} -gt 0 ] && [[ ${words[0]} != *=* ]]; then
      args=("$key=${words[0]}")
      words=("${words[@]:1}")
    fi
    if [[ $key == RUN ]] && [ ${#args[@]} -eq 0 ]; then
      echo "a run is needed: $hint"
      continue
    fi
    ids="$(running_ids)"
    (cd "$REPO" && make --no-print-directory "$target" "${args[@]}" "${words[@]}" ${ids:+IDS="$ids"} \
      PROFILE="$PROFILE" ROS_DOMAIN_ID="$DOMAIN") || echo "(make $target failed or stopped)"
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

start() {
  command -v tmux >/dev/null || die "tmux is not installed (sudo apt install tmux)"
  [ -f "$REPO/install/setup.bash" ] || die "not built: make build"
  docker image inspect "$IMAGE" >/dev/null 2>&1 || die "no image $IMAGE: make docker"
  PROFILE="$(cat "$REPO/.magis_profile" 2>/dev/null || true)"
  local mode=flight list=$COMMANDS flag=--pane
  [ "$PROFILE" = real-vision-test ] && mode=vision list=$VISION_COMMANDS flag=--vision

  if tmux has-session -t "=$SESSION" 2>/dev/null; then
    if [ "$(tmux show-options -v -t "=$SESSION:" @domain)" = "$DOMAIN" ] &&
       [ "$(tmux show-options -v -t "=$SESSION:" @mode)" = "$mode" ] && { [ $mode = vision ] || ensure_container; }; then
      attach
      return
    fi
    tmux kill-session -t "=$SESSION"
  fi
  [ $mode = vision ] || ensure_container || die "cannot start container $NAME"

  local word last="" id command
  for word in $list; do
    command="DOMAIN=$DOMAIN PROFILE=${PROFILE:-none} bash '$SELF' $flag $word"
    if [ -z "$last" ]; then
      tmux new-session -d -s "$SESSION" -x 200 -y 50 -c "$REPO" "$command"
      id=$(tmux display-message -p -t "=$SESSION:" '#{pane_id}')
    else
      id=$(tmux split-window -t "$last" -c "$REPO" -P -F '#{pane_id}' "$command")
    fi
    tmux set-option -p -t "$id" @name "$word"
    tmux select-layout -t "=$SESSION:" tiled >/dev/null
    last=$id
  done
  tmux set-option -t "=$SESSION:" @domain "$DOMAIN"
  tmux set-option -t "=$SESSION:" @mode "$mode"
  tmux set-option -t "=$SESSION:" mouse on
  tmux set-option -t "=$SESSION:" status-style "bg=cyan,fg=black"
  tmux set-option -t "=$SESSION:" status-left-length 200
  tmux set-option -t "=$SESSION:" status-left \
    " ${PROFILE:-no use case} | domain $DOMAIN | click a command, type values, Enter | Ctrl-b d leaves | ./docker/scripts/swarm_commands.sh stop closes "
  tmux set-option -t "=$SESSION:" status-right ""
  tmux set-option -w -t "=$SESSION:" window-status-format ""
  tmux set-option -w -t "=$SESSION:" window-status-current-format ""
  tmux set-option -w -t "=$SESSION:" pane-border-status top
  tmux set-option -w -t "=$SESSION:" pane-border-format '#{?#{==:#{@name},KILL},#[fg=red bold],} #{@name} #[default]'
  tmux select-pane -t "$(tmux list-panes -t "=$SESSION:" -F '#{pane_id}' | head -1)"
  attach
}

case "${1:-}" in
  --pane) DOMAIN="${DOMAIN:-${ROS_DOMAIN_ID:-21}}"; pane "$2" ;;
  --vision) DOMAIN="${DOMAIN:-${ROS_DOMAIN_ID:-21}}"; vision_pane "$2" ;;
  stop)
    tmux kill-session -t "=$SESSION" 2>/dev/null || true
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    echo "command panes closed" ;;
  "")
    live=""
    for c in magis-controller magis-ekf-fusion magis-real magis-mocap; do
      live="$(domain_of "$c" || true)"
      [ -z "$live" ] || break
    done
    DOMAIN="${ROS_DOMAIN_ID:-${live:-21}}"
    if [ -n "$live" ] && [ "$live" != "$DOMAIN" ]; then
      printf '\033[93mdomain mismatch: drones on %s, you set %s\033[0m\n' "$live" "$DOMAIN" >&2
      sleep 3
    fi
    start ;;
  *) sed -n '2,11p' "$SELF"; exit 1 ;;
esac
