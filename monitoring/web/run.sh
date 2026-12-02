#!/usr/bin/env bash
# Drona Aviation console, version 4: one tmux session with the console and the swarm scripts of the drone repo, and a
# web page that starts the swarm and flies it. Run either this or an older version, not both: they use the same ports.
#
#   ./run.sh build    build the rosbridge image (once, needs internet)
#   ./run.sh          open the tmux session: console (links, log) | swarm_up.sh
#                                            swarm_commands.sh     | swarm_controller.sh (the largest pane)
#                     then choose the use case and the drones on the web page and press Start. Run again to come back.
#   ./run.sh stop     stop everything: the swarm (./docker/scripts/swarm_up.sh stop), the console and the tmux session
#   ./run.sh gazebo_camera | real_camera | real_mocap | vision_test [drones]      no tmux: only rosbridge and the web
#                     server in this terminal, for a swarm you start by hand (./run.sh console = the saved use case)
#   ./run.sh stop console    stop only rosbridge and the camera relay
#   ./run.sh demo     web server only; open the printed ?demo=1 address
#   ./run.sh test     run the tests
#
#   ROS_DOMAIN_ID=37 ./run.sh                  another ROS domain (default: the running one, else 21)
#   CAMERA_WIDTH=960 CAMERA_FPS=5              size and rate of the simulated camera on the page
#   DRONE_REPO=/path/to/repo WEB_PORT=8000 ROSBRIDGE_PORT=9090
#   NO_ATTACH=1 ./run.sh                       create the tmux session without attaching to it
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
# this console lives in <drone repository>/monitoring/web; DRONE_REPO= overrides it
DRONE_REPO="${DRONE_REPO:-$(cd "$HERE/../.." && pwd)}"
WEB_PORT="${WEB_PORT:-8000}"
ROSBRIDGE_PORT="${ROSBRIDGE_PORT:-9090}"
CAMERA_WIDTH="${CAMERA_WIDTH:-960}"
CAMERA_FPS="${CAMERA_FPS:-5}"
IMAGE=drona-web4:foxy # version 4 has its own bridge image (docker/Dockerfile)
NAME=drona-web2-bridge
RELAY=drona-web2-camera
TOPICS=drona-web2-topics # the topic checklist of the start screen (tools/topic_board.py)
SESSION="${DRONA_SESSION:-drona}"
RUN_DIR="${DRONA_RUN:-$HOME/.cache/drona-console}"

addresses() {
  ip -4 -o addr show scope global 2>/dev/null | awk '$2 !~ /^(docker|br-|veth)/ {split($4, a, "/"); print a[1]}'
}

# which use case, drones and ROS domain (tools/sync_setup.py), and the controller's limits
sync_page() { # [use case] [drones]
  local out
  out="$(python3 "$HERE/tools/sync_setup.py" "$DRONE_REPO" "$@")"
  echo "${out%$'\n'domain=*}"
  ROS_DOMAIN_ID="${out##*domain=}"
  python3 "$HERE/tools/sync_limits.py" "$DRONE_REPO"
}

setup_value() { # a key of web/js/setup.js, such as camera.image; empty if there is none
  python3 "$HERE/tools/sync_setup.py" --get "$1"
}

serve() {
  echo "Open on this laptop:   http://localhost:$WEB_PORT/$1"
  for ip in $(addresses); do echo "Open on the viewer PC: http://$ip:$WEB_PORT/$1"; done
  python3 "$HERE/tools/serve.py" "$WEB_PORT" "$HERE/web" "$DRONE_REPO"
}

# a clean stop lets ROS remove what it shared; docker forces it only if it does not exit
stop_containers() {
  local name stopped=1
  for name in "$RELAY" "$NAME" "$TOPICS"; do
    docker stop -t 8 "$name" >/dev/null 2>&1 && stopped=0
  done
  return $stopped
}

# a ROS container of the console: ros_container <name> <docker options...> -- <command...>
ros_container() {
  local name=$1 options=()
  shift
  while [ "$1" != -- ]; do options+=("$1"); shift; done
  shift
  docker rm -f "$name" >/dev/null 2>&1 || true
  docker run -d --rm --init --stop-signal SIGINT --name "$name" --network host --ipc host \
    --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_DOMAIN_ID="$ROS_DOMAIN_ID" -e MAGIS_WS="$DRONE_REPO" \
    -v "$DRONE_REPO:$DRONE_REPO:ro" -v "$HERE/tools:/drona-web-tools:ro" ${options[@]+"${options[@]}"} "$IMAGE" "$@" >/dev/null
}

bridge() {
  docker image inspect "$IMAGE" >/dev/null 2>&1 || { echo "Run ./run.sh build first." >&2; exit 1; }
  [ -f "$DRONE_REPO/install/setup.bash" ] || { echo "$DRONE_REPO is not built (run 'make build' there)." >&2; exit 1; }
  # unregister_timeout 0: a reloaded page must not find the publisher of the page before it (see web/js/ros.js)
  ros_container "$NAME" -- ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:="$ROSBRIDGE_PORT" unregister_timeout:=0.0
  echo "rosbridge: port $ROSBRIDGE_PORT, ROS_DOMAIN_ID=$ROS_DOMAIN_ID (logs: docker logs -f $NAME)"
}

# Simulated camera only. This container keeps the normal Fast DDS transports: full size raw pictures need shared memory.
relay() {
  local from
  docker rm -f "$RELAY" >/dev/null 2>&1 || true
  from="$(setup_value camera.relayFrom)"
  [ -n "$from" ] || return 0
  ros_container "$RELAY" -- env -u FASTRTPS_DEFAULT_PROFILES_FILE \
    python3 /drona-web-tools/camera_relay.py "$from" "$(setup_value camera.image)" "$CAMERA_WIDTH" "$CAMERA_FPS"
  echo "simulated camera: $from as $CAMERA_WIDTH px JPEG, $CAMERA_FPS fps (logs: docker logs -f $RELAY)"
}

die() { echo "run.sh: $*" >&2; exit 1; }
has_session() { tmux has-session -t "=$1" 2>/dev/null; }
port_free() {
  [ -z "$(ss -ltnH "sport = :$WEB_PORT" 2>/dev/null)" ] ||
    die "port $WEB_PORT is in use: is a console (this or an older version) already running? Stop it with Ctrl-C there, or set WEB_PORT."
}

# only rosbridge and the web server, in this terminal (the swarm is started by hand)
console_only() {
  port_free # a second copy would replace the containers of the running one
  sync_page "$@"
  trap 'stop_containers || true' EXIT
  bridge
  relay
  if [ "$ROSBRIDGE_PORT" = 9090 ]; then serve ""; else serve "?ros=ws://$(addresses | head -1):$ROSBRIDGE_PORT"; fi
}

# ---------------------------------------------------------------- the tmux session

# the program of the console pane; Ctrl-C stops the web server and rosbridge, the swarm keeps running
console_pane() {
  trap ':' INT
  trap 'stop_containers || true' EXIT
  while true; do
    DRONA_IMAGE="$IMAGE" python3 "$HERE/tools/serve.py" --console "$WEB_PORT" "$HERE/web" "$DRONE_REPO" || true
    stop_containers || true
    echo "The console is stopped (the swarm, if any, keeps running; ./run.sh stop stops everything)."
    read -r -p "Enter starts the console again " _ || break
  done
}

start_console_pane() {
  local pane
  pane="$(tmux list-panes -s -t "=$SESSION:" -F '#{@role} #{pane_id}' | awk '$1 == "console" {print $2}')"
  [ -n "$pane" ] || die "the tmux session '$SESSION' has no console pane: ./run.sh stop, then ./run.sh"
  tmux respawn-pane -k -t "$pane" "bash $(printf '%q' "$HERE/run.sh") _console"
}

attach() {
  if [ -n "${NO_ATTACH:-}" ] || [ ! -t 1 ]; then
    echo "session '$SESSION' running: tmux attach -t $SESSION      page: http://localhost:$WEB_PORT"
  elif [ -n "${TMUX:-}" ]; then
    exec tmux switch-client -t "=$SESSION"
  else
    exec tmux attach-session -t "=$SESSION"
  fi
}

open_session() {
  command -v tmux >/dev/null || die "tmux is not installed (sudo apt install tmux)"
  command -v docker >/dev/null || die "docker is not installed"
  docker image inspect "$IMAGE" >/dev/null 2>&1 || die "run ./run.sh build first"
  [ -x "$DRONE_REPO/docker/scripts/swarm_up.sh" ] || die "no docker/scripts/swarm_up.sh in $DRONE_REPO (set DRONE_REPO)"
  [ -f "$DRONE_REPO/install/setup.bash" ] || die "$DRONE_REPO is not built (run 'make build' there)"

  if has_session "$SESSION"; then
    # the web server is gone (its pane was closed or it stopped): start it again; the other panes are left alone
    [ -n "$(ss -ltnH "sport = :$WEB_PORT" 2>/dev/null)" ] || start_console_pane
    attach
    return
  fi
  port_free
  mkdir -p "$RUN_DIR"
  rm -f "$RUN_DIR"/*.exit

  local cols lines last role name var
  cols=$(tput cols 2>/dev/null || echo 220)
  lines=$(tput lines 2>/dev/null || echo 55)
  [ "$cols" -ge 120 ] || cols=220
  [ "$lines" -ge 30 ] || lines=55
  tmux new-session -d -s "$SESSION" -x "$cols" -y "$lines" -c "$DRONE_REPO" "sleep 600"
  # what the panes need to know (a running tmux server does not have this shell's settings)
  for var in DRONE_REPO WEB_PORT ROSBRIDGE_PORT CAMERA_WIDTH CAMERA_FPS; do
    tmux set-environment -t "=$SESSION" "$var" "${!var}"
  done
  tmux set-environment -t "=$SESSION" DRONA_RUN "$RUN_DIR"
  tmux set-environment -t "=$SESSION" DRONA_SESSION "$SESSION"
  for var in ROS_DOMAIN_ID GZ_SESSION GZ_CTL_SESSION GZ_CMD_SESSION GZ_CMP_SESSION GATE_TIMEOUT SKIP_DOMAIN_CHECK SPACING MODE TOF MARKER_CM; do
    if [ -n "${!var:-}" ]; then tmux set-environment -t "=$SESSION" "$var" "${!var}"; fi
  done
  tmux set-option -w -t "=$SESSION:" remain-on-exit on
  tmux set-option -t "=$SESSION:" history-limit 50000
  last=$(tmux display-message -p -t "=$SESSION:" '#{pane_id}')
  # tiled: the first two panes are the top row, the last two the bottom row
  for role in console up commands controller; do
    [ $role = console ] || last=$(tmux split-window -t "$last" -c "$DRONE_REPO" -P -F '#{pane_id}' "sleep 600")
    case $role in
      console) name="run.sh: console" ;;
      up) name="swarm_up.sh" ;;
      controller) name="swarm_controller.sh" ;;
      commands) name="swarm_commands.sh" ;;
    esac
    tmux set-option -p -t "$last" @role "$role"
    tmux set-option -p -t "$last" @name "$name"
    tmux select-layout -t "=$SESSION:" tiled >/dev/null
    [ $role = console ] ||
      tmux respawn-pane -k -t "$last" "bash $(printf '%q' "$HERE/tools/panes.sh") wait $(printf '%q' "$name")"
  done
  # the controller screen (a status, its output and one column per drone) needs the most room: bottom right
  pane_of() { tmux list-panes -s -t "=$SESSION:" -F '#{@role} #{pane_id}' | awk -v r="$1" '$1 == r {print $2}'; }
  tmux resize-pane -t "$(pane_of console)" -y 38%
  tmux resize-pane -t "$(pane_of console)" -x 40%
  tmux resize-pane -t "$(pane_of commands)" -x 36%
  tmux set-option -t "=$SESSION:" mouse on
  tmux set-option -t "=$SESSION:" status-style "bg=green,fg=black"
  tmux set-option -t "=$SESSION:" status-left-length 200
  tmux set-option -t "=$SESSION:" status-left " drona console | http://localhost:$WEB_PORT | Ctrl-b z zoom, Ctrl-b d leave | ./run.sh stop "
  tmux set-option -t "=$SESSION:" status-right ""
  tmux set-option -w -t "=$SESSION:" window-status-format ""
  tmux set-option -w -t "=$SESSION:" window-status-current-format ""
  tmux set-option -w -t "=$SESSION:" pane-border-status top
  tmux set-option -w -t "=$SESSION:" pane-border-format ' #{@name} '
  tmux select-pane -t "$(tmux list-panes -t "=$SESSION:" -F '#{pane_id}' | head -1)"
  start_console_pane
  attach
}

swarm_running() {
  has_session "${GZ_SESSION:-swarm}" ||
    docker ps --format '{{.Names}}' | grep -qxE 'magis-(gazebo|camera|drones-sim|real|mocap|ekf-fusion|controller)'
}

stop_everything() {
  # the swarm first: for real drones its script asks, and a "no" leaves everything as it is
  if swarm_running; then
    "$DRONE_REPO/docker/scripts/swarm_up.sh" stop || die "the swarm was not stopped: nothing else was touched"
  fi
  stop_containers || true
  echo "console stopped"
  if has_session "$SESSION"; then tmux kill-session -t "=$SESSION"; fi # last: this may run inside it
}

case "${1:-}" in
  "") open_session ;;
  build)
    base=magis-sim:foxy
    ! docker image inspect drona-web:foxy >/dev/null 2>&1 || base=drona-web:foxy
    docker build --build-arg BASE="$base" -t "$IMAGE" "$HERE/docker" ;;
  demo) serve "?demo=1" ;;
  stop)
    if [ "${2:-}" = console ]; then
      stop_containers && echo "stopped" || echo "not running"
    else
      stop_everything
    fi ;;
  test)
    node --test "$HERE"/tests/*.test.js
    python3 -B -m unittest discover -s "$HERE/tests" -p 'test_*.py' ;;
  _console) console_pane ;;
  _connect) # used by tools/launcher.py: set the page up for the use case, then rosbridge and the camera relay
    shift
    sync_page "$@"
    bridge
    relay ;;
  console) shift; console_only "$@" ;;
  gazebo* | camera | mocap* | real[_-]* | vision* | [0-9]* | drone[0-9]*) console_only "$@" ;;
  *) sed -n '2,19p' "$0"; exit 1 ;;
esac
