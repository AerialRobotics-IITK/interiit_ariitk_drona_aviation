#!/usr/bin/env bash
# Terminal 2 of the vision accuracy test: the live comparison EKF vs mocap, in numbers, one pane per drone (drones are never mixed).
# Run ./docker/scripts/swarm_up.sh vision_test 1,2 first and wait for the green READY bar.
#
#   ./docker/scripts/vision_compare.sh            every drone of the running vision test
#   ./docker/scripts/vision_compare.sh 2          only drone 2
#   ./docker/scripts/vision_compare.sh stop       close the panes (everything else keeps running)
#
# Each pane: position x y z, velocity x y z, orientation quaternion x y z w of the EKF (/ekf2/droneK/odom) and of the drone's own mocap body
# (/real/mocap/droneK/{pose,velocity}), and EKF - mocap. Latest values, no time alignment: for watching. Exact numbers, plots and reports:
# the commands of ./docker/scripts/swarm_commands.sh (eval, record, report).
# ROS domain: ROS_DOMAIN_ID if set, else the one of the running vision test. NO_ATTACH=1 creates the session only.
set -euo pipefail

SELF="$(readlink -f "$0")"
REPO="$(cd "$(dirname "$SELF")/../.." && pwd)"
SESSION="${GZ_CMP_SESSION:-visioncmp}"
NAME=magis-vcmp
IMAGE=magis-sim:foxy

die() { echo "vision_compare: $*" >&2; exit 1; }
running() { docker ps --format '{{.Names}}' | grep -qx "$1"; }

domain_of() { # container -> its ROS_DOMAIN_ID, empty if it is not running
  docker inspect "$1" --format '{{range .Config.Env}}{{println .}}{{end}}' 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p'
}

# a monitor container talks UDP only: shared-memory files left by killed programs cannot starve it (same as swarm_controller.sh)
UDP_ONLY='cat >/tmp/udp.xml <<X
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
<transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor></transport_descriptors>
<participant profile_name="udp_only" is_default_profile="true"><rtps><userTransports><transport_id>udp</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports></rtps></participant>
</profiles>
X
exec sleep infinity'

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

pane() { # drone
  while true; do
    if ensure_container; then
      clear
      docker exec -it "$NAME" /entrypoint.sh ros2 run localization_eval live_compare "$1" || true
    else
      echo "could not start the container $NAME (is docker running?)"
    fi
    echo
    read -r -p "this pane closed. Press Enter to reopen it " _ || exit 0
  done
}

attach() {
  if [ -n "${NO_ATTACH:-}" ] || [ ! -t 1 ]; then
    echo "session '$SESSION' is running; look at it with:  tmux attach -t $SESSION"
  elif [ -n "${TMUX:-}" ]; then
    exec tmux switch-client -t "=$SESSION"
  else
    exec tmux attach-session -t "=$SESSION"
  fi
}

start() { # drone list or empty
  command -v tmux >/dev/null || die "tmux is not installed (sudo apt install tmux)"
  docker image inspect "$IMAGE" >/dev/null 2>&1 || die "image $IMAGE missing: run  make docker"
  local profile
  profile="$(cat "$REPO/.magis_profile" 2>/dev/null || true)"
  [ "$profile" = real-vision-test ] || die "the use case is '${profile:-none}', not the vision test: start ./docker/scripts/swarm_up.sh vision_test 1,2 first"
  running magis-ekf-fusion || die "the vision test is not running (no magis-ekf-fusion container): start ./docker/scripts/swarm_up.sh vision_test 1,2 and wait for READY"
  local sim have
  sim="$(domain_of magis-ekf-fusion)"
  DOMAIN="${ROS_DOMAIN_ID:-$sim}"
  if [ "$DOMAIN" != "$sim" ]; then
    echo "WARNING: the vision test runs on ROS domain $sim but ROS_DOMAIN_ID=$DOMAIN is set: the numbers will stay empty" >&2
    sleep 3
  fi
  have="$(docker inspect magis-ekf-fusion --format '{{join .Config.Cmd " "}}' | grep -oE 'drones:=[0-9,]+' | head -1 | sed 's/.*:=//')"
  [ -n "$have" ] || die "cannot tell which drones the vision test runs"
  local want="${1:-$have}"
  [[ $want =~ ^[0-9]+(,[0-9]+)*$ ]] || die "the drones: a list like 1,2 (got '$want')"
  IFS=, read -r -a ID <<<"$want"
  local k
  for k in "${ID[@]}"; do
    [[ ,$have, == *,$k,* ]] || die "drone $k is not part of the running vision test (running: $have)"
  done
  if tmux has-session -t "=$SESSION" 2>/dev/null; then
    echo "already open (./docker/scripts/vision_compare.sh stop to restart)"
    attach
    return
  fi
  ensure_container || die "could not start the container $NAME"

  local cols lines p last first=1
  cols=$(tput cols 2>/dev/null || echo 200)
  lines=$(tput lines 2>/dev/null || echo 50)
  [ "$cols" -ge 100 ] || cols=200
  [ "$lines" -ge 30 ] || lines=50
  for k in "${ID[@]}"; do
    local cmd="DOMAIN=$DOMAIN bash '$SELF' --pane $k"
    if [ "$first" = 1 ]; then
      tmux new-session -d -s "$SESSION" -x "$cols" -y "$lines" -c "$REPO" "$cmd"
      p=$(tmux display-message -p -t "=$SESSION:" '#{pane_id}')
      first=0
    else
      p=$(tmux split-window -t "$last" -c "$REPO" -P -F '#{pane_id}' "$cmd")
      tmux select-layout -t "=$SESSION:" tiled >/dev/null
    fi
    tmux set-option -p -t "$p" @name "drone $k: EKF vs mocap"
    last=$p
  done
  tmux set-option -t "=$SESSION:" mouse on
  tmux set-option -t "=$SESSION:" status-style "bg=magenta,fg=black"
  tmux set-option -t "=$SESSION:" status-left-length 200
  tmux set-option -t "=$SESSION:" status-left " vision test: drones $want, ROS domain $DOMAIN | numbers: EKF, mocap, EKF - mocap | leave: Ctrl-b d | close: ./docker/scripts/vision_compare.sh stop "
  tmux set-option -t "=$SESSION:" status-right ""
  tmux set-option -w -t "=$SESSION:" window-status-format ""
  tmux set-option -w -t "=$SESSION:" window-status-current-format ""
  tmux set-option -w -t "=$SESSION:" pane-border-status top
  tmux set-option -w -t "=$SESSION:" pane-border-format ' #{@name} '
  attach
}

case "${1:-}" in
  --pane) DOMAIN="${DOMAIN:-${ROS_DOMAIN_ID:-21}}"; pane "$2" ;;
  stop)
    tmux kill-session -t "=$SESSION" 2>/dev/null || true
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    echo "comparison panes closed" ;;
  -h | --help | help) sed -n '2,13p' "$SELF" ;;
  *) start "${1:-}" ;;
esac
