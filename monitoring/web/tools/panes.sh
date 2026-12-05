#!/usr/bin/env bash
# What runs in the three script panes of the console's tmux session. tools/launcher.py (re)starts a pane with
#   panes.sh wait <title>                        nothing runs yet
#   panes.sh up <use case> <drones> <gui|->      ./docker/scripts/swarm_up.sh, then its own screen
#   panes.sh attach                              the screen of a swarm that already runs
#   panes.sh stop                                ./docker/scripts/swarm_up.sh stop (for real drones it asks here)
#   panes.sh controller | compare | commands     ./docker/scripts/swarm_controller.sh | ./docker/scripts/vision_compare.sh | ./docker/scripts/swarm_commands.sh
# The scripts of the drone repository open tmux sessions of their own; they are created without attaching (NO_ATTACH)
# and shown inside the pane. Ctrl-b z makes a pane fill the terminal.
# The exit code of a script is left in $DRONA_RUN/<up|stop|controller|commands>.exit for the launcher.
set -uo pipefail

: "${DRONA_RUN:?}" "${DRONE_REPO:?}"
UP="${GZ_SESSION:-swarm}"
CTL="${GZ_CTL_SESSION:-swarmctl}"
CMD="${GZ_CMD_SESSION:-swarmcmd}"
CMP="${GZ_CMP_SESSION:-visioncmp}"

# Ctrl-C ends the script that runs here, not the pane (children get the default signal back)
trap ':' INT

idle() {
  printf '\n\033[90m%s\033[0m\n' "$1"
  while true; do sleep 3600; done
}

has() { tmux has-session -t "=$1" 2>/dev/null; }

# a script's own tmux session inside this pane, for as long as it exists
show() {
  local socket=${TMUX%%,*}
  while has "$1"; do
    env -u TMUX tmux -S "$socket" attach-session -t "=$1" || break
    sleep 1
  done
}

run() { # name, script of the drone repository and its arguments
  local name=$1 code
  shift
  printf '\033[1;32m$ %s\033[0m\n' "$*"
  (cd "$DRONE_REPO" && "$@")
  code=$?
  echo "$code" >"$DRONA_RUN/$name.exit"
  return "$code"
}

role=${1:-wait}
[ $# -eq 0 ] || shift
case $role in
  wait)
    clear
    printf '\033[1;32m%s\033[0m\n' "${1:-}"
    idle "Waiting. Start the swarm on the web page: http://localhost:${WEB_PORT:-8000}" ;;
  up)
    clear
    args=(./docker/scripts/swarm_up.sh "$1" "$2")
    [ "$3" = - ] || args+=("GUI=$3")
    export NO_ATTACH=1
    export IMAGE_VIEW=0   # no rqt_image_view window: the web page shows the camera
    run up "${args[@]}" || idle "swarm_up.sh stopped with an error (see above)."
    show "$UP"
    idle "The swarm screen is closed." ;;
  attach)
    clear
    show "$UP"
    idle "The swarm screen is closed." ;;
  stop)
    clear
    run stop ./docker/scripts/swarm_up.sh stop || idle "The swarm was NOT stopped."
    idle "The swarm is stopped." ;;
  controller | compare)
    clear
    export NO_ATTACH=1
    if [ "$role" = controller ]; then script=./docker/scripts/swarm_controller.sh session=$CTL; else script=./docker/scripts/vision_compare.sh session=$CMP; fi
    if ! has "$session"; then
      # with one drone swarm_controller.sh keeps its screen in this terminal and returns when that is closed
      run controller "$script" || idle "$script stopped with an error (see above)."
    fi
    show "$session"
    idle "The ${role} screen is closed." ;;
  commands)
    clear
    export NO_ATTACH=1
    run commands ./docker/scripts/swarm_commands.sh || idle "swarm_commands.sh stopped with an error (see above)."
    show "$CMD"
    idle "The command panes are closed." ;;
  *)
    echo "panes.sh: unknown role '$role'" >&2
    exit 1 ;;
esac
