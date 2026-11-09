#!/usr/bin/env bash
# make formation: ask for the shape, the number of drones and their start x,y, then run the simulation
# (Gazebo + one drone per start + controllers + formation node) with  make formation-run.
#
#   make formation                                              asks for everything
#   make formation SHAPE=line SPAWN="-1,-1.2;1,-1.2;-1,1.2;1,1.2"   no questions
#
# Arguments (from the Makefile): SHAPE SPAWN GUI WS. On real drones there is no SPAWN: the starts come
# from mocap odometry (ros2 launch magis_formation formation.launch.py formation:=... count:=...).
set -euo pipefail

SHAPE="${1:-}" SPAWN="${2:-}" GUI="${3:-true}" WS="${4:-$(cd "$(dirname "$0")/../../.." && pwd)}"
MIN_GAP=0.40          # starts closer than d_safe (0.35) + the planner's sampling buffer (0.05) are refused

ask() { local v; read -r -p "$1" v < /dev/tty; echo "$v"; }

# "x1,y1; x2,y2" -> "x1,y1;x2,y2", checks the format and that every pair is >= MIN_GAP apart
check_spawn() {
  local s="${1// /}" p
  s="${s%;}"
  for p in ${s//;/ }; do
    [[ "$p" =~ ^-?[0-9]*\.?[0-9]+,-?[0-9]*\.?[0-9]+$ ]] || { echo "bad position '$p' (use x,y)" >&2; return 1; }
  done
  echo "$s" | awk -F';' -v g="$MIN_GAP" '{
    for (i = 1; i <= NF; i++) { split($i, a, ","); x[i] = a[1]; y[i] = a[2] }
    for (i = 1; i <= NF; i++) for (j = i + 1; j <= NF; j++) {
      d = sqrt((x[i] - x[j])^2 + (y[i] - y[j])^2)
      if (d < g) { printf "drones %d and %d start %.2f m apart (minimum %.2f m)\n", i, j, d, g > "/dev/stderr"; bad = 1 }
    }
    exit bad }' || return 1
  echo "$s"
}

if [ -z "$SHAPE" ]; then
  while :; do
    SHAPE=$(ask "shape [circle/line] (default circle): "); SHAPE=${SHAPE:-circle}
    [[ "$SHAPE" == circle || "$SHAPE" == line ]] && break; echo "  circle or line"
  done
fi
[[ "$SHAPE" == circle || "$SHAPE" == line ]] || { echo "SHAPE must be circle or line (got '$SHAPE')" >&2; exit 1; }

if [ -z "$SPAWN" ]; then
  while :; do
    N=$(ask "number of drones (1-10): ")
    [[ "$N" =~ ^[0-9]+$ ]] && [ "$N" -ge 1 ] && [ "$N" -le 10 ] && break; echo "  1..10"
  done
  pts=()
  for k in $(seq 1 "$N"); do
    while :; do
      p=$(ask "drone$k start x,y (m): "); p="${p// /}"
      cand=$(IFS=';'; echo "${pts[*]:+${pts[*]};}$p")
      check_spawn "$cand" >/dev/null && { pts+=("$p"); break; }
    done
  done
  SPAWN=$(IFS=';'; echo "${pts[*]}")
fi
SPAWN=$(check_spawn "$SPAWN") || exit 1
N=$(awk -F';' '{ print NF }' <<< "$SPAWN")
[ "$N" -le 10 ] || { echo "at most 10 drones (got $N)" >&2; exit 1; }

if [ "$SHAPE" = circle ] && [ "$N" -ge 2 ]; then
  info=$(awk -v n="$N" 'BEGIN { printf "radius %.3f m", 0.40 / (2 * sin(3.14159265 / n)) }')
else
  info="length $(awk -v n="$N" 'BEGIN { printf "%.2f m", 0.40 * (n - 1) }')"
fi
echo "-> $N drones into a $SHAPE (neighbours 0.40 m apart, $info), centre (0, 0), height 1 m"
echo "   starts: $SPAWN"
exec make -C "$WS" --no-print-directory formation-run SHAPE="$SHAPE" SPAWN="$SPAWN" GUI="$GUI"
