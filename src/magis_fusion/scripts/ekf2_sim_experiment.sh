#!/usr/bin/env bash
# One headless simulation experiment for magis_fusion. Run INSIDE the magis-sim container from the workspace root:
#
#   src/magis_fusion/scripts/ekf2_sim_experiment.sh <N> <odom_source> <imu_rate> <out dir> [faults.yaml] [launch args]
#   e.g. make run CMD='src/magis_fusion/scripts/ekf2_sim_experiment.sh 4 gazebo 100 ~/.magis/aruco_eval/ekf2/e1'
#
# Gazebo + N drones + the ceiling camera + magis_aruco + the ekf2 filters (px4 and cascade; in shadow unless
# odom_source selects one: gazebo | aruco | ekf2_px4 | ekf2_cascade) + the C++ recorder (CSV into <out dir>), then
# magis_swarm_control flies the competition pattern:
#   ARM, TAKEOFF, [fault clock start], FORMATION N circle, WAVE (circular), FORMATION N line, WAVE (linear), LAND
# With a faults.yaml, its faults start right after take-off (a std_msgs/Empty on /ekf2/fault_start), times in it are
# seconds after that. Afterwards the recording is graded: <out dir>/report.md + plots (ekf2_analyse.py).
# Exit code 0 = the mission completed.
N=${1:-4}; ODOM=${2:-gazebo}; IMU_RATE=${3:-100}; OUT=${4:-$HOME/.magis/ekf2/run}; FAULTS=${5:-}
if [ $# -ge 5 ]; then shift 5; else shift $#; fi
OUT=$(eval echo "$OUT"); mkdir -p "$OUT"
source install/setup.bash
set -u                                               # after setup.bash (it reads unset variables)
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}   # DDS discovery on loopback only (multicast is not always routed)
pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 6
  for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done
  pkill -f gzserver 2>/dev/null; pkill -f magis_sitl 2>/dev/null
}
trap cleanup EXIT
log() { echo "[experiment] $(date +%T) $*"; }
cmd() { ros2 topic pub --once /swarm/command std_msgs/msg/String "{data: '$1'}" > /dev/null 2>&1; log "sent: $1"; }
wait_for() {   # wait_for <regex> <count> <timeout s>: count matching lines of the swarm log
  for _ in $(seq 1 "$3"); do
    [ "$(grep -c -E "$1" "$OUT/swarm.log")" -ge "$2" ] && return 0
    sleep 1
  done
  log "TIMEOUT waiting for '$1' x$2"; return 1
}
# step <command> <regex> <count> <timeout>: `ros2 topic pub --once` can fire before DDS discovery has matched the
# controller, so the command is re-sent (up to 3x) while the swarm shows no new "[FSM] X -> Y" line within 8 s.
step() {
  for attempt in 1 2 3; do
    local before; before=$(grep -c '\[FSM\] [A-Z_]* -> ' "$OUT/swarm.log")
    cmd "$1"
    for _ in $(seq 1 8); do
      sleep 1
      [ "$(grep -c '\[FSM\] [A-Z_]* -> ' "$OUT/swarm.log")" -gt "$before" ] && break
    done
    [ "$(grep -c '\[FSM\] [A-Z_]* -> ' "$OUT/swarm.log")" -gt "$before" ] && break
    log "no reaction to '$1' (attempt $attempt)"
  done
  wait_for "$2" "$3" "$4"
}

log "N=$N odom_source=$ODOM imu_rate=$IMU_RATE faults=${FAULTS:-none} -> $OUT"
ros2 launch magis_bringup sim.launch.py count:="$N" gui:=false cameras:=true odom_source:="$ODOM" \
  ekf2_modes:=px4,cascade imu_rate:="$IMU_RATE" record:="$OUT" ${FAULTS:+faults:="$FAULTS"} "$@" \
  > "$OUT/sim.log" 2>&1 &
pids+=($!)
# ready = every magisros connected and the camera EKF tracks every drone (from the log: the ros2 CLI is slow to
# start while Gazebo renders the camera)
for i in $(seq 1 240); do
  [ "$(grep -c 'FCU connected' "$OUT/sim.log")" -ge "$N" ] && \
    [ "$(grep -c '\[aruco_ekf\]: drone[0-9]*: tracking' "$OUT/sim.log")" -ge "$N" ] && break
  sleep 1; [ "$i" = 240 ] && { log "drones not ready (see sim.log)"; exit 3; }
done
sleep 5
log "drones connected and tracked"
ros2 launch magis_swarm_control swarm_control.launch.py count:="$N" use_sim_time:=true > "$OUT/swarm.log" 2>&1 &
pids+=($!)
RC=0
H='\[FSM\] [A-Z_]+ -> HOVER'
wait_for '\[FSM\] [A-Z_]+ -> PREFLIGHT' 1 120 || RC=1
# every drone must be READY_DISARMED (FC boot checks done, inside the arena, fresh odometry) before ARM is accepted
[ $RC = 0 ] && { wait_for 'drone[0-9]+: [A-Z_]+ -> READY_DISARMED' "$N" 120 || RC=1; }
[ $RC = 0 ] && { sleep 3; step ARM '\[FSM\] [A-Z_]+ -> ARMED' 1 30 || RC=1; }
[ $RC = 0 ] && { sleep 5; step TAKEOFF "$H" 1 90 || RC=1; }
if [ $RC = 0 ] && [ -n "$FAULTS" ]; then
  sleep 3
  for _ in 1 2 3; do ros2 topic pub --once /ekf2/fault_start std_msgs/msg/Empty "{}" > /dev/null 2>&1; done
  log "fault clock started"
fi
[ $RC = 0 ] && { sleep 5; step "FORMATION $N circle" "$H" 2 180 || RC=1; }
[ $RC = 0 ] && { sleep 3; step WAVE "$H" 3 240 || RC=1; }
[ $RC = 0 ] && { sleep 3; step "FORMATION $N line" "$H" 4 180 || RC=1; }
[ $RC = 0 ] && { sleep 3; step WAVE "$H" 5 240 || RC=1; }
sleep 3; step LAND '\[FSM\] [A-Z_]+ -> (LANDED|LANDING)' 1 90
wait_for '\[FSM\] [A-Z_]+ -> LANDED' 1 90
sleep 3
log "mission done, rc=$RC"
grep -E '\[FSM\] [A-Z_]+ -> |REFUSED|refused|abandon|KILL|fault|FAULT|timeout' "$OUT/swarm.log" | cut -c1-160 | tail -30
grep -E 'ekf2_(px4|cascade)\]: drone' "$OUT/sim.log" | sed 's/.*\]: //' | sort | uniq -c
cleanup; trap - EXIT
python3 src/magis_fusion/scripts/ekf2_analyse.py "$OUT" > "$OUT/analyse.log" 2>&1 && tail -40 "$OUT/report.md"
exit $RC
