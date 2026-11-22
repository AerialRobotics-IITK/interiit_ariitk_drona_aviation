#!/usr/bin/env bash
# make sim_aruco_check: the whole camera pipeline in simulation, headless, with a PASS / FAIL verdict.
#
#   Gazebo (aruco_room, two C920x cameras, markers) + N x SITL + magisros + magis_control + magis_aruco
#   -> fly N drones through a pattern (arm, take off, 9 waypoints, land)
#   -> aruco_eval compares the camera odometry (/droneK/odom_in) with Gazebo's pose (/droneK/gz/odom)
#
# CONTROL_ARGS: extra magis_control launch arguments (e.g. max_vel_xy:=0.25). Run inside the workspace container (the Makefile does):  aruco_sim_check.sh <N> <odom_source> [extra launch args]
# Exit code 0 = PASS (position / yaw error and availability within the limits of aruco_eval_node).

N=${1:-1}
ODOM=${2:-gazebo}
shift 2 || true
LOG=${ARUCO_CHECK_LOG:-/tmp/aruco_check}
mkdir -p "$LOG"
source install/setup.bash

pids=()
cleanup() {
  for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done
  pkill -f gzserver 2>/dev/null
  pkill -f magis_sitl 2>/dev/null
}
trap cleanup EXIT

DRONES=$(seq -s, 1 "$N")
# RQT=1: one rqt_image_view per camera with the detections drawn (/camK/debug_image), needs a display
if [ "${RQT:-0}" = 1 ]; then
  for c in ${RQT_CAMS:-1 2}; do ros2 run rqt_image_view rqt_image_view /cam$c/debug_image > "$LOG/rqt$c.log" 2>&1 & pids+=($!); done
fi
echo "[check] starting the simulation: $N drone(s), odometry from: $ODOM  (log: $LOG/sim.log)"
ros2 launch magis_bringup sim.launch.py count:="$N" gui:=false cameras:=true odom_source:="$ODOM" aruco_eval:=false "$@" \
  > "$LOG/sim.log" 2>&1 &
pids+=($!)

# wait until the drones are connected
for k in $(seq 1 "$N"); do
  for i in $(seq 1 120); do
    if PYTHONUNBUFFERED=1 timeout 5 ros2 topic echo /drone$k/magisros/state 2>/dev/null | grep -q -m1 "connected: true"; then break; fi
    sleep 1
    if [ "$i" = 120 ]; then echo "[check] drone$k never connected (see $LOG/sim.log)"; exit 3; fi
  done
done
echo "[check] drones connected"
for k in $(seq 1 "$N"); do
  ros2 launch magis_control control.launch.py namespace:=drone$k use_sim_time:=true plot:=false $CONTROL_ARGS > "$LOG/control$k.log" 2>&1 &
  pids+=($!)
done
python3 -u -m magis_aruco.eval_node --ros-args -p use_sim_time:=true -p drones:="[$DRONES]" -p report_period:=10.0 $EVAL_ARGS \
  -p out_dir:="$HOME/.magis/aruco_eval" > "$LOG/eval.log" 2>&1 &
EVAL=$!
# RECORD=<file.npz>: also record Gazebo truth / detections (odom_in) / EKF (odom_filtered), see ekf_analysis/record_run.py
if [ -n "${RECORD:-}" ]; then
  python3 -u "$(dirname "$0")/../../../ekf_analysis/record_run.py" --drones "$N" --out "$RECORD" > "$LOG/record.log" 2>&1 &
  REC=$!
fi
sleep 5
echo "[check] flying the pattern ..."
if [ "${PATTERN:-waypoints}" = formation ]; then
  # line -> circle -> rotated circle -> line, one altitude layer per drone: shape errors, separations and camera-odometry errors are printed
  ros2 run magis_aruco aruco_formation_check --ros-args -p use_sim_time:=true -p drones:="[$DRONES]" -p center_x:=${CENTER_X:-0.0} -p center_y:=${CENTER_Y:-0.0} $FLIGHT_ARGS | tee "$LOG/formation.txt"
else
  ros2 run magis_aruco aruco_flight_check --ros-args -p use_sim_time:=true -p drones:="[$DRONES]" -p center_x:=${CENTER_X:-0.0} -p center_y:=${CENTER_Y:-0.0} $FLIGHT_ARGS
fi
FLIGHT=${PIPESTATUS[0]}
sleep 1
if [ -n "${REC:-}" ]; then kill -TERM "$REC" 2>/dev/null; wait "$REC"; cat "$LOG/record.log"; fi
kill -TERM "$EVAL" 2>/dev/null
wait "$EVAL"
RES=$?
tail -n $((8 * N + 4)) "$LOG/eval.log"            # the whole summary: 5-8 lines per drone (tail -n 20 hid the first drones of a big swarm)
if [ "$FLIGHT" != 0 ]; then echo "[check] FAIL: the flight did not complete (exit $FLIGHT)"; exit 2; fi
if [ "$RES" = 0 ]; then echo "[check] PASS"; else echo "[check] FAIL: camera odometry out of limits"; fi
exit "$RES"
