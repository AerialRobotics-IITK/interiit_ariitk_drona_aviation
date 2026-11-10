#!/usr/bin/env bash
# make aruco_selftest: the REAL software path (compressed JPEG frames -> detector -> EKF -> odom_in) without
# cameras or Gazebo. Fake cameras render a marker flying through the camera models of cameras_real.yaml
# (or $CAMERAS_FILE) and publish the truth; aruco_eval_node compares the EKF output with it. Exit 0 = PASS.
#   aruco_selftest.sh [seconds] [cameras_file]
SECS=${1:-40}
CAMS=${2:-}
LOG=${ARUCO_CHECK_LOG:-/tmp/aruco_selftest}
mkdir -p "$LOG"
source install/setup.bash
export PYTHONUNBUFFERED=1
pids=()
cleanup() { for p in "${pids[@]}"; do kill -TERM "$p" 2>/dev/null; done; sleep 1; for p in "${pids[@]}"; do kill -KILL "$p" 2>/dev/null; done; }
trap cleanup EXIT
CAMARG=()
[ -n "$CAMS" ] && CAMARG=(-p cameras_file:="$CAMS")
SHARE=$(ros2 pkg prefix magis_aruco)/share/magis_aruco
CAMS=${CAMS:-$SHARE/config/cameras_real.yaml}
ros2 launch magis_aruco aruco_detect.launch.py mode:=real drones:=1 cameras_file:="$CAMS" corner_grow_px:=0.2 > "$LOG/detect.log" 2>&1 &
pids+=($!)
python3 -u -m magis_aruco.eval_node --ros-args -p drones:="[1]" -p report_period:=10.0 -p out_dir:="$HOME/.magis/aruco_eval" > "$LOG/eval.log" 2>&1 &
EVAL=$!
sleep 4
echo "[selftest] fake cameras for $SECS s (log: $LOG)"
python3 -u -m magis_aruco.fake_cameras --ros-args -p cameras_file:="$CAMS" -p duration:="$SECS" -p marker_size:=0.05
kill -TERM "$EVAL" 2>/dev/null
wait "$EVAL"
RES=$?
tail -n 8 "$LOG/eval.log"
grep -i "frames/s" "$LOG/detect.log" | tail -2
[ "$RES" = 0 ] && echo "[selftest] PASS" || echo "[selftest] FAIL"
exit "$RES"
