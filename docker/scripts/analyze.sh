#!/usr/bin/env bash
# The graphs of a recorded test. Every test started with ./docker/scripts/swarm_up.sh (or make start) is recorded by itself into
# logs/<simulation|hardware>/<case>/<time>[_<name>]/bag ; this makes the figures from it, the same way for the four experiments.
#
#   ./docker/scripts/analyze.sh real_mocap                 the newest recorded test of that case
#   ./docker/scripts/analyze.sh real_mocap test_one        the test whose folder name contains "test_one" (or a time like 20261127_1530)
#   ./docker/scripts/analyze.sh vision_test T=10:40        only seconds 10 to 40 of the recording  (T=all: the whole recording; default for the
#                                           flying cases: from 5 s before the first command to 5 s after the controller stopped)
#   ./docker/scripts/analyze.sh real_camera drones=2       only drone 2 (default: the drones of that test)
#   ./docker/scripts/analyze.sh list [case]                the recorded tests
#
# case: real_mocap | real_camera | gazebo_camera | vision_test | real_mocap_camera  (also: mocap, camera, gazebo, vision, mocap_camera)
# Name a test when you start it:  ./docker/scripts/swarm_up.sh real_mocap 1,2 RUN_NAME=test_one
# The figures go to logs/<simulation|hardware>/<case>/<test>/plots/ (gazebo_camera is simulation, every other case hardware) (+ summary.txt with the rms and max difference of every graph).
# Flying cases with 2 drones or more also get swarm_separation.png: the gap between every two drones over all phases against min_gap.
set -euo pipefail

REPO="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
CASES="real_mocap real_camera gazebo_camera vision_test real_mocap_camera"

# gazebo_camera is a simulation, every other case is hardware: logs/<simulation|hardware>/<case>/<run>
case_root() { if [ "$1" = gazebo_camera ]; then echo "$REPO/logs/simulation/$1"; else echo "$REPO/logs/hardware/$1"; fi; }

die() { echo "analyze: $*" >&2; exit 1; }

norm_case() { # word -> case folder name
  case ${1//-/_} in
    real_mocap | mocap) echo real_mocap ;;
    real_camera | camera) echo real_camera ;;
    gazebo_camera | gazebo) echo gazebo_camera ;;
    vision_test | vision | real_vision_test) echo vision_test ;;
    real_mocap_camera | mocap_camera) echo real_mocap_camera ;;
  esac
}

runs_of() { # case -> run folder names (with a bag), oldest first
  local d
  for d in "$(case_root "$1")"/*/; do
    if [ -d "${d}bag" ]; then basename "$d"; fi
  done | sort || true
}

case "${1:-}" in
  "" | -h | --help | help) sed -n '2,15p' "$0"; exit 0 ;;
  list)
    cases="$CASES"
    if [ -n "${2:-}" ]; then
      cases="$(norm_case "$2")"
      [ -n "$cases" ] || die "unknown case '$2'"
    fi
    for c in $cases; do
      echo "$c:"
      runs_of "$c" | sed 's/^/   /'
    done
    exit 0 ;;
esac

case_name="$(norm_case "$1")"
[ -n "$case_name" ] || die "unknown case '$1' (one of: $CASES)"
shift
run="" window="" drones=""
for arg in "$@"; do
  case $arg in
    T=*) window=${arg#T=} ;;
    drones=*) drones=${arg#drones=} ;;
    *=*) die "do not understand '$arg'" ;;
    *) run=$arg ;;
  esac
done

if [ -n "$run" ]; then
  match="$(runs_of "$case_name" | grep -F -- "$run" | tail -1 || true)"
  [ -n "$match" ] || die "no $case_name test matching '$run' (./docker/scripts/analyze.sh list $case_name)"
else
  match="$(runs_of "$case_name" | tail -1)"
  [ -n "$match" ] || die "no recorded $case_name test yet: start one with ./docker/scripts/swarm_up.sh $case_name <drones>"
fi
path="$(case_root "$case_name")/$match"
echo "analysing $case_name / $match"
cd "$REPO"
make --no-print-directory analyze CASE="$case_name" RUN_PATH="$path" ${window:+T="$window"} ${drones:+DRONES_LIST="$drones"}
echo
echo "figures: $path/plots/"
