#!/usr/bin/env bash
# Runs the web console (monitoring/web/run.sh) from the repository root: ./run.sh [build|stop|demo|test|<experiment> <drones>]
exec "$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/monitoring/web/run.sh" "$@"
