#!/usr/bin/env bash
# Runs docker/scripts/swarm_controller.sh from the repository root: ./swarm_controller.sh <same arguments>
exec "$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/docker/scripts/swarm_controller.sh" "$@"
