#!/usr/bin/env bash
# Runs docker/scripts/swarm_up.sh from the repository root: ./swarm_up.sh <same arguments>
exec "$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/docker/scripts/swarm_up.sh" "$@"
