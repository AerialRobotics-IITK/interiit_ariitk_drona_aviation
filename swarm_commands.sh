#!/usr/bin/env bash
# Runs docker/scripts/swarm_commands.sh from the repository root: ./swarm_commands.sh <same arguments>
exec "$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/docker/scripts/swarm_commands.sh" "$@"
