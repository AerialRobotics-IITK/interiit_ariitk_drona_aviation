#!/usr/bin/env bash
# Runs docker/scripts/analyze.sh from the repository root: ./analyze.sh <same arguments>
exec "$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/docker/scripts/analyze.sh" "$@"
