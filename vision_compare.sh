#!/usr/bin/env bash
# Runs docker/scripts/vision_compare.sh from the repository root: ./vision_compare.sh <same arguments>
exec "$(cd "$(dirname "$(readlink -f "$0")")" && pwd)/docker/scripts/vision_compare.sh" "$@"
