#!/usr/bin/env bash
# A whole flight from the terminal (the same ones as the Script button of the web console, config/swarm/scripts.yaml):
#
#   ./docker/scripts/swarm_script.sh [line|circle|combined]     default: combined
#   ./docker/scripts/swarm_script.sh list
#
#   line      arm, take off, line formation, wave in the line, land
#   circle    arm, take off, circle formation, ring turning, circular wave, land
#   combined  arm, take off, line formation + wave, circle formation + ring turning + circular wave, land
#
# Needs the swarm and the controller running (./docker/scripts/swarm_up.sh, ./docker/scripts/swarm_controller.sh). The drone
# count is taken from the running stack, or DRONES=1,2,3 / N=3. ROS domain: ROS_DOMAIN_ID, else the running stack's, else 21.
# Ctrl-C stops the script; the drones keep what they do (LAND / KILL in ./docker/scripts/swarm_commands.sh).
set -euo pipefail
REPO="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
IMAGE=magis-sim:foxy

case "${1:-}" in
  list|-h|--help) sed -n '2,10p' "$0"; exit 0 ;;
esac
command -v docker >/dev/null || { echo "docker is not installed" >&2; exit 1; }

domain_of() { docker inspect "$1" --format '{{range .Config.Env}}{{println .}}{{end}}' 2>/dev/null | sed -n 's/^ROS_DOMAIN_ID=//p'; }
live=""
for c in magis-controller magis-ekf-fusion magis-real magis-mocap; do
  live="$(domain_of "$c" || true)"
  [ -z "$live" ] || break
done
DOMAIN="${ROS_DOMAIN_ID:-${live:-21}}"
# the drones of the running controller: its command line has drones:=1,2,3 (as the ekf_fusion container in swarm_commands.sh)
IDS="${DRONES:-$(docker inspect magis-controller --format '{{join .Config.Cmd " "}}' 2>/dev/null | grep -oE 'drones:=[0-9,]+' | head -1 | sed 's/.*:=//' || true)}"
[ -n "$IDS" ] || IDS="$(docker inspect magis-ekf-fusion --format '{{join .Config.Cmd " "}}' 2>/dev/null | grep -oE 'drones:=[0-9,]+' | head -1 | sed 's/.*:=//' || true)"
N="${N:-}"
[ -n "$N" ] || { [ -n "$IDS" ] && N="$(awk -F, '{print NF}' <<<"$IDS")"; } || true

UDP='cat >/tmp/udp.xml <<X
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
<transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor></transport_descriptors>
<participant profile_name="udp_only" is_default_profile="true"><rtps><userTransports><transport_id>udp</transport_id></userTransports>
<useBuiltinTransports>false</useBuiltinTransports></rtps></participant>
</profiles>
X
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/udp.xml
exec python3 -u "$0_PY" "$@"'
UDP="${UDP//\$0_PY/$REPO/docker/scripts/swarm_script.py}"
tty=(); [ -t 0 ] && tty=(-t)
exec docker run --rm -i "${tty[@]}" --init --network host --ipc host --user "$(id -u):$(id -g)" \
  -e HOME=/home/magis -e ROS_DOMAIN_ID="$DOMAIN" -e MAGIS_WS="$REPO" -e N="$N" -e DRONES="$IDS" \
  -v "$REPO:$REPO:ro" -w "$REPO" "$IMAGE" bash -c "$UDP" _ "$@"
