#!/bin/bash
# Source ROS 2, Gazebo and the workspace (the mounted one in make dev/sim, else the one built into the image),
# then run the command.
set -e
source /opt/ros/foxy/setup.bash
source /usr/share/gazebo/setup.sh
if [ -n "${MAGIS_WS}" ] && [ -f "${MAGIS_WS}/install/setup.bash" ]; then
  source "${MAGIS_WS}/install/setup.bash"
elif [ -f /opt/magis_ws/install/setup.bash ]; then
  source /opt/magis_ws/install/setup.bash
fi
exec "$@"
