#!/bin/bash
# Source ROS 2, Gazebo and (if built) the workspace, then run the command.
set -e
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
if [ -n "${MAGIS_WS}" ] && [ -f "${MAGIS_WS}/install/setup.bash" ]; then
  source "${MAGIS_WS}/install/setup.bash"
fi
exec "$@"
