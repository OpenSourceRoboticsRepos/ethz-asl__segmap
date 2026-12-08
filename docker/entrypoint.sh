#!/bin/bash
set -e
ARGS=("$@"); set --          # catkin's setup.bash interprets positional args, so clear them
source /catkin_ws/devel/setup.bash
# Unique ROS master port per container (parallel replications); default 11709 (domain 409).
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-11709}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT}
export ROS_HOSTNAME=localhost
exec "${ARGS[@]}"
