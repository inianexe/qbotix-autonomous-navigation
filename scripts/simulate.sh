#!/usr/bin/env bash
# This command starts virtual nodes only. It never starts the serial agent/gate.
set -eo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "$QB_WORKSPACE/install/setup.bash"
export ROS_DOMAIN_ID=84
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
exec ros2 launch irc_rover_navigation simulation.launch.py "$@"
