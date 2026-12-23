#!/usr/bin/env bash
# Offline checks: no DDS nodes or motor publishers are started.
set -eo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ -f /opt/ros/jazzy/setup.bash ]]; then source /opt/ros/jazzy/setup.bash; fi
set -u
cd "$QB_WORKSPACE"
export PYTHONPATH="$QB_WORKSPACE/src/irc_rover_navigation:${PYTHONPATH:-}"
export ROS_LOG_DIR=${ROS_LOG_DIR:-/tmp/qbotix-verification-logs}
python3 -m pytest -q src/irc_rover_navigation/test/test_control_geometry.py \
  src/irc_rover_navigation/test/test_ros_adapters.py \
  src/irc_rover_navigation/test/test_launch_configuration.py \
  src/irc_rover_navigation/test/test_simulation.py
QB_TEST_DIR=$(mktemp -d /tmp/qbotix-native-tests.XXXXXX)
trap 'rm -rf -- "$QB_TEST_DIR"' EXIT
g++ -std=c++17 -Wall -Wextra -Werror -I src/irc_rover_terrain_costmap/include \
  src/irc_rover_terrain_costmap/test/test_terrain_cost.cpp -o "$QB_TEST_DIR/terrain_cost"
"$QB_TEST_DIR/terrain_cost"
g++ -std=c++17 -Wall -Wextra -Werror -I /usr/include/eigen3 -I src/fast_lio/include \
  src/fast_lio/test/test_gravity_alignment.cpp -o "$QB_TEST_DIR/gravity"
"$QB_TEST_DIR/gravity"
echo 'Offline tests passed. Full Jazzy build, replay and physical acceptance are separate checks.'
