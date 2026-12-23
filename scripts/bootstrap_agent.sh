#!/usr/bin/env bash
# Optional: the existing AGX micro-ROS agent may be used instead.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
QB_AGENT_WS="$QB_WORKSPACE/.deps/microros_ws"
mkdir -p "$QB_AGENT_WS/src"
if [[ ! -d "$QB_AGENT_WS/src/micro_ros_setup" ]]; then
  git clone --branch jazzy --depth 1 https://github.com/micro-ROS/micro_ros_setup.git "$QB_AGENT_WS/src/micro_ros_setup"
fi
cd "$QB_AGENT_WS"
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --packages-select micro_ros_setup
set +u
source install/local_setup.bash
set -u
ros2 run micro_ros_setup create_agent_ws.sh
ros2 run micro_ros_setup build_agent.sh
printf 'Set QB_AGENT_SETUP=%s/install/setup.bash when using scripts/run.sh agent\n' "$QB_AGENT_WS"
