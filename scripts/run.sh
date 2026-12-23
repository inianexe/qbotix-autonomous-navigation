#!/usr/bin/env bash
set -eo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f "$QB_WORKSPACE/install/setup.bash" ]]; then
  echo 'Build this workspace with Jazzy first (scripts/bootstrap_jazzy.sh).' >&2; exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$QB_WORKSPACE/install/setup.bash"
if [[ -n "${QB_AGENT_SETUP:-}" ]]; then source "$QB_AGENT_SETUP"; fi
set -u
export ROS_DOMAIN_ID=${QB_ROS_DOMAIN_ID:-0}
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
unset ROS_LOCALHOST_ONLY
QB_HARDWARE_FILE=${QB_HARDWARE_FILE:-"$QB_WORKSPACE/src/irc_rover_navigation/config/hardware.yaml"}
case "${1:-}" in
  mapping) shift; exec ros2 launch irc_rover_navigation bringup.launch.py navigation:=false hardware_file:="$QB_HARDWARE_FILE" "$@" ;;
  navigation) shift; exec ros2 launch irc_rover_navigation bringup.launch.py navigation:=true hardware_file:="$QB_HARDWARE_FILE" "$@" ;;
  rviz) exec rviz2 -d "$QB_WORKSPACE/src/irc_rover_navigation/config/rover_navigation.rviz" ;;
  enable) shift; exec ros2 run irc_rover_navigation enable_control "$@" ;;
  stop) exec ros2 service call /control/disarm std_srvs/srv/Trigger '{}' ;;
  reset-stop) exec ros2 service call /control/reset_stop std_srvs/srv/Trigger '{}' ;;
  agent) shift; exec ros2 run micro_ros_agent micro_ros_agent serial --dev "${QB_SERIAL_DEVICE:?Set QB_SERIAL_DEVICE to /dev/serial/by-id/...}" -b "${QB_SERIAL_BAUD:-115200}" "$@" ;;
  *) echo 'Usage: scripts/run.sh {mapping|navigation|rviz|enable manual|enable autonomous|stop|agent} [ROS args]' >&2; exit 2 ;;
esac
