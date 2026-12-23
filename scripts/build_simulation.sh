#!/usr/bin/env bash
# Build only description + Python simulation. A stationary sensor capture needs
# the separate, already documented full Jazzy/Livox workspace build.
set -eo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
if [[ $(id -u) == 0 ]]; then QB_SUDO=(); else QB_SUDO=(sudo); fi
"${QB_SUDO[@]}" apt-get update
"${QB_SUDO[@]}" apt-get install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-rmw-fastrtps-cpp \
  python3-numpy python3-yaml python3-pyproj python3-colcon-common-extensions
cd "$QB_WORKSPACE"
# --base-paths limits discovery to these packages; the replay-only build does not
# pretend to build FAST-LIO, the Livox SDK or the physical terrain C++ plugin.
colcon build --base-paths 'src/ro4(final)/ro4' src/irc_rover_navigation \
  --symlink-install --executor sequential
