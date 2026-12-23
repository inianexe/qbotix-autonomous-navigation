#!/usr/bin/env bash
# Lean laptop test: Livox + FAST-LIO + URDF + RViz/Nav2. No GTSAM/terrain build.
set -eo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source /opt/ros/jazzy/setup.bash
if [[ $(id -u) == 0 ]]; then QB_SUDO=(); else QB_SUDO=(sudo); fi
"${QB_SUDO[@]}" apt-get update
"${QB_SUDO[@]}" apt-get install -y build-essential cmake git libasio-dev libapr1-dev libpcl-dev \
  python3-dev python3-numpy python3-yaml python3-pyproj python3-colcon-common-extensions \
  ros-jazzy-ament-cmake-auto ros-jazzy-rosidl-default-generators ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-octomap-server ros-jazzy-robot-state-publisher ros-jazzy-rviz2 ros-jazzy-rmw-fastrtps-cpp
QB_SDK="$QB_WORKSPACE/.deps/Livox-SDK2"
if [[ ! -d "$QB_SDK/.git" ]]; then mkdir -p "$(dirname -- "$QB_SDK")"; git clone https://github.com/Livox-SDK/Livox-SDK2.git "$QB_SDK"; fi
git -C "$QB_SDK" checkout --detach c0796f04c143143899c87a773d9f6b7136453c0b
cmake -S "$QB_SDK" -B "$QB_SDK/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$QB_SDK/build" --parallel "${QB_BUILD_JOBS:-2}"
"${QB_SUDO[@]}" cmake --install "$QB_SDK/build"
"${QB_SUDO[@]}" ldconfig
cd "$QB_WORKSPACE"
CMAKE_BUILD_PARALLEL_LEVEL=${QB_BUILD_JOBS:-2} colcon build --base-paths \
  src/livox_ros_driver2 src/fast_lio 'src/ro4(final)/ro4' src/irc_rover_navigation \
  --symlink-install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
