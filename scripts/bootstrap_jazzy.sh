#!/usr/bin/env bash
# Run on Ubuntu 24.04 (Jetson or laptop container). No workspace deletion.
set -eo pipefail
QB_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy is required. On the laptop run this inside the Jazzy container.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash
set -u
if [[ $(id -u) == 0 ]]; then QB_SUDO=(); else QB_SUDO=(sudo); fi
"${QB_SUDO[@]}" apt-get update
"${QB_SUDO[@]}" apt-get install -y git cmake build-essential libasio-dev libpcl-dev \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-yaml \
  python3-pyproj python3-pytest ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-octomap-server ros-jazzy-grid-map ros-jazzy-pcl-ros \
  ros-jazzy-joint-state-publisher ros-jazzy-robot-state-publisher ros-jazzy-rviz2 \
  ros-jazzy-rmw-fastrtps-cpp
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  "${QB_SUDO[@]}" rosdep init
fi
rosdep update --rosdistro jazzy
cd "$QB_WORKSPACE"
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
# Pin SDK source so Jetson/laptop build the same ABI. Keep source outside src/.
QB_SDK_COMMIT=c0796f04c143143899c87a773d9f6b7136453c0b
QB_DEPS_DIR=${QB_DEPS_DIR:-"$QB_WORKSPACE/.deps"}
if [[ ! -d "$QB_DEPS_DIR/Livox-SDK2/.git" ]]; then
  mkdir -p "$QB_DEPS_DIR"
  git clone https://github.com/Livox-SDK/Livox-SDK2.git "$QB_DEPS_DIR/Livox-SDK2"
fi
git -C "$QB_DEPS_DIR/Livox-SDK2" checkout --detach "$QB_SDK_COMMIT"
cmake -S "$QB_DEPS_DIR/Livox-SDK2" -B "$QB_DEPS_DIR/Livox-SDK2/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$QB_DEPS_DIR/Livox-SDK2/build" --parallel "${QB_BUILD_JOBS:-2}"
"${QB_SUDO[@]}" cmake --install "$QB_DEPS_DIR/Livox-SDK2/build"
"${QB_SUDO[@]}" ldconfig
CMAKE_BUILD_PARALLEL_LEVEL=${QB_BUILD_JOBS:-2} colcon build --symlink-install --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy
printf '\nBuild complete. Source %s/install/setup.bash in each terminal.\n' "$QB_WORKSPACE"
