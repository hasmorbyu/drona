#!/usr/bin/env bash
# Private build prefixes only. Never source DDS library paths into ROS/Gazebo.
set -euo pipefail
cd "$(dirname "$0")/.."
root_dir="$PWD"
mkdir -p .cache/dds .cache/ros_ws/src
if [[ ! -d .cache/dds/agent/.git ]]; then
  git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git .cache/dds/agent
fi
git -C .cache/dds/agent checkout --detach 73622810d984349b80bbac0ef55fc0b694d62222
cmake -S .cache/dds/agent -B .cache/dds/agent-build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$root_dir/.cache/dds/install" -DUAGENT_BUILD_TESTS=OFF
cmake --build .cache/dds/agent-build --parallel 2
if [[ ! -d .cache/ros_ws/src/px4_msgs/.git ]]; then
  git clone https://github.com/PX4/px4_msgs.git .cache/ros_ws/src/px4_msgs
fi
git -C .cache/ros_ws/src/px4_msgs checkout --detach 86d8239e962f6939e05c3737784f60c02fa884db
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon --log-base .cache/ros_ws/log build --base-paths .cache/ros_ws/src --build-base .cache/ros_ws/build --install-base .cache/ros_ws/install --executor sequential --cmake-args -DBUILD_TESTING=OFF
