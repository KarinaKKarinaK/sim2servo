#!/usr/bin/env bash
# Builds and tests ros2/sim2servo_ros inside a ros:jazzy container (used by CI and locally):
#   docker run --rm -v "$PWD":/src:ro ros:jazzy-ros-base bash /src/ros2/ci.sh
# Build output goes to /ws, not into the source tree.
set -euo pipefail
SRC="$(cd "$(dirname "$0")/.." && pwd)"
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
apt-get install -y -qq --no-install-recommends \
  python3-pip python3-colcon-common-extensions git \
  ros-jazzy-ros2-control ros-jazzy-ros2controlcli ros-jazzy-joint-state-broadcaster \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro \
  ros-jazzy-launch-testing-ament-cmake ros-jazzy-launch-testing-ros >/dev/null
python3 -m pip install --break-system-packages -q mujoco==4.1.0
set +u
source /opt/ros/jazzy/setup.bash
set -u
mkdir -p /ws && cd /ws
colcon build --base-paths "$SRC/ros2" --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE=/usr/bin/python3
colcon test --base-paths "$SRC/ros2" --event-handlers console_direct+
colcon test-result --verbose
