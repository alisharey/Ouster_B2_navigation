#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NOVNC_VERSION="1.7.0"
WEBSOCKIFY_VERSION="0.13.0"
OUSTER_SDK_VERSION="0.16.2"

sudo apt-get update
sudo apt-get install -y \
  git openbox python3-pip x11-utils x11vnc xvfb \
  ros-humble-nav2-bringup \
  ros-humble-nav2-collision-monitor \
  ros-humble-nav2-mppi-controller \
  ros-humble-sensor-msgs-py \
  ros-humble-tf2-tools

if [[ ! -f /home/unitree/unitree_ros2/setup.sh ]]; then
  echo "Unitree ROS 2 setup not found: /home/unitree/unitree_ros2/setup.sh" >&2
  exit 2
fi

mkdir -p "$ROOT/tools" "$ROOT/lidar/data"

if [[ ! -f "$ROOT/tools/noVNC/vnc.html" ]]; then
  if [[ -e "$ROOT/tools/noVNC" ]]; then
    echo "Incomplete noVNC directory exists: $ROOT/tools/noVNC" >&2
    exit 2
  fi
  git clone --depth 1 --branch "v$NOVNC_VERSION" \
    https://github.com/novnc/noVNC.git "$ROOT/tools/noVNC"
fi

if [[ ! -d "$ROOT/tools/websockify/websockify" ]]; then
  mkdir -p "$ROOT/tools/websockify"
  python3 -m pip install --upgrade --only-binary=:all: \
    --target "$ROOT/tools/websockify" \
    "websockify==$WEBSOCKIFY_VERSION"
fi

mkdir -p "$ROOT/lidar/.ouster_sdk_site"
python3 -m pip install --upgrade --only-binary=:all: \
  --target "$ROOT/lidar/.ouster_sdk_site" \
  "ouster-sdk==$OUSTER_SDK_VERSION"

echo
echo "Dependencies installed. Build with:"
echo "  source /opt/ros/humble/setup.bash"
echo "  source /home/unitree/unitree_ros2/setup.sh"
echo "  cd $ROOT"
echo "  colcon build --symlink-install --packages-select b2_ouster_nav"
