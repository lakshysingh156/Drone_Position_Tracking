#!/usr/bin/env bash
# Copies the drone_dashboard package from this repo into the WSL ROS 2 workspace
# (~/ros2_ws/src) and rebuilds it with colcon.
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${ROS_WS:-$HOME/ros2_ws}"
SRC="$REPO_DIR/ros2_ws/src/drone_dashboard"

if ! command -v rsync >/dev/null 2>&1; then
  echo "[build] rsync not found: sudo apt-get install -y rsync" >&2
  exit 1
fi
if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[build] ROS 2 Humble not found at /opt/ros/humble - run setup/install_ros2_humble.sh first" >&2
  exit 1
fi

mkdir -p "$WS/src"
rsync -a --delete --exclude '__pycache__' --exclude '*.pyc' "$SRC/" "$WS/src/drone_dashboard/"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [ ! -d "$WS/install/px4_msgs" ] && [ -d "$WS/src/px4_msgs" ]; then
  echo "[build] first build: px4_msgs + drone_dashboard (takes a few minutes) ..."
  (cd "$WS" && colcon build --symlink-install --packages-select px4_msgs drone_dashboard)
else
  echo "[build] building drone_dashboard ..."
  (cd "$WS" && colcon build --symlink-install --packages-select drone_dashboard)
fi

echo "[build] done. Workspace ready at $WS"
