#!/usr/bin/env bash
# Opens the live Matplotlib position-tracking dashboard window.
# Any arguments are passed to the dashboard (e.g. --snapshot shot.png).
set -eo pipefail

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[dashboard] ROS 2 Humble not found - run setup/install_ros2_humble.sh first" >&2
  exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HOME/ros2_ws/install/setup.bash"
else
  echo "[dashboard] workspace not built yet - run scripts/sync_and_build.sh first" >&2
  exit 1
fi

exec ros2 run drone_dashboard dashboard "$@"
