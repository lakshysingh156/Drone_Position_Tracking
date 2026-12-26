#!/usr/bin/env bash
# Runs the automated offboard demo flight (arm -> takeoff -> square/circle -> land).
# The dashboard plots every metre of it. Options: --shape circle --alt 4 --size 3 --speed 1 --no-land
set -eo pipefail

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HOME/ros2_ws/install/setup.bash"
else
  echo "[flight] workspace not built yet - run scripts/sync_and_build.sh first" >&2
  exit 1
fi

exec ros2 run drone_dashboard demo_flight "$@"
