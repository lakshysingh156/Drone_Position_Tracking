#!/usr/bin/env bash
# Starts PX4 SITL with Gazebo Classic (iris quadcopter).
#   ./start_sim.sh        headless (gzserver only - fast, low RAM)
#   ./start_sim.sh --gui  also opens the Gazebo client window
# PX4's startup script automatically launches uxrce_dds_client on UDP 8888,
# so start the MicroXRCEAgent (start_agent.sh) first.
set -eo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
TARGET="${PX4_SITL_TARGET:-gazebo-classic_iris}"

if [ ! -d "$PX4_DIR" ]; then
  echo "[sim] PX4-Autopilot not found at $PX4_DIR - run setup/install_px4_sitl.sh first" >&2
  exit 1
fi

cd "$PX4_DIR"
if [ "${1:-}" = "--gui" ]; then
  unset HEADLESS || true
  echo "[sim] starting PX4 SITL + Gazebo Classic GUI (target: $TARGET)"
else
  export HEADLESS=1
  echo "[sim] starting PX4 SITL, Gazebo headless (target: $TARGET)"
fi

exec make "px4_sitl" "$TARGET"
