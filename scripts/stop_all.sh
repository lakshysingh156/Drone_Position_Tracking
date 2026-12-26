#!/usr/bin/env bash
# Stops everything started by the demo: tmux session, PX4, Gazebo, agent, dashboard.
set -o pipefail

tmux kill-session -t drone_demo 2>/dev/null || true
pkill -f "ros2 run drone_dashboard" 2>/dev/null || true
pkill -f "drone_dashboard/dashboard" 2>/dev/null || true
pkill -f "drone_dashboard/demo_flight" 2>/dev/null || true
pkill -f MicroXRCEAgent 2>/dev/null || true
pkill -f "px4_sitl" 2>/dev/null || true
pkill -x px4 2>/dev/null || true
pkill -f gzserver 2>/dev/null || true
pkill -f gzclient 2>/dev/null || true
echo "[stop] drone demo processes stopped"
