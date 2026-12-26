#!/usr/bin/env bash
# Installs ROS 2 Humble Desktop on Ubuntu 22.04 (run inside WSL or a native Ubuntu 22.04).
# Includes rviz2/rqt, colcon, rosdep, tkinter (for the Matplotlib window) and build tools.
set -euo pipefail

if ! grep -q 'VERSION_ID="22.04"' /etc/os-release; then
  echo "[ros2] ERROR: ROS 2 Humble requires Ubuntu 22.04 (jammy). Found:" >&2
  grep -E '^(PRETTY_NAME|VERSION_ID)=' /etc/os-release >&2
  exit 1
fi

echo "== [1/4] Base packages =="
sudo apt-get update -y
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  curl gnupg lsb-release ca-certificates software-properties-common

echo "== [2/4] ROS 2 apt repository =="
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

echo "== [3/4] Install ROS 2 Humble Desktop =="
sudo apt-get update -y
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-tk \
  python3-pip \
  python3-venv \
  build-essential \
  cmake \
  git \
  rsync \
  tmux

echo "== [4/4] Done =="
echo "ROS 2 Humble installed. Next: bash setup/install_px4_sitl.sh"
