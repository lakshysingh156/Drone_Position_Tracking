#!/usr/bin/env bash
# Installs the PX4 SITL side on Ubuntu 22.04:
#   - Gazebo Classic 11 + PX4 build dependencies
#   - PX4-Autopilot v1.14.4 (with the gazebo-classic sitl_gazebo-classic submodule)
#   - Micro XRCE-DDS Agent v2.4.2 (bridges PX4 uORB <-> ROS 2 DDS on UDP 8888)
#   - px4_msgs release/1.14 into ~/ros2_ws/src (built with colcon)
# Run after setup/install_ros2_humble.sh. Takes ~15-25 min on first run.
set -euo pipefail

PX4_VERSION="v1.14.4"
PX4_MSGS_BRANCH="release/1.14"
AGENT_VERSION="v2.4.2"
WS="$HOME/ros2_ws"

echo "== [1/5] PX4 + Gazebo Classic 11 dependencies =="
sudo apt-get update -y
sudo DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  astyle bc build-essential cmake cppcheck dmidecode file g++ gcc gdb git lcov \
  libfuse2 libxml2-dev libxml2-utils make ninja-build python3 python3-dev python3-pip \
  python3-setuptools python3-wheel rsync shellcheck unzip zip \
  gazebo libgazebo-dev \
  gstreamer1.0-plugins-bad gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-ugly gstreamer1.0-libav libgstreamer-plugins-base1.0-dev \
  libeigen3-dev libimage-exiftool-perl libopencv-dev pkg-config protobuf-compiler

echo "== [2/5] Clone PX4-Autopilot $PX4_VERSION =="
if [ ! -d "$HOME/PX4-Autopilot/.git" ]; then
  git clone --branch "$PX4_VERSION" --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git "$HOME/PX4-Autopilot"
else
  echo "  ~/PX4-Autopilot already present"
fi
# Shallow submodule clones carry no tags, but PX4's build_git_version.h step requires one nuttx-* tag.
NUTTX_DIR="$HOME/PX4-Autopilot/platforms/nuttx/NuttX/nuttx"
if [ -d "$NUTTX_DIR/.git" ] && ! git -C "$NUTTX_DIR" tag -l 'nuttx-*' | grep -q .; then
  git -C "$NUTTX_DIR" tag nuttx-12.12.0 HEAD
fi

echo "== [3/5] PX4 Python dependencies =="
python3 -m pip install --user -r "$HOME/PX4-Autopilot/Tools/setup/requirements.txt"
# ROS 2 Humble's rosidl generators require empy 3.3.x; the requirements file pulls 4.x.
python3 -m pip install --user "empy==3.3.4"
# requirements.txt pulls numpy 2.x, which breaks Ubuntu's apt matplotlib (3.5.1).
python3 -m pip install --user --upgrade matplotlib

echo "== [4/5] Build + install Micro XRCE-DDS Agent $AGENT_VERSION =="
if [ ! -d "$HOME/Micro-XRCE-DDS-Agent/.git" ]; then
  git clone --depth 1 --branch "$AGENT_VERSION" \
    https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$HOME/Micro-XRCE-DDS-Agent"
fi
if ! command -v MicroXRCEAgent >/dev/null 2>&1; then
  # Upstream deleted the 2.12.x branch the v2.4.2 SuperBuild points at; pin to the last 2.12 tag instead.
  sed -i 's/set(_fastdds_tag 2.12.x)/set(_fastdds_tag v2.12.2)/' "$HOME/Micro-XRCE-DDS-Agent/CMakeLists.txt"
  mkdir -p "$HOME/Micro-XRCE-DDS-Agent/build"
  cd "$HOME/Micro-XRCE-DDS-Agent/build"
  cmake ..
  make -j"$(nproc)"
  sudo make install
  sudo ldconfig /usr/local/lib/ 2>/dev/null || sudo ldconfig
fi
command -v MicroXRCEAgent

echo "== [5/5] px4_msgs ($PX4_MSGS_BRANCH) into $WS =="
mkdir -p "$WS/src"
if [ ! -d "$WS/src/px4_msgs/.git" ]; then
  git clone --depth 1 --branch "$PX4_MSGS_BRANCH" https://github.com/PX4/px4_msgs.git "$WS/src/px4_msgs"
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
(cd "$WS" && colcon build --symlink-install --packages-select px4_msgs)

echo
echo "== Done =="
echo "Next steps:"
echo "  bash setup/setup_shell_env.sh              # ROS 2 prompt + workspace autoload"
echo "  bash scripts/sync_and_build.sh             # build drone_dashboard"
echo "  cd ~/PX4-Autopilot && HEADLESS=1 make px4_sitl gazebo-classic_iris   # first PX4 build"
