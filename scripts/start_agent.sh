#!/usr/bin/env bash
# Starts the Micro XRCE-DDS Agent: bridges PX4's uORB topics to ROS 2 (UDP 8888).
# Leave it running in its own terminal while the simulation is up.
set -eo pipefail

AGENT_BIN="$(command -v MicroXRCEAgent || true)"
if [ -z "$AGENT_BIN" ] && [ -x "$HOME/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent" ]; then
  AGENT_BIN="$HOME/Micro-XRCE-DDS-Agent/build/MicroXRCEAgent"
fi
if [ -z "$AGENT_BIN" ]; then
  echo "[agent] MicroXRCEAgent not found - run setup/install_px4_sitl.sh first" >&2
  exit 1
fi

echo "[agent] MicroXRCEAgent udp4 -p 8888  (Ctrl+C to stop)"
exec "$AGENT_BIN" udp4 -p 8888
