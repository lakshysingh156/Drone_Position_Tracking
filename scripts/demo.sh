#!/usr/bin/env bash
# One-command demo: opens a tmux session with four panes -
#   [0] MicroXRCEAgent (PX4 <-> ROS 2 bridge)
#   [1] Dashboard (Matplotlib window opens via WSLg / X display)
#   [2] PX4 SITL + Gazebo Classic (headless iris quad)
#   [3] Automated demo flight: arm -> takeoff -> square -> land
# Usage: ./demo.sh [--circle] [--alt 4] [--size 3] [--speed 1]
# Stop everything afterwards with: ./stop_all.sh  (or: tmux kill-session -t drone_demo)
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SESSION=drone_demo
SHAPE=square
FLIGHT_ARGS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --circle) SHAPE=circle ;;
    --square) SHAPE=square ;;
    *) FLIGHT_ARGS+=("$1") ;;
  esac
  shift
done

if ! command -v tmux >/dev/null 2>&1; then
  echo "[demo] tmux is required: sudo apt-get install -y tmux" >&2
  exit 1
fi

# Clean up anything left over from a previous run.
bash "$REPO_DIR/scripts/stop_all.sh" >/dev/null 2>&1 || true
sleep 1

echo "[demo] starting tmux session '$SESSION' ..."
tmux new-session -d -s "$SESSION" -n demo -c "$HOME"
tmux split-window -v -t "$SESSION":0 -c "$HOME"
tmux split-window -h -t "$SESSION":0.0 -c "$HOME"
tmux split-window -h -t "$SESSION":0.1 -c "$HOME"
tmux select-layout -t "$SESSION":0 tiled >/dev/null
PANE_AGENT="$SESSION":0.0
PANE_DASH="$SESSION":0.1
PANE_PX4="$SESSION":0.2
PANE_FLIGHT="$SESSION":0.3
tmux set-option -t "$SESSION" remain-on-exit on >/dev/null

# Pane 0: bridge agent
tmux send-keys -t "$PANE_AGENT" "bash '$REPO_DIR/scripts/start_agent.sh'" C-m
sleep 1

# Pane 2: PX4 SITL (first launch builds PX4 - can take several minutes)
tmux send-keys -t "$PANE_PX4" "bash '$REPO_DIR/scripts/start_sim.sh'" C-m

# Pane 1: dashboard window
tmux send-keys -t "$PANE_DASH" "bash '$REPO_DIR/scripts/start_dashboard.sh'" C-m

# Wait until PX4 is actually running (pxh prompt + ready message), max ~5 min
echo "[demo] waiting for PX4 SITL to come up (first launch compiles; watch pane 3 of the session if curious) ..."
READY=0
for _ in $(seq 1 150); do
  if tmux capture-pane -p -t "$PANE_PX4" 2>/dev/null | grep -q "pxh>"; then
    READY=1
    break
  fi
  sleep 2
done
if [ "$READY" != "1" ]; then
  echo "[demo] PX4 did not reach the pxh> prompt in time - attach and inspect: tmux attach -t $SESSION" >&2
  exit 1
fi
# Give the EKF + uXRCE-DDS bridge a few seconds to connect.
sleep 6

# Pane 3: demo flight
tmux send-keys -t "$PANE_FLIGHT" \
  "bash '$REPO_DIR/scripts/demo_flight.sh' --shape $SHAPE ${FLIGHT_ARGS[*]:-}" C-m

sleep 2
echo "[demo] session ready - the dashboard pane should now show the flight."
echo "[demo] detach with Ctrl-b d, re-attach with: tmux attach -t $SESSION, stop with: scripts/stop_all.sh"
if [ -n "${TMUX:-}" ]; then
  tmux switch-client -t "$SESSION" 2>/dev/null || true
elif [ -t 0 ] && [ -t 1 ]; then
  tmux attach -t "$SESSION"
else
  echo "[demo] non-interactive shell: attach when ready with: tmux attach -t $SESSION"
fi
