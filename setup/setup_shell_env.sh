#!/usr/bin/env bash
# Configures the interactive bash shell inside Ubuntu 22.04 (WSL) for ROS 2:
#   - sources ROS 2 Humble + ~/ros2_ws on every new terminal
#   - adds a "[ROS 2 Humble]" prompt badge and terminal title
#   - convenience aliases: demo, stopdemo, ros2ws, dashboard
#   - symlinks ~/drone-dashboard to this repository (override with REPO_DIR)
# Safe to re-run: it replaces its own managed block in ~/.bashrc.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="${REPO_DIR:-$(cd "$SCRIPT_DIR/.." && pwd)}"
BASHRC="$HOME/.bashrc"
BEGIN_MARK='# >>> drone-dashboard ROS 2 environment >>>'
END_MARK='# <<< drone-dashboard ROS 2 environment <<<'

touch "$BASHRC"
# Drop an existing managed block (if re-running)
if grep -qF "$BEGIN_MARK" "$BASHRC"; then
  sed -i "/$BEGIN_MARK/,/$END_MARK/d" "$BASHRC"
fi

cat >> "$BASHRC" <<EOF
$BEGIN_MARK
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi
if [ -f "\$HOME/ros2_ws/install/setup.bash" ]; then
    source "\$HOME/ros2_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="\${ROS_DOMAIN_ID:-0}"
if [ -d "\$HOME/drone-dashboard" ]; then
    alias demo="\$HOME/drone-dashboard/scripts/demo.sh"
    alias stopdemo="\$HOME/drone-dashboard/scripts/stop_all.sh"
    alias dashboard="\$HOME/drone-dashboard/scripts/start_dashboard.sh"
fi
alias ros2ws='cd ~/ros2_ws'
if [[ "\$PS1" != *"[ROS 2 Humble]"* ]]; then
    PS1='\[\e[1;38;5;39m\][ROS 2 Humble]\[\e[0m\] '" \$PS1"
fi
PROMPT_COMMAND='printf "\\033]0;ROS 2 Humble | %s\\007" "\${PWD##*/}"'
$END_MARK
EOF

ln -sfn "$REPO_DIR" "$HOME/drone-dashboard"
echo "[shell] configured $BASHRC and symlink $HOME/drone-dashboard -> $REPO_DIR"
echo "[shell] open a new terminal (or run: source ~/.bashrc) to pick it up"
