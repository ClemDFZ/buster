#!/usr/bin/env bash
# One-shot Orin setup: apt record deps + colcon, then the web panel on :8766.
# Optional: --service installs a user systemd unit (no sudo).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$(cd "$ROOT/.." && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS Humble introuvable dans /opt/ros/humble" >&2
  exit 1
fi
if [[ ! -f "$WS/src/tank_ui/package.xml" && ! -f "$ROOT/tank_ui/package.xml" ]]; then
  echo "tank_ui introuvable sous $WS/src" >&2
  exit 1
fi

sudo apt-get update
sudo apt-get install -y \
  ros-humble-ros2bag \
  ros-humble-rosbag2-storage-mcap \
  ros-humble-topic-tools \
  ros-humble-image-transport \
  ros-humble-image-transport-plugins \
  ros-humble-compressed-image-transport \
  ros-humble-compressed-depth-image-transport

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
cd "$WS"
colcon build --symlink-install --packages-up-to tank_ui

IP="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo
echo "Panel: source $WS/install/setup.bash && export ROS_DOMAIN_ID=7 && ros2 launch tank_ui ui.launch.py"
echo "Puis http://${IP:-<orin>}:8766  onglet Record  (bags dans ~/tank_bags)"

if [[ "${1:-}" == "--service" ]]; then
  UNIT_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/systemd/user"
  mkdir -p "$UNIT_DIR"
  cat >"$UNIT_DIR/tank-ui.service" <<EOF
[Unit]
Description=Tank web UI
After=network-online.target

[Service]
Type=simple
Environment=ROS_DOMAIN_ID=7
ExecStart=/bin/bash -lc 'source /opt/ros/humble/setup.bash && source $WS/install/setup.bash && ros2 launch tank_ui ui.launch.py'
Restart=on-failure
RestartSec=2

[Install]
WantedBy=default.target
EOF
  systemctl --user daemon-reload
  systemctl --user enable --now tank-ui.service
  echo "Service utilisateur tank-ui actif."
fi
