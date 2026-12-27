#!/usr/bin/env bash
# Starts the compose stack and opens N terminals, each exec'd into the ros2 container.
# Usage: ./dev.sh [num_terminals]   (default 4)

set -euo pipefail

N="${1:-4}"
SERVICE="ros2"
cd "$(dirname "$(readlink -f "$0")")"

# Use sudo for docker unless the user is in the docker group.
if docker info >/dev/null 2>&1; then
  DOCKER="docker"
else
  DOCKER="sudo docker"
  sudo -v   # ask for the password once up front
fi

# Make sure bind-mounted dirs exist and are owned by you, not root.
mkdir -p dev_ws/src docker/ros2/.ros docker/ros2/.gazebo worlds

# Allow the container to use your X server (XWayland).
if command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null || true
fi

$DOCKER compose up -d --build

# Command each terminal runs: exec into the container, then drop to a shell if it exits.
EXEC_CMD="cd '$PWD' && $DOCKER compose exec $SERVICE bash; exec bash"

open_term() {
  local title="$1"
  if   command -v kitty          >/dev/null; then kitty --title "$title" bash -c "$EXEC_CMD" &
  elif command -v konsole        >/dev/null; then konsole -p tabtitle="$title" -e bash -c "$EXEC_CMD" &
  elif command -v gnome-terminal >/dev/null; then gnome-terminal --title "$title" -- bash -c "$EXEC_CMD" &
  elif command -v alacritty      >/dev/null; then alacritty --title "$title" -e bash -c "$EXEC_CMD" &
  elif command -v foot           >/dev/null; then foot --title "$title" bash -c "$EXEC_CMD" &
  elif command -v wezterm        >/dev/null; then wezterm start -- bash -c "$EXEC_CMD" &
  elif command -v xterm          >/dev/null; then xterm -T "$title" -e bash -c "$EXEC_CMD" &
  else
    echo "No supported terminal found (kitty, konsole, gnome-terminal, alacritty, foot, wezterm, xterm)." >&2
    exit 1
  fi
  sleep 0.4
}

for i in $(seq 1 "$N"); do
  open_term "ros2-$i"
done

echo "Started $N terminals in the '$SERVICE' container."
