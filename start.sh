#!/usr/bin/env bash
cd "$(dirname "$0")"

xhost +local:docker
sudo docker compose up -d --build
docker compose exec -T ros2 bash -ec 'source /opt/ros/humble/setup.bash && cd ~/dev_ws && colcon build --symlink-install --packages-up-to fisheye_relay --executor sequential' || exit 1

spawn_kitty() {
  kitty bash -c "docker compose exec ros2 bash" &
  sleep 0.2
}

spawn_kitty

spawn_kitty
niri msg action consume-or-expel-window-left

spawn_kitty

spawn_kitty
niri msg action consume-or-expel-window-left

docker compose exec -d ros2 bash -c 'source /opt/ros/humble/setup.bash && source ~/dev_ws/install/setup.bash && ros2 launch fisheye_relay stream.launch.py'
