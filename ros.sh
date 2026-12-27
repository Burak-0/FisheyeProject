#!/usr/bin/env bash
# Start only the ROS 2 publisher, without Gazebo or the simulation relay.
set -eo pipefail
cd "$(dirname "$0")"
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then docker_cmd=(sudo docker); fi
"${docker_cmd[@]}" compose up -d --build ros2
"${docker_cmd[@]}" compose exec -T ros2 bash -ec '
    source /opt/ros/humble/setup.bash
    cd ~/dev_ws
    colcon build --symlink-install --packages-up-to fisheye_relay --executor sequential
    source install/setup.bash
    exec ros2 run fisheye_relay rgbd --ros-args -p "host:=$1" "${@:2}"
' bash "${1:-127.0.0.1}" "${@:2}"
