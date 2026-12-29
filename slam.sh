#!/usr/bin/env bash
# Run RTAB-Map on a recording from pi/record.py, for example ./slam.sh hardware/slam/run1
set -eo pipefail
cd "$(dirname "$0")"
if [[ $# != 1 || ! -f "$1/positions.csv" ]]; then
    echo "Usage: ./slam.sh FOLDER (relative to the project, made with pi/record.py)" >&2
    exit 2
fi
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then docker_cmd=(sudo docker); fi
"${docker_cmd[@]}" compose up -d --build ros2
"${docker_cmd[@]}" compose exec -T ros2 bash -ec '
    source /opt/ros/humble/setup.bash
    cd ~/dev_ws
    colcon build --symlink-install --packages-up-to fisheye_relay --executor sequential
    source install/setup.bash
    cd ~/project
    exec python3 -u docker/ros2/slam.py "$1"
' bash "$1"
