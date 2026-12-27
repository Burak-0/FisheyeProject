#!/usr/bin/env bash
# Display the live images and coloured point cloud without restarting the publisher.
set -eo pipefail
cd "$(dirname "$0")"
viewer=/home/dockeruser/project/docker/ros2
case "${1:-}" in
    "") cmd=(ros2 launch "$viewer/rviz.launch.py") ;;
    --map) cmd=(python3 -u "$viewer/mapping.py") ;;
    *) echo "Usage: ./rviz.sh [--map]" >&2; exit 2 ;;
esac
: "${DISPLAY:?Run ./rviz.sh from a laptop desktop terminal}"
docker_cmd=(docker)
if ! docker info >/dev/null 2>&1; then docker_cmd=(sudo docker); fi

# Share the current display cookie with the container's hostname.
auth=$(mktemp)
trap 'rm -f "$auth"' EXIT
if command -v xauth >/dev/null 2>&1; then
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$auth" nmerge -
fi

"${docker_cmd[@]}" compose run --rm --no-deps --build \
    -e "DISPLAY=$DISPLAY" -e XAUTHORITY=/tmp/rviz.xauth \
    -v "$auth:/tmp/rviz.xauth:ro" \
    ros2 "${cmd[@]}"
