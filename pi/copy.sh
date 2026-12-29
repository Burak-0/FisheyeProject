#!/usr/bin/env bash
# Copy just the Pi sources. Never copy a laptop build or a simulator calibration.
set -euo pipefail
cd "$(dirname "$0")"
if (( $# < 1 || $# > 2 )); then
    echo "Usage: $0 top | bottom | user@host [user@second-host]" >&2
    exit 2
fi
if [[ $# == 1 && ( $1 == top || $1 == bottom ) ]]; then
    source ../hardware/rig.env
    if [[ $1 == top ]]; then
        set -- "${TOP_USER:?}@${TOP_IP:?}"
    else
        set -- "${BOTTOM_USER:?}@${BOTTOM_IP:?}"
    fi
fi
for dest in "$@"; do
    ssh "$dest" 'mkdir -p fisheye'
    scp CMakeLists.txt stereo.cpp rig.py setup.sh service.sh ../dev_ws/src/fisheye_relay/fisheye_relay/transport.py "$dest:fisheye/"
done
