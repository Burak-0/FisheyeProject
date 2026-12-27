#!/usr/bin/env bash
# From the laptop, use the saved Gazebo pair instead of physical cameras.
set -euo pipefail
cd "$(dirname "$0")/.."
cmake -S pi -B pi/build -DCMAKE_BUILD_TYPE=Release
cmake --build pi/build --parallel 2
pids=()
stop_pair() {
    for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
    wait || true
}
trap stop_pair EXIT
trap 'exit 130' INT TERM
for role in top bottom; do
    cam=1
    if [[ $role == bottom ]]; then cam=2; fi
    python3 pi/rig.py "$role" --replay "experiments/disparity_B/cam$cam.png" \
        --calibration experiments/results_B/calibration.yml "$@" &
    pids+=("$!")
done
wait -n
