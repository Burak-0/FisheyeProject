#!/usr/bin/env bash
# Run on each Raspberry Pi, as the camera user, in Raspberry Pi OS Lite.
set -euo pipefail
cd "$(dirname "$0")"
sudo apt-get update
sudo apt-get install --no-install-recommends -y build-essential cmake libopencv-dev python3-picamera2 python3-pil
python3 -c 'from picamera2 import Picamera2; print(Picamera2.global_camera_info())'
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 1
