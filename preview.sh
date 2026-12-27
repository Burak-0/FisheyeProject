#!/usr/bin/env bash
# Quick alignment before starting either rig.py server.
set -euo pipefail
cd "$(dirname "$0")"
source hardware/rig.env
exec python3 pi/preview.py "${TOP_USER:?}@${TOP_IP:?}" "${BOTTOM_USER:?}@${BOTTOM_IP:?}"
