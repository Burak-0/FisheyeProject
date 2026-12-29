#!/usr/bin/env bash
# Run on a Raspberry Pi to start its depth server at every boot. Give the arguments of rig.py:
#   bash service.sh top --bind PI_A --calibration calibration.yml
#   bash service.sh bottom --bind PI_B --top PI_A --calibration calibration.yml --disparities 112
# Log: journalctl -u fisheye -f      Stop before calibrating or a manual start: bash service.sh off
set -euo pipefail
cd "$(dirname "$0")"
if [[ $# == 1 && $1 == off ]]; then
    sudo systemctl disable --now fisheye
    exit
fi
calibration=
for ((i = 1; i < $#; i++)); do
    if [[ ${!i} == --calibration ]]; then next=$((i + 1)); calibration=${!next}; fi
done
if [[ ${1:-} != top && ${1:-} != bottom || -z $calibration ]]; then
    echo "Usage: bash service.sh top|bottom --bind ADDRESS --calibration FILE [rig.py options], or: off" >&2
    exit 2
fi
if [[ "$PWD $*" =~ [^A-Za-z0-9_./:=\ -] || $calibration == *" "* || $PWD == *" "* ]]; then
    echo "Use names without spaces and special characters" >&2
    exit 2
fi
if [[ ! -f $calibration ]]; then
    echo "$calibration not found in $PWD" >&2
    exit 2
fi
# The address may not be ready yet at boot, so keep trying.
sudo tee /etc/systemd/system/fisheye.service >/dev/null <<UNIT
[Unit]
Description=Fisheye depth server ($1)
Wants=network-online.target
After=network-online.target
StartLimitIntervalSec=0

[Service]
User=$(id -un)
WorkingDirectory=$PWD
Environment=PYTHONUNBUFFERED=1
ExecStart=/usr/bin/python3 $PWD/rig.py $*
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
UNIT
sudo systemctl daemon-reload
sudo systemctl enable fisheye
sudo systemctl restart fisheye
echo "Started. Follow it with: journalctl -u fisheye -f"
