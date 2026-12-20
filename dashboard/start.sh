#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
if [ "$EUID" = 0 ]; then echo "Run as your normal Pi user" >&2; exit 1; fi
host=$(echo "${SSH_CONNECTION:-}" | awk '{print $3}')
host=${1:-${host:-192.168.137.115}}
if systemctl is-active --quiet motionlens-web; then
    echo "Already running. Stop with sudo systemctl stop motionlens-web"
    exit 0
fi
make apps/telemetry
sudo ./tools/imu/switch.sh iio
sudo systemd-run --collect --unit=motionlens-web --working-directory="$PWD" \
    --setenv="MOTIONLENS_OFFSET_US=${MOTIONLENS_OFFSET_US:-0}" \
    /usr/bin/python3 -I dashboard/server.py "$(id -un)" "$host"
echo "http://$host:8000"
