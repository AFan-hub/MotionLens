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
camera=${MOTIONLENS_CAMERA:-usb}
size=${MOTIONLENS_SIZE:-1080p}
extra=(--setenv="MOTIONLENS_CAMERA=$camera")
case "$camera" in
  usb)
    shopt -s nullglob
    devices=(/dev/v4l/by-id/usb-*-video-index0)
    if [ "${#devices[@]}" != 1 ]; then
        echo "Connect one UVC camera with a /dev/v4l/by-id/usb-*-video-index0 node" >&2
        exit 1
    fi
    case "$size" in 720p|1080p) ;; *) echo "Use 720p or 1080p" >&2; exit 1 ;; esac
    make tools/camera/uvc_capture
    extra+=(--setenv="MOTIONLENS_DEVICE=${devices[0]}" --setenv="MOTIONLENS_SIZE=$size")
    if systemctl --user is-active --quiet motionlens-usb; then
        systemctl --user stop motionlens-usb
    fi ;;
  ov5647) ;;
  *) echo "Use usb or ov5647" >&2; exit 1 ;;
esac
make apps/telemetry
sudo ./tools/imu/switch.sh iio
if [ -n "${MOTIONLENS_OFFSET_US:-}" ]; then
    extra+=(--setenv="MOTIONLENS_OFFSET_US=$MOTIONLENS_OFFSET_US")
fi
sudo systemd-run --collect --unit=motionlens-web --working-directory="$PWD" \
    "${extra[@]}" \
    /usr/bin/python3 -I dashboard/server.py "$(id -un)" "$host"
echo "http://$host:8000"
