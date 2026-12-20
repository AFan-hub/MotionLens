#!/bin/bash
# Runtime switch for the Pi 5 with the lab 2 overlay. No boot files modified.
set -eu
cd "$(dirname "$0")/../.."
[ "$EUID" = 0 ] || { echo "Run with sudo" >&2; exit 1; }
dev=/sys/bus/i2c/devices/1-0068
new=motionlens_imu
old=lab_mpu6500_irq
service=edge-middleware.service
ko=kernel/imu/iio/$new.ko
state=/run/motionlens-resume-middleware
exec 9>/run/motionlens-switch.lock
flock -n 9 || exit 1

driver() {
    if [ -L "$dev/driver" ]; then basename "$(readlink "$dev/driver")"; fi
}
restore() {
    if [ "$(driver)" = "$new" ]; then
        printf '1-0068' > "$dev/driver/unbind" || return 1
    fi
    if [ -d /sys/module/$new ]; then rmmod "$new" || return 1; fi
    if [ ! -d /sys/module/$old ]; then modprobe "$old" || return 1; fi
    if [ "$(driver)" != "$old" ]; then echo "Legacy binding failed" >&2; return 1; fi
    if [ -f "$state" ]; then
        systemctl start "$service" || return 1
        rm -f -- "$state"
    fi
    echo "Legacy driver restored"
}

[ "$(cat "$dev/name")" = mpu6050-study ] || {
    echo "Expected lab 2 overlay on I2C1 at 0x68" >&2; exit 1;
}
case "$(driver)" in
    "$new"|"$old"|"") ;;
    *) echo "Unexpected driver; leaving it alone" >&2; exit 1 ;;
esac
case "${1:-}" in
    legacy)
        if [ "$(driver)" = "$new" ]; then
            for f in "$dev"/iio:device*/buffer/enable; do
                if [ -f "$f" ] && [ "$(cat "$f")" = 1 ]; then
                    echo "Close the IIO reader first" >&2; exit 1
                fi
            done
        fi
        restore
        exit ;;
    iio) ;;
    *) echo "Usage: sudo $0 {iio|legacy}" >&2; exit 2 ;;
esac
if [ "$(driver)" = "$new" ]; then echo "IIO already active"; exit 0; fi

[ -f "$ko" ] && [ "$(modinfo -F vermagic "$ko" | cut -d' ' -f1)" = "$(uname -r)" ] ||
    { echo "Build the IIO module for $(uname -r) first" >&2; exit 1; }
modinfo -n "$old" >/dev/null
for dep in $(modinfo -F depends "$ko" | tr ',' ' '); do modprobe "$dep"; done
trap 'restore || echo "Check kernel log for rollback error" >&2' EXIT
if systemctl is-active --quiet "$service"; then
    touch "$state"
    systemctl stop "$service"
fi
if [ -d /sys/module/$old ]; then rmmod "$old"; fi
insmod "$ko"
[ "$(driver)" = "$new" ] || { echo "IIO probe failed" >&2; exit 1; }
cat "$dev"/iio:device*/name
trap - EXIT
echo "IIO active until reboot or switch.sh legacy"
