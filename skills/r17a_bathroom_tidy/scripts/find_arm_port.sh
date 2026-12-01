#!/usr/bin/env bash
# Print the serial port of the R1-7a arm by the serial number of its USB adapter:
#   scripts/find_arm_port.sh <serial>          e.g. R1_ARM_PORT=$(scripts/find_arm_port.sh FT1234AB)
# Read the serial number with: udevadm info -a /dev/ttyUSB0 | grep '{serial}'
set -euo pipefail
want="${1:-${R1_ARM_SERIAL:-}}"
[ -n "$want" ] || { echo "usage: $0 <adapter serial number>" >&2; exit 2; }
for t in /sys/class/tty/ttyUSB*; do
    [ -e "$t" ] || continue
    dev=$(readlink -f "$t/device")
    [ -n "$dev" ] || continue
    ser=$(cat "$dev/../../serial" 2>/dev/null || true)
    if [ "$ser" = "$want" ]; then
        echo "/dev/$(basename "$t")"
        exit 0
    fi
done
echo "no ttyUSB device with serial $want" >&2
exit 1
