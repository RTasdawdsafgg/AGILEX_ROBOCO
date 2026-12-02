#!/usr/bin/env bash
# Install the AgileX CAN udev rules that pin the left handle to can0, the left
# arm to can1, the right arm to can2 and the right handle to can3. Stop any
# teleop process before running this: renaming a live interface briefly drops
# it.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$HERE/udev/80-agilex-can.rules"
DST="/etc/udev/rules.d/80-agilex-can.rules"

if [[ ! -f "$SRC" ]]; then
    echo "missing rule file: $SRC" >&2
    exit 1
fi

if [[ "${EUID}" -ne 0 ]]; then
    echo "run with sudo:" >&2
    echo "  sudo $0" >&2
    exit 1
fi

install -m 0644 "$SRC" "$DST"
udevadm control --reload-rules
udevadm trigger --subsystem-match=net --action=add
udevadm settle

echo "installed: $DST"
echo
echo "current mapping:"
ip -brief link show type can 2>/dev/null || true
echo
for iface in can0 can1 can2 can3; do
    if [[ -e "/sys/class/net/$iface" ]]; then
        printf '%-5s serial=' "$iface"
        udevadm info --query=property --path="/sys/class/net/$iface" \
            | sed -n 's/^ID_SERIAL_SHORT=//p'
    fi
done
