#!/usr/bin/env bash
# Install the AgileX CAN udev rules that pin the left handle to can_lh, the
# left arm to can_la, the right arm to can_ra and the right handle to can_rh.
# Stop any teleop process before running this: renaming a live interface
# briefly drops it.
#
# The names are deliberately not can0..can3: gs_usb already owns those names by
# enumeration order, so renaming them into each other is a permutation of
# occupied names and every rename fails with EEXIST. See the comments in
# tools/udev/80-agilex-can.rules.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$HERE/udev/80-agilex-can.rules"
DST="/etc/udev/rules.d/80-agilex-can.rules"

OLD_NAMES=(can0 can1 can2 can3)
NEW_NAMES=(can_lh can_la can_ra can_rh)
ROLE=(left-handle left-arm right-arm right-handle)

if [[ ! -f "$SRC" ]]; then
    echo "missing rule file: $SRC" >&2
    exit 1
fi

if [[ "${EUID}" -ne 0 ]]; then
    echo "run with sudo:" >&2
    echo "  sudo $0" >&2
    exit 1
fi

serial_of() {
    udevadm info --query=property --path="/sys/class/net/$1" 2>/dev/null \
        | sed -n 's/^ID_SERIAL_SHORT=//p'
}

# A link must be DOWN before the kernel lets udev rename it. Renaming at boot
# works because the interfaces are not up yet; a runtime `udevadm trigger`
# needs this.
for iface in "${OLD_NAMES[@]}"; do
    if [[ -e "/sys/class/net/$iface" ]]; then
        ip link set "$iface" down || true
    fi
done

install -m 0644 "$SRC" "$DST"
udevadm control --reload-rules
udevadm trigger --subsystem-match=net --action=add
udevadm settle

echo "installed: $DST"
echo
echo "current CAN mapping (1 Mbps):"
for i in "${!NEW_NAMES[@]}"; do
    iface="${NEW_NAMES[$i]}"
    if [[ ! -e "/sys/class/net/$iface" ]]; then
        printf '  %-7s %-14s missing (not plugged in?)\n' "$iface" "${ROLE[$i]}"
        continue
    fi
    ip link set "$iface" up type can bitrate 1000000 2>/dev/null || true
    printf '  %-7s %-14s serial=%s\n' \
        "$iface" "${ROLE[$i]}" "$(serial_of "$iface")"
done

# A rename that failed leaves the adapter under its kernel name canN. Only flag
# the adapters listed in our rules; other candleLight devices are not ours.
mapfile -t RULE_SERIALS < <(
    sed -n 's/.*ATTRS{serial}=="\([0-9A-Fa-f]*\)".*/\1/p' "$SRC"
)
failed=0
for iface in "${OLD_NAMES[@]}"; do
    [[ -e "/sys/class/net/$iface" ]] || continue
    serial="$(serial_of "$iface")"
    for want in "${RULE_SERIALS[@]}"; do
        if [[ "$serial" == "$want" ]]; then
            echo "ERROR: $iface is still the kernel name for serial $serial;" \
                 "the rename failed." >&2
            failed=1
        fi
    done
done

if (( failed )); then
    echo "Unplug and replug the adapters, then re-run this script." >&2
    exit 1
fi

echo
echo "done. Use can_lh / can_la / can_ra / can_rh instead of can0..can3."
