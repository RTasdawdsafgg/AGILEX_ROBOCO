#!/usr/bin/env python3
"""Read live encoder/joint data from the UMA teaching handle (遥操作手柄).

Read-only: sends no reset or motion command.

Usage (run from the repository root):
    .venv/bin/python tools/read_handle_joints.py --can can_lh
    .venv/bin/python tools/read_handle_joints.py --can can_lh --hz 20
"""

import argparse
import os
import sys
import time

from uma_sdk import UmaBase


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--can", default="can_lh", help="SocketCAN interface (default: can_lh)")
    p.add_argument("--hz", type=float, default=10.0, help="print rate in Hz (default: 10)")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="seconds to wait for the first encoder frame (default: 5)")
    return p.parse_args()


def check_interface(iface: str) -> None:
    path = f"/sys/class/net/{iface}"
    if not os.path.exists(path):
        sys.exit(f"[!] CAN interface '{iface}' does not exist. Plug the USB-CAN "
                 f"adapter and bring it up first.")
    flags = open(f"{path}/flags").read().strip()
    if not int(flags, 16) & 0x1:
        sys.exit(f"[!] CAN interface '{iface}' is down. "
                 f"Run: sudo ip link set {iface} up type can bitrate 1000000")


def main():
    args = parse_args()
    check_interface(args.can)

    with UmaBase.open(args.can) as dev:
        # Wait for the first encoder report so initial zeros are not printed.
        deadline = time.monotonic() + args.timeout
        while max(dev.get_uma_state().mt_sensor_get) == 0:
            if time.monotonic() > deadline:
                sys.exit(f"[!] No handle encoder data on {args.can} within "
                         f"{args.timeout:.0f}s. Check power, wiring, 1 Mbps "
                         "bitrate and that no other process owns the bus.")
            time.sleep(0.02)

        print(f"connected: UMA handle on {args.can}. Ctrl+C to stop.\n")
        period = 1.0 / max(args.hz, 0.5)
        try:
            while True:
                st = dev.get_uma_state()
                angles = []
                for idx, sensor in enumerate(st.mt_sensor_states):
                    if st.mt_sensor_get[idx] > 0:
                        angles.append((idx, sensor.angle_deg, sensor.angle_rad))
                line = "  ".join(f"E{i}:{deg:8.2f}deg" for i, deg, _ in angles)
                print(f"[{time.strftime('%H:%M:%S')}] {line}")
                print(f"  trigger={st.handle_state.trigger:4d}  "
                      f"joy=({st.handle_state.x},{st.handle_state.y})  "
                      f"counters={st.mt_sensor_get}")
                print()
                time.sleep(period)
        except KeyboardInterrupt:
            print("\nstopped.")


if __name__ == "__main__":
    main()
