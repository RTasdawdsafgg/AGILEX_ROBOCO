#!/usr/bin/env python3
"""Read-only UMA handle key monitor.

Prints every key event and toggles a local ENABLE/DISABLE state when the
inner key is double-clicked. It never opens the arm bus and sends no CAN
command (UmaBase only runs an idle command thread; no command is queued).

Default: right handle inner key = 0x01, left handle inner key = 0x02.
"""

from __future__ import annotations

import argparse
import time

from uma_sdk import UmaBase

INNER_KEY = {"right": 0x01, "left": 0x02}
CLICK_NAMES = {1: "single", 2: "double", 3: "long"}


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--can", default="can_lh")
    p.add_argument("--side", default="right", choices=("left", "right"))
    p.add_argument("--seconds", type=float, default=90.0)
    p.add_argument("--toggles", type=int, default=2)
    return p.parse_args()


def main() -> None:
    args = parse_args()
    inner = INNER_KEY[args.side]
    enabled = False
    toggles = 0

    with UmaBase.open(args.can) as device:
        print(
            f"READY can={args.can} side={args.side} inner=0x{inner:02X} "
            f"timeout={args.seconds:.0f}s toggles={args.toggles}",
            flush=True,
        )
        previous = device.get_uma_state().key_event_get
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            state = device.get_uma_state()
            if state.key_event_get != previous:
                previous = state.key_event_get
                key_id = state.key_event_state.key_id
                click_type = state.key_event_state.click_type
                print(
                    f"EVENT key=0x{key_id:02X} "
                    f"click={CLICK_NAMES.get(click_type, click_type)} "
                    f"inner={key_id == inner}",
                    flush=True,
                )
                if key_id == inner and click_type == 2:
                    enabled = not enabled
                    toggles += 1
                    print(
                        f"STATE {'ENABLE' if enabled else 'DISABLE'} "
                        f"({toggles}/{args.toggles})",
                        flush=True,
                    )
                    if toggles >= args.toggles:
                        break
            time.sleep(0.01)

    print("DONE", flush=True)


if __name__ == "__main__":
    main()
