#!/usr/bin/env python3
"""Disable the Piper X motors on CAN (default can_la).

Dry-run unless --yes is given: without it the script only prints the current
angles and motor state. Disabling releases the motors, so support the arm or
make sure it is resting on a stable surface first.

Usage:
    .venv/bin/python tools/disable_piperx.py            # dry run
    .venv/bin/python tools/disable_piperx.py --yes      # actually disable
"""

from __future__ import annotations

import argparse
import math
import sys

from piper_common import open_piper, read_arm_q
from show_handle import iface_state


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--can", default="can_la", help="SocketCAN interface (default: can_la)")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--yes", action="store_true",
                   help="actually send the disable command")
    p.add_argument("--timeout", type=float, default=15.0)
    return p.parse_args()


def main() -> int:
    args = parse_args()

    state = iface_state(args.can)
    if state != "UP":
        print(
            f"[!] {args.can} is {state}. Bring it up:\n"
            f"    sudo ip link set {args.can} up type can bitrate 1000000",
            file=sys.stderr,
        )
        return 2

    try:
        robot, fw, profile = open_piper(args.can, args.robot, args.timeout)
    except (TimeoutError, ValueError) as exc:
        print(f"[!] {exc}", file=sys.stderr)
        return 2

    try:
        q = read_arm_q(robot)
        try:
            enables = robot.get_joints_enable_status_list()
        except Exception:
            enables = None

        degrees = [math.degrees(v) for v in q]
        print(f"model   : {args.robot}")
        print(f"can     : {args.can}")
        print(f"firmware: {fw.get('software_version', '?')}  profile={profile}")
        print(
            "angles  : "
            + "  ".join(f"J{i + 1}={d:+.3f}" for i, d in enumerate(degrees))
            + " deg"
        )
        if enables is None:
            print("motors  : no enable-status feedback")
        else:
            print(
                "motors  : ["
                + ", ".join("on" if v else "off" for v in enables)
                + "]"
            )

        if enables is not None and not any(enables):
            print("Already disabled; nothing to do.")
            return 0

        if not args.yes:
            print()
            print("Dry run. Disabling releases the motors; support the arm first.")
            print("Re-run with --yes to send the disable command.")
            return 0

        print()
        print("WARNING: disabling releases the motors. Sending disable now...")
        try:
            ok = robot.disable()
        except Exception as exc:
            print(f"[!] disable failed: {exc}", file=sys.stderr)
            return 1
        print(f"disable() -> {ok}")

        # Give the controllers a moment, then read the result back.
        import time
        time.sleep(0.5)
        try:
            after = robot.get_joints_enable_status_list()
        except Exception:
            after = None
        if after is not None:
            print(
                "motors  : ["
                + ", ".join("on" if v else "off" for v in after)
                + "]"
            )
            if any(after):
                print("[!] at least one motor still reports enabled", file=sys.stderr)
                return 1
            return 0
        return 0 if ok else 1
    except TimeoutError as exc:
        print(f"[!] {exc}", file=sys.stderr)
        return 2
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
