#!/usr/bin/env python3
"""Reset the Piper X after an emergency stop.

WARNING: reset() resets the arm mode and immediately powers the arm off.
If the joints are raised, they may fall. Support the arm first.

Dry-run unless --yes. Use --enable to re-enable the motors after the reset.

    .venv/bin/python tools/reset_piperx.py                # read-only
    .venv/bin/python tools/reset_piperx.py --yes          # reset (power off)
    .venv/bin/python tools/reset_piperx.py --yes --enable # reset + enable
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from piper_common import open_piper, read_arm_q
from show_handle import iface_state

ARM_STATUS = {
    0x00: "NORMAL",
    0x01: "EMERGENCY_STOP",
    0x02: "NO_SOLUTION",
    0x03: "SINGULAR",
    0x04: "TARGET_LIMIT",
    0x05: "JOINT_COMM_ERR",
    0x06: "BRAKE_NOT_RELEASED",
    0x07: "COLLISION",
    0x08: "OVERSPEED_TEACH",
    0x09: "JOINT_STATUS_ERR",
    0x0A: "OTHER_ERR",
    0xFF: "UNKNOWN",
}


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--can", default="can_la")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--yes", action="store_true", help="actually reset the arm")
    p.add_argument("--enable", action="store_true",
                   help="enable the motors after resetting")
    p.add_argument("--timeout", type=float, default=15.0)
    return p.parse_args()


def status_text(robot):
    try:
        st = robot.get_arm_status()
    except Exception:
        st = None
    if st is None:
        return "no arm-status feedback", None
    code = int(getattr(st.msg, "arm_status", -1))
    err = int(getattr(st.msg, "err_code", 0) or 0)
    return f"{ARM_STATUS.get(code, f'0x{code:02X}')} (err_code=0x{err:04X})", st.msg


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
        text, _ = status_text(robot)
        try:
            enables = robot.get_joints_enable_status_list()
        except Exception:
            enables = None
        print(f"model   : {args.robot}")
        print(f"can     : {args.can}")
        print(f"firmware: {fw.get('software_version', '?')}  profile={profile}")
        print(
            "angles  : "
            + "  ".join(
                f"J{i + 1}={math.degrees(v):+.3f}" for i, v in enumerate(q)
            )
            + " deg"
        )
        print(f"status  : {text}")
        if enables is not None:
            print(
                "motors  : ["
                + ", ".join("on" if v else "off" for v in enables)
                + "]"
            )

        if not args.yes:
            print()
            print("Dry run. reset() immediately powers the arm off; support it first.")
            print("Re-run with --yes to reset.")
            return 0

        print()
        print("WARNING: reset() immediately powers the arm off. Joints may fall.")
        print("Resetting in 3 s — Ctrl+C aborts.")
        for i in (3, 2, 1):
            print(f"  {i}...")
            time.sleep(1.0)

        robot.reset()
        time.sleep(1.0)
        text, _ = status_text(robot)
        print(f"after reset: {text}")
        try:
            enables = robot.get_joints_enable_status_list()
        except Exception:
            enables = None
        if enables is not None:
            print(
                "motors     : ["
                + ", ".join("on" if v else "off" for v in enables)
                + "]"
            )

        if args.enable:
            deadline = time.monotonic() + 5.0
            while not robot.enable():
                if time.monotonic() > deadline:
                    print("[!] enable timed out", file=sys.stderr)
                    return 1
                time.sleep(0.05)
            print("enabled")
        return 0
    except KeyboardInterrupt:
        print("\n[!] aborted; no reset sent", file=sys.stderr)
        return 130
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
