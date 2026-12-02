#!/usr/bin/env python3
"""Move the Piper X to joint zero on CAN (default can_la) at 10% speed.

Dry-run unless --yes is given. Speed is hard-capped at 10%.
Ctrl+C or a timeout triggers electronic_emergency_stop().

Usage:
    .venv/bin/python tools/home_piperx.py            # dry run
    .venv/bin/python tools/home_piperx.py --yes      # actually home
    .venv/bin/python tools/home_piperx.py --yes --tol 0.5 --timeout 60
"""

from __future__ import annotations

import argparse
import math
import shutil
import sys
import time

from piper_common import open_piper, read_arm_q, read_arm_q_or_none
from show_handle import Screen, iface_state, paint, mmss

GREEN = "\x1b[32m"
RED = "\x1b[31m"
YELLOW = "\x1b[33m"
DIM = "\x1b[2m"

MOTION = {0: "REACH_OK", 1: "REACH_FAILED", 0xFF: "UNKNOWN"}


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--can", default="can_la", help="SocketCAN interface (default: can_la)")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--speed", type=int, default=10,
                   help="speed percent; hard-capped at 10")
    p.add_argument("--tol", type=float, default=1.0,
                   help="completion tolerance in degrees (default: 1.0)")
    p.add_argument("--timeout", type=float, default=60.0,
                   help="motion timeout in seconds (default: 60)")
    p.add_argument("--yes", action="store_true",
                   help="actually enable and move the arm")
    p.add_argument("--no-color", action="store_true")
    return p.parse_args()


def render(
    *,
    q,
    target,
    tol_deg,
    speed,
    fw_version,
    profile,
    can,
    robot,
    motion,
    elapsed,
    warning,
    cols,
    color,
):
    rule = "─" * max(20, min(cols - 1, 110))
    model = "Piper X" if robot == "piper_x" else "Piper"
    title = f" {model} homing to zero"
    right = (
        f"can={can}  fw={fw_version}  profile={profile}"
        f"  spd={speed}%  {mmss(elapsed)}"
    )
    pad = max(1, cols - len(title) - len(right))
    lines = [title + " " * pad + right, rule]

    if q is None:
        lines.append(paint(RED, " no fresh joint feedback", color))
    else:
        deg = [math.degrees(v) for v in q]
        dev = [abs(math.degrees(v) - math.degrees(t)) for v, t in zip(q, target)]
        worst = max(range(len(dev)), key=lambda i: dev[i])
        done = dev[worst] <= tol_deg
        verdict = (
            paint(GREEN, "AT ZERO", color)
            if done
            else paint(YELLOW, "MOVING", color)
        )
        lines.append(
            f" Status   {verdict}   max |dev| {dev[worst]:8.3f} deg"
            f" (J{worst + 1})   tol +/-{tol_deg:.3f} deg"
        )
        lines.append(
            " Current  "
            + "  ".join(f"J{i + 1}={d:+8.3f}" for i, d in enumerate(deg))
            + " deg"
        )
        lines.append(
            " Target   "
            + "  ".join(f"J{i + 1}={math.degrees(t):+8.3f}"
                        for i, t in enumerate(target))
            + " deg"
        )
        lines.append(
            f" Motion   {motion or 'n/a'}   speed={speed}%"
        )

    lines.append(rule)
    if warning:
        lines.append(paint(RED, " " + warning, color))
    if sys.stdout.isatty():
        lines.append(paint(DIM, " Ctrl+C = emergency stop", color))
    return "\n".join(lines)


def main() -> int:
    args = parse_args()
    if args.speed > 10:
        print("[!] --speed above 10% is not allowed", file=sys.stderr)
        return 2
    if args.tol < 0:
        print("[!] --tol must be >= 0", file=sys.stderr)
        return 2
    speed = max(1, min(10, args.speed))

    state = iface_state(args.can)
    if state != "UP":
        print(
            f"[!] {args.can} is {state}. Bring it up:\n"
            f"    sudo ip link set {args.can} up type can bitrate 1000000",
            file=sys.stderr,
        )
        return 2

    try:
        robot, fw, profile = open_piper(args.can, args.robot, timeout=args.timeout)
    except (TimeoutError, ValueError) as exc:
        print(f"[!] {exc}", file=sys.stderr)
        return 2

    completed = False
    moving = False
    try:
        q = read_arm_q(robot)
        n = len(q)
        target = [0.0] * n
        deg = [math.degrees(v) for v in q]
        print(f"model   : {args.robot}")
        print(f"can     : {args.can}")
        print(f"firmware: {fw.get('software_version', '?')}  profile={profile}")
        print(
            "current : "
            + "  ".join(f"J{i + 1}={d:+.3f}" for i, d in enumerate(deg))
            + " deg"
        )
        print(
            "target  : "
            + "  ".join(f"J{i + 1}=+0.000" for i in range(n))
            + f" deg   tol={args.tol:.3f} deg"
        )

        if max(abs(d) for d in deg) <= args.tol:
            print("Already at zero within tolerance; no motion sent.")
            return 0

        if not args.yes:
            print()
            print("Dry run. Re-run with --yes to enable and home the arm.")
            return 0

        print()
        print(
            f"WARNING: homing to joint zero at {speed}% speed. "
            "Verify the workspace is clear; keep an emergency stop ready."
        )
        robot.set_installation_pos(robot.OPTIONS.INSTALLATION_POS.HORIZONTAL)
        robot.set_speed_percent(speed)

        try:
            enables = robot.get_joints_enable_status_list()
        except Exception:
            enables = None
        if enables is None or not all(enables):
            deadline = time.monotonic() + 5.0
            while not robot.enable():
                if time.monotonic() > deadline:
                    print("[!] arm enable timed out", file=sys.stderr)
                    return 1
                time.sleep(0.02)

        moving = True
        try:
            robot.move_j(target)
        except Exception as exc:
            print(f"[!] move_j failed: {exc}", file=sys.stderr)
            try:
                robot.electronic_emergency_stop()
            except Exception:
                pass
            moving = False
            return 1
        start = time.monotonic()
        last_q = q
        last_draw = 0.0

        with Screen(
            color=not args.no_color, interactive=True
        ) as screen:
            while True:
                now = time.monotonic()
                q_now = read_arm_q_or_none(robot, 0.2)
                if q_now is not None:
                    last_q = q_now

                st = None
                try:
                    st = robot.get_arm_status()
                except Exception:
                    pass
                motion_code = getattr(st.msg, "motion_status", None) if st else None
                motion = MOTION.get(motion_code, str(motion_code))

                cols = shutil.get_terminal_size((100, 30)).columns
                frame = render(
                    q=last_q,
                    target=target,
                    tol_deg=args.tol,
                    speed=speed,
                    fw_version=fw.get("software_version", "?"),
                    profile=profile,
                    can=args.can,
                    robot=args.robot,
                    motion=motion,
                    elapsed=now - start,
                    warning=("no fresh joint feedback" if q_now is None else ""),
                    cols=cols,
                    color=screen.color,
                )
                due = (now - last_draw) >= (
                    0.1 if sys.stdout.isatty() else 1.0
                )
                if due:
                    screen.draw(frame)
                    last_draw = now

                max_dev = max(abs(math.degrees(v)) for v in last_q)
                if max_dev <= args.tol:
                    completed = True
                    moving = False
                    break
                if motion_code == 1:
                    print("[!] controller reported REACH_FAILED", file=sys.stderr)
                    moving = False
                    return 1
                if now - start > args.timeout:
                    print("[!] homing timeout", file=sys.stderr)
                    break
                time.sleep(0.05)

        if completed:
            print(
                f"Homing complete at {speed}%: "
                + "  ".join(f"J{i + 1}={math.degrees(v):+.3f}"
                            for i, v in enumerate(last_q))
                + " deg"
            )
            print("Arm remains enabled and holding at zero.")
            return 0

        print("[!] homing did not finish; sending emergency stop", file=sys.stderr)
        robot.electronic_emergency_stop()
        moving = False
        return 1
    except KeyboardInterrupt:
        print("\n[!] interrupted; sending emergency stop", file=sys.stderr)
        if moving:
            try:
                robot.electronic_emergency_stop()
            except Exception:
                pass
        return 130
    finally:
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
