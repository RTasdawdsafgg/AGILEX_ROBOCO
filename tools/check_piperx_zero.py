#!/usr/bin/env python3
"""Read-only zero-position check for a Piper X arm on CAN.

Checks that all reported joint angles are within --tol of 0 degrees.
It never enables, moves, resets or calibrates the arm.

Run from the repository root:

    .venv/bin/python tools/check_piperx_zero.py                 # live, can_la
    .venv/bin/python tools/check_piperx_zero.py --tol 0.2
    .venv/bin/python tools/check_piperx_zero.py --once          # snapshot, exit code
    .venv/bin/python tools/check_piperx_zero.py --can can_la --robot piper_x

Exit code with --once: 0 = all joints within tolerance, 1 = not at zero,
2 = no data. Interactive mode refreshes in place and never scrolls.
"""

from __future__ import annotations

import argparse
import math
import shutil
import signal
import sys
import time

from pyAgxArm import (
    AgxArmFactory,
    create_agx_arm_config,
    resolve_firmware_profile,
)

from show_handle import Screen, iface_state, paint, mmss

RED = "\x1b[31m"
YELLOW = "\x1b[33m"
GREEN = "\x1b[32m"
DIM = "\x1b[2m"

CTRL_MODES = {
    0x00: "STANDBY",
    0x01: "CAN",
    0x02: "TEACH",
    0x03: "ETHERNET",
    0x04: "WIFI",
    0x05: "REMOTE",
    0x06: "LINK_TEACH",
    0x07: "OFFLINE",
    0xFF: "UNKNOWN",
}

ARM_STATUS = {
    0x00: "NORMAL",
    0x01: "E-STOP",
    0x02: "NO_SOLUTION",
    0x03: "SINGULAR",
    0x04: "TARGET_LIMIT",
    0x05: "JOINT_COMM_ERR",
    0x06: "BRAKE_NOT_RELEASED",
    0x07: "COLLISION",
    0x08: "OVERSPEED_TEACH",
    0x09: "JOINT_STATUS_ERR",
    0x0A: "OTHER_ERR",
    0x0B: "TEACH_RECORD",
    0x0C: "TEACH_EXEC",
    0x0D: "TEACH_PAUSE",
    0x0E: "MAIN_NTC_OVER_TEMP",
    0x0F: "RESISTOR_NTC_OVER_TEMP",
    0xFF: "UNKNOWN",
}

MOTION_STATUS = {
    0x00: "REACH_OK",
    0x01: "REACH_FAILED",
    0xFF: "UNKNOWN",
}

TEACH_STATUS = {
    0x00: "DISABLED",
    0x01: "START_RECORD",
    0x02: "STOP_RECORD",
    0x03: "EXEC_TRAJECTORY",
    0x04: "PAUSE_EXEC",
    0x05: "RESUME_EXEC",
    0x06: "TERMINATE_EXEC",
    0x07: "MOVE_TO_START",
    0xFF: "UNKNOWN",
}


def fail(message: str, code: int = 2) -> None:
    """Print a diagnostic and exit with a documented code."""
    print(message, file=sys.stderr)
    raise SystemExit(code)


def enum_name(table, value, fallback="?"):
    try:
        return table.get(int(value), f"{fallback}{int(value):#04x}")
    except (TypeError, ValueError):
        return f"{fallback}{value!r}"


def model_label(robot: str) -> str:
    return "Piper X" if robot == "piper_x" else "Piper"


def open_arm(can_port: str, robot_model: str, timeout: float = 15.0):
    """Connect, read firmware, reconnect with the matching protocol profile."""
    cfg = create_agx_arm_config(
        robot=robot_model, interface="socketcan", channel=can_port
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()

    deadline = time.monotonic() + timeout
    fw = robot.get_firmware()
    while fw is None:
        if time.monotonic() > deadline:
            robot.disconnect()
            raise TimeoutError(f"no {robot_model} firmware on {can_port}")
        time.sleep(0.2)
        fw = robot.get_firmware()

    version = fw["software_version"]
    try:
        profile = resolve_firmware_profile(robot_model, version)
    except ValueError as exc:
        robot.disconnect()
        fail(f"[!] firmware {version!r} does not match {robot_model}: {exc}")
    robot.disconnect()

    cfg = create_agx_arm_config(
        robot=robot_model,
        firmeware_version=profile,
        interface="socketcan",
        channel=can_port,
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    return robot, fw, profile


def wait_joint_angles(robot, timeout: float = 10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ja = robot.get_joint_angles()
        if ja is not None and len(ja.msg) > 0:
            return ja
        time.sleep(0.05)
    raise TimeoutError("no joint-angle feedback")


def read_status(robot):
    """Best-effort arm status + motor enable list; never raises."""
    arm_msg = None
    enables = None
    try:
        st = robot.get_arm_status()
        if st is not None:
            arm_msg = st.msg
    except Exception:
        pass
    try:
        en = robot.get_joints_enable_status_list()
        if en is not None:
            enables = list(en)
    except Exception:
        pass
    return arm_msg, enables


def render(
    *,
    q,
    hz,
    fw_version,
    profile,
    can,
    robot,
    tol_deg,
    arm_msg,
    enables,
    elapsed,
    cols,
    color,
):
    rule = "─" * max(20, min(cols - 1, 110))
    model = model_label(robot)
    lines = []

    title = f" {model} zero check"
    right = (
        f"can={can}  fw={fw_version}  profile={profile}"
        f"  {hz:4.1f} Hz  {mmss(elapsed)}"
    )
    pad = max(1, cols - len(title) - len(right))
    lines.append(title + " " * pad + right)
    lines.append(rule)

    deg = [math.degrees(v) for v in q]
    dev = [abs(v) for v in deg]
    worst_i = max(range(len(dev)), key=lambda i: dev[i])
    worst = dev[worst_i]
    overall_ok = worst <= tol_deg

    if overall_ok:
        verdict = paint(GREEN, "ZERO OK", color)
    else:
        verdict = paint(RED, "NOT AT ZERO", color)

    lines.append(
        f" Status   {verdict}   max |dev| {worst:8.3f} deg"
        f" (J{worst_i + 1})   tol +/-{tol_deg:.3f} deg"
    )

    if arm_msg is None:
        lines.append(paint(DIM, " Mode     no arm-status feedback", color))
    else:
        ctrl = enum_name(CTRL_MODES, getattr(arm_msg, "ctrl_mode", -1))
        arm = enum_name(ARM_STATUS, getattr(arm_msg, "arm_status", -1))
        teach = enum_name(TEACH_STATUS, getattr(arm_msg, "teach_status", -1))
        motion = enum_name(MOTION_STATUS, getattr(arm_msg, "motion_status", -1))
        lines.append(
            f" Mode     ctrl={ctrl}  arm={arm}  teach={teach}  motion={motion}"
        )
        err_code = int(getattr(arm_msg, "err_code", 0) or 0)
        if err_code:
            lines.append(
                paint(RED, f" Error    err_code=0x{err_code:04X}", color)
            )

    if enables is None:
        lines.append(paint(DIM, " Motors   no enable-status feedback", color))
    else:
        motors = ", ".join("on" if v else "off" for v in enables)
        lines.append(f" Motors   [{motors}]")

    lines.append(rule)
    lines.append(
        "  Joint   angle(deg)   angle(rad)   |dev|(deg)   to zero(deg)   result"
    )
    for i, angle in enumerate(deg):
        rad = q[i]
        ok = abs(angle) <= tol_deg
        result = "OK" if ok else "MOVE"
        result_txt = paint(GREEN if ok else RED, result, color)
        lines.append(
            f"  J{i + 1:<5} {angle:+10.3f}   {rad:+10.5f}"
            f"   {abs(angle):10.3f}   {-angle:+11.3f}   {result_txt}"
        )

    lines.append(rule)
    if overall_ok:
        lines.append(
            paint(GREEN, " All joints are at zero within tolerance.", color)
        )
    else:
        bad = [i for i, d in enumerate(deg) if abs(d) > tol_deg]
        names = ", ".join(f"J{i + 1}" for i in bad)
        lines.append(
            paint(
                YELLOW,
                f" {len(bad)} joint(s) out of tolerance ({names}); "
                f"J{worst_i + 1} needs {-deg[worst_i]:+.3f} deg.",
                color,
            )
        )
    lines.append(
        paint(
            DIM,
            " Read-only: no enable/move/reset/calibrate command is sent.",
            color,
        )
    )
    if sys.stdout.isatty():
        lines.append(paint(DIM, " Ctrl+C to quit", color))
    return "\n".join(lines)


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--can", default="can_la", help="SocketCAN interface (default: can_la)")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"),
                   help="arm model (default: piper_x)")
    p.add_argument("--tol", type=float, default=0.5,
                   help="zero tolerance in degrees (default: 0.5)")
    p.add_argument("--hz", type=float, default=10.0,
                   help="refresh rate in Hz (default: 10)")
    p.add_argument("--timeout", type=float, default=15.0,
                   help="seconds to wait for firmware/joint feedback (default: 15)")
    p.add_argument("--once", action="store_true",
                   help="print one snapshot and exit (0=zero, 1=not zero, 2=error)")
    p.add_argument("--no-color", action="store_true")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    if args.hz <= 0:
        fail("[!] --hz must be > 0")
    if args.tol < 0:
        fail("[!] --tol must be >= 0")

    state = iface_state(args.can)
    if state != "UP":
        fail(
            f"[!] {args.can} is {state}. Bring it up first:\n"
            f"    sudo ip link set {args.can} up type can bitrate 1000000"
        )

    try:
        robot, fw, profile = open_arm(args.can, args.robot, args.timeout)
    except TimeoutError as exc:
        fail(
            f"[!] {exc}. Check arm power, CAN wiring, 1 Mbps bitrate, and that "
            "no other process owns the bus."
        )

    try:
        ja = wait_joint_angles(robot, args.timeout)
    except TimeoutError as exc:
        robot.disconnect()
        fail(f"[!] {exc} on {args.can}")

    q = list(ja.msg)
    fw_version = fw.get("software_version", "?")
    period = 1.0 / args.hz
    plain_period = 1.0
    start = time.monotonic()
    last_draw = 0.0

    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)

    try:
        with Screen(color=not args.no_color, interactive=not args.once) as screen:
            while True:
                now = time.monotonic()
                ja_now = robot.get_joint_angles()
                if ja_now is not None and ja_now.msg:
                    q = list(ja_now.msg)
                    hz = ja_now.hz
                else:
                    hz = 0.0
                arm_msg, enables = read_status(robot)

                cols = shutil.get_terminal_size((100, 30)).columns
                frame = render(
                    q=q,
                    hz=hz,
                    fw_version=fw_version,
                    profile=profile,
                    can=args.can,
                    robot=args.robot,
                    tol_deg=args.tol,
                    arm_msg=arm_msg,
                    enables=enables,
                    elapsed=now - start,
                    cols=cols,
                    color=screen.color,
                )

                if args.once:
                    screen.draw(frame)
                    ok = all(abs(math.degrees(v)) <= args.tol for v in q)
                    raise SystemExit(0 if ok else 1)

                tty = sys.stdout.isatty()
                due = (now - last_draw) >= (period if tty else plain_period)
                if due:
                    screen.draw(frame)
                    last_draw = now

                time.sleep(min(period, 0.05))
    except KeyboardInterrupt:
        pass
    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
