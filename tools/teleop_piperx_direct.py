#!/usr/bin/env python3
"""Direct joint teleop: UMA E1/E2/E3 -> Piper X J1/J2/J3 at 10% speed.

Startup sequence (with --yes):

    enable motors -> move all six joints to zero at 10% -> capture the handle
    pose as the new zero -> follow E1/E2/E3 directly:

        J1 = sign1 * (E1 - E1_at_start)
        J2 = sign2 * (E2 - E2_at_start)
        J3 = sign3 * (E3 - E3_at_start)
        J4..J6 = 0

No key gestures are used. Ctrl+C triggers electronic_emergency_stop().
Without --yes the script only prints the current state and exits.

Speed is hard-capped at 10%. No IMU is used.

    .venv/bin/python tools/teleop_piperx_direct.py            # dry run
    .venv/bin/python tools/teleop_piperx_direct.py --yes      # home + follow
    .venv/bin/python tools/teleop_piperx_direct.py --yes --no-home
    .venv/bin/python tools/teleop_piperx_direct.py --yes --signs 1,1,1
"""

from __future__ import annotations

import argparse
import math
import shutil
import signal
import sys
import time

from pyAgxArm.api.constants import ROBOT_JOINT_LIMIT_PRESET
from uma_sdk import UmaBase

from piper_common import (
    ensure_can_buses,
    open_piper,
    read_arm_q,
    read_arm_q_or_none,
)
from show_handle import Screen, paint, mmss

SPEED_CAP = 10
GREEN = "\x1b[32m"
RED = "\x1b[31m"
YELLOW = "\x1b[33m"
DIM = "\x1b[2m"

ENC_IDX = (1, 2, 3)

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
    0x0B: "TEACH_RECORD",
    0x0C: "TEACH_EXEC",
    0x0D: "TEACH_PAUSE",
    0x0E: "MAIN_NTC_OVER_TEMP",
    0x0F: "RESISTOR_NTC_OVER_TEMP",
    0xFF: "UNKNOWN",
}


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--handle-can", default="can_lh")
    p.add_argument("--arm-can", default="can_la")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--speed", type=int, default=10,
                   help="speed percent; hard-capped at 10")
    p.add_argument("--signs", default="1,1,-1",
                   help="E1,E2,E3 -> J1,J2,J3 signs (default: 1,1,-1)")
    p.add_argument("--max-step", type=float, default=0.02,
                   help="max joint change per frame in rad (default: 0.02)")
    p.add_argument("--smooth-tau", type=float, default=0.12,
                   help="encoder EMA time constant in seconds (default: 0.12)")
    p.add_argument("--deadband", type=float, default=0.05,
                   help="encoder deadband in degrees (default: 0.05)")
    p.add_argument("--max-follow", type=float, default=0.3,
                   help="max command-vs-feedback error in rad (default: 0.3)")
    p.add_argument("--home-tol", type=float, default=1.0,
                   help="homing tolerance in degrees (default: 1.0)")
    p.add_argument("--home-timeout", type=float, default=60.0)
    p.add_argument("--hz", type=float, default=50.0)
    p.add_argument("--yes", action="store_true",
                   help="enable and start following")
    p.add_argument("--no-home", action="store_true",
                   help="do not home; enable and follow from the current pose")
    p.add_argument("--no-auto-can", action="store_true",
                   help="skip frame-based handle/arm detection; only bring up "
                        "the interfaces named by --handle-can/--arm-can")
    p.add_argument("--no-color", action="store_true")
    return p.parse_args()


def model_label(robot: str) -> str:
    return "Piper X" if robot == "piper_x" else "Piper"


def handle_enc_ready(state) -> bool:
    return all(state.mt_sensor_get[i] > 0 for i in ENC_IDX)


def handle_e(state):
    return [state.mt_sensor_states[i].angle_rad for i in ENC_IDX]


def joint_limits(robot: str):
    table = ROBOT_JOINT_LIMIT_PRESET[robot]
    lo = [table[f"joint{i}"][0] for i in range(1, 7)]
    hi = [table[f"joint{i}"][1] for i in range(1, 7)]
    return lo, hi


def clamp(value, low, high):
    return max(low, min(high, value))


def emergency_stop(robot) -> None:
    try:
        robot.electronic_emergency_stop()
    except Exception:
        pass


def read_status(robot):
    try:
        st = robot.get_arm_status()
        return st.msg if st is not None else None
    except Exception:
        return None


def precheck_state(robot, q, lo, hi):
    """Return (hard, soft) problems. hard = must reset before motion."""
    hard, soft = [], []
    st = read_status(robot)
    if st is not None:
        code = int(getattr(st, "arm_status", 0) or 0)
        if code != 0:
            hard.append(
                f"arm_status={ARM_STATUS.get(code, f'0x{code:02X}')}"
            )
        err = int(getattr(st, "err_code", 0) or 0)
        if err:
            hard.append(f"err_code=0x{err:04X}")
    for i, value in enumerate(q):
        if value < lo[i] - 1e-6 or value > hi[i] + 1e-6:
            soft.append(
                f"J{i + 1}={math.degrees(value):+.3f} deg outside "
                f"[{math.degrees(lo[i]):+.1f}, "
                f"{math.degrees(hi[i]):+.1f}]"
            )
    return hard, soft


def wrap_to_pi(value: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return (value + math.pi) % (2.0 * math.pi) - math.pi


class EncoderFilter:
    """Unwrap encoder angles, then apply a deadband + EMA.

    The UMA encoders are absolute and can cross the 2*pi boundary (E2 does
    this frequently). The unwrap step makes the delta continuous; the EMA
    removes the ~0.04 deg stationary jitter; the deadband suppresses the
    remaining micro-motion.
    """

    def __init__(self, tau: float, deadband_rad: float):
        self.tau = max(0.0, float(tau))
        self.deadband = max(0.0, float(deadband_rad))
        self.prev_raw = None
        self.unwrapped = None
        self.filt = None
        self.last_t = None

    def reset(self, raws, now: float) -> None:
        self.prev_raw = list(raws)
        self.unwrapped = [0.0] * len(raws)
        self.filt = [0.0] * len(raws)
        self.last_t = float(now)

    def update(self, raws, now: float):
        if self.prev_raw is None:
            self.reset(raws, now)
            return list(self.filt)
        dt = max(1e-4, min(0.1, float(now) - self.last_t))
        self.last_t = float(now)
        alpha = 1.0 - math.exp(-dt / self.tau) if self.tau > 0.0 else 1.0

        out = []
        for i, raw in enumerate(raws):
            step = wrap_to_pi(float(raw) - self.prev_raw[i])
            self.prev_raw[i] = float(raw)
            self.unwrapped[i] += step
            err = self.unwrapped[i] - self.filt[i]
            if abs(err) < self.deadband:
                err = 0.0
            self.filt[i] += alpha * err
            out.append(self.filt[i])
        return out


def homing_render(*, q, tol, speed, can, elapsed, warning, cols, color):
    rule = "─" * max(20, min(cols - 1, 110))
    lines = [
        f" Piper X homing to zero   can={can}  spd={speed}%  {mmss(elapsed)}",
        rule,
    ]
    if q is None:
        lines.append(paint(RED, " no fresh joint feedback", color))
    else:
        deg = [math.degrees(v) for v in q]
        dev = [abs(v) for v in deg]
        worst = max(range(len(dev)), key=lambda i: dev[i])
        lines.append(
            f" State    HOMING   max |dev| {dev[worst]:8.3f} deg"
            f" (J{worst + 1})   tol +/-{tol:.3f} deg"
        )
        lines.append(
            " Current  "
            + "  ".join(f"J{i + 1}={d:+8.3f}" for i, d in enumerate(deg))
            + " deg"
        )
        lines.append(
            " Target   "
            + "  ".join(f"J{i + 1}=+0.000" for i in range(len(deg)))
            + " deg"
        )
    lines.append(rule)
    if warning:
        lines.append(paint(RED, " " + warning, color))
    if sys.stdout.isatty():
        lines.append(paint(DIM, " Ctrl+C = emergency stop", color))
    return "\n".join(lines)


def run_homing(robot, args, speed, screen):
    """Home all joints to zero. Returns (ok, reason)."""
    q = read_arm_q(robot)
    target = [0.0] * len(q)
    lo, hi = joint_limits(args.robot)

    hard, soft = precheck_state(robot, q, lo, hi)
    if hard or soft:
        return False, "cannot home: " + "; ".join(hard + soft)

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
                return False, "enable timed out"
            time.sleep(0.02)

    q = read_arm_q(robot)
    last_q = q
    try:
        robot.move_j(target)
    except Exception as exc:
        return False, f"move_j rejected: {exc}"

    start = time.monotonic()
    last_draw = 0.0
    while True:
        now = time.monotonic()
        q_now = read_arm_q_or_none(robot, 0.2)
        if q_now is not None:
            last_q = q_now
        st = read_status(robot)
        motion_code = getattr(st, "motion_status", None) if st else None

        cols = shutil.get_terminal_size((100, 30)).columns
        frame = homing_render(
            q=last_q,
            tol=args.home_tol,
            speed=speed,
            can=args.arm_can,
            elapsed=now - start,
            warning=("no fresh joint feedback" if q_now is None else ""),
            cols=cols,
            color=screen.color,
        )
        due = (now - last_draw) >= (0.1 if sys.stdout.isatty() else 1.0)
        if due:
            screen.draw(frame)
            last_draw = now

        max_dev = max(abs(math.degrees(v)) for v in last_q)
        if max_dev <= args.home_tol:
            return True, ""
        if motion_code == 1:
            code = int(getattr(st, "arm_status", -1)) if st else -1
            err = int(getattr(st, "err_code", 0) or 0) if st else 0
            return False, (
                "controller REACH_TARGET_POS_FAILED "
                f"(arm_status={ARM_STATUS.get(code, code)}, err_code=0x{err:04X})"
            )
        if now - start > args.home_timeout:
            emergency_stop(robot)
            worst = max(range(len(last_q)), key=lambda i: abs(last_q[i]))
            return False, (
                f"timeout after {args.home_timeout:.0f}s; "
                f"max dev {abs(math.degrees(last_q[worst])):.2f} deg "
                f"(J{worst + 1})"
            )
        time.sleep(0.05)


def mapping_render(
    *,
    q,
    target,
    q_cmd,
    e,
    d_filt,
    filter_text,
    limit_flags,
    speed,
    signs,
    handle_ready,
    warning,
    cols,
    color,
    elapsed,
):
    rule = "─" * max(20, min(cols - 1, 110))
    title = " Piper X direct joint teleop"
    right = (
        f"handle={args_ref['handle']}  arm={args_ref['arm']}"
        f"  spd={speed}%  {mmss(elapsed)}"
    )
    pad = max(1, cols - len(title) - len(right))
    lines = [title + " " * pad + right, rule]
    lines.append(f" State    {paint(GREEN, 'FOLLOWING', color)}")

    if not handle_ready:
        lines.append(paint(RED, " Handle   no encoder data", color))
    elif e is None:
        lines.append(paint(DIM, " Handle   waiting ...", color))
    else:
        raw = "  ".join(
            f"E{i + 1}={math.degrees(e[i]):+8.2f}" for i in range(3)
        )
        if d_filt is None:
            delta = "  dE=--"
        else:
            delta = "  " + "  ".join(
                f"dE{i + 1}={math.degrees(d_filt[i]):+7.2f}"
                for i in range(3)
            )
        lines.append(f" Handle   {raw} deg{delta}")

    if target is not None and q_cmd is not None:
        t_deg = [math.degrees(v) for v in target]
        lines.append(
            " Target   "
            + "  ".join(f"J{i + 1}={t_deg[i]:+8.2f}" for i in range(len(t_deg)))
            + " deg"
        )
        if q is not None:
            q_deg = [math.degrees(v) for v in q]
            lines.append(
                " Arm      "
                + "  ".join(
                    f"J{i + 1}={q_deg[i]:+8.2f}" for i in range(len(q_deg))
                )
                + " deg"
            )
            err = max(abs(t_deg[i] - q_deg[i]) for i in range(len(t_deg)))
            lines.append(f" Error    max {err:7.3f} deg")

    if limit_flags is not None and any(limit_flags):
        lim = [f"J{i + 1}" for i, flag in enumerate(limit_flags) if flag]
        lines.append(
            paint(YELLOW, " LIMIT    clamped: " + ", ".join(lim), color)
        )

    lines.append(rule)
    lines.append(
        f" signs    {signs}   (E1,E2,E3 -> J1,J2,J3)   filter {filter_text}"
    )
    if warning:
        lines.append(paint(RED, " " + warning, color))
    if sys.stdout.isatty():
        lines.append(paint(DIM, " Ctrl+C = emergency stop", color))
    return "\n".join(lines)


args_ref = {}


def main() -> int:
    args = parse_args()
    if args.speed > SPEED_CAP:
        print(f"[!] --speed above {SPEED_CAP}% is not allowed", file=sys.stderr)
        return 2
    speed = max(1, min(SPEED_CAP, args.speed))
    if args.max_step <= 0:
        print("[!] --max-step must be > 0", file=sys.stderr)
        return 2
    try:
        signs = [float(v) for v in args.signs.split(",")]
    except ValueError:
        print("[!] --signs must be three comma-separated numbers", file=sys.stderr)
        return 2
    if len(signs) != 3:
        print("[!] --signs must be three comma-separated numbers", file=sys.stderr)
        return 2

    try:
        handle_can, arm_can = ensure_can_buses(
            args.handle_can,
            args.arm_can,
            auto_detect=not args.no_auto_can,
        )
    except RuntimeError as exc:
        print(f"[!] {exc}", file=sys.stderr)
        return 2
    args.handle_can = handle_can
    args.arm_can = arm_can
    args_ref.update(handle=handle_can, arm=arm_can)

    # Handle must be alive before the follower is touched.
    handle_device = UmaBase.open(args.handle_can)
    state = handle_device.get_uma_state()
    deadline = time.monotonic() + 10.0
    while not handle_enc_ready(state):
        if time.monotonic() > deadline:
            handle_device.disconnect()
            print(
                f"[!] handle encoders not ready on {args.handle_can}: "
                f"mt_sensor_get={state.mt_sensor_get}. "
                "Check handle power/CAN; the arm was not touched.",
                file=sys.stderr,
            )
            return 2
        time.sleep(0.05)
        state = handle_device.get_uma_state()

    try:
        robot, fw, profile = open_piper(args.arm_can, args.robot)
    except (TimeoutError, ValueError) as exc:
        handle_device.disconnect()
        print(f"[!] {exc}", file=sys.stderr)
        return 2

    lo, hi = joint_limits(args.robot)
    q = read_arm_q(robot)
    n = len(q)
    deg0 = [math.degrees(v) for v in q]
    print(f"model   : {args.robot}")
    print(f"handle  : {args.handle_can}")
    print(f"arm     : {args.arm_can}")
    print(f"firmware: {fw.get('software_version', '?')}  profile={profile}")
    print(
        "current : "
        + "  ".join(f"J{i + 1}={d:+.3f}" for i, d in enumerate(deg0))
        + " deg"
    )
    print(f"speed   : {speed}%   signs={args.signs}")

    hard, soft = precheck_state(robot, q, lo, hi)
    for item in hard:
        print(f"[!] {item}", file=sys.stderr)
    for item in soft:
        print(f"[!] {item}", file=sys.stderr)

    if args.yes:
        if hard:
            print(
                "[!] Cannot enable/move: clear the fault/e-stop first "
                "(reset or power-cycle the arm).",
                file=sys.stderr,
            )
            robot.disconnect()
            handle_device.disconnect()
            return 2
        if soft and not args.no_home:
            print(
                "[!] Current pose is outside joint limits; move the arm back "
                "into range in teach/drag mode, or use --no-home.",
                file=sys.stderr,
            )
            robot.disconnect()
            handle_device.disconnect()
            return 2
        if soft and args.no_home:
            print(
                "[!] Warning: current pose is outside limits; targets will be "
                "clamped.",
                file=sys.stderr,
            )

    if not args.yes:
        print()
        print("Dry run. Re-run with --yes to enable and follow.")
        robot.disconnect()
        handle_device.disconnect()
        return 0

    already_zero = max(abs(d) for d in deg0) <= args.home_tol

    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)

    try:
        if args.no_home:
            print()
            print(
                f"WARNING: enabling and following from the current pose at "
                f"{speed}% speed. J1-J3 will follow E1-E3."
            )
            print("Starting in 3 s — Ctrl+C aborts.")
            for i in (3, 2, 1):
                print(f"  {i}...")
                time.sleep(1.0)
        elif not already_zero:
            print()
            print(
                f"WARNING: homing all six joints to zero at {speed}% speed. "
                "Verify the workspace is clear; keep an emergency stop ready."
            )
            print("Starting in 3 s — Ctrl+C aborts.")
            for i in (3, 2, 1):
                print(f"  {i}...")
                time.sleep(1.0)
        else:
            print("Arm is already near zero; enabling without a large homing move.")

        with Screen(color=not args.no_color, interactive=True) as screen:
            if args.no_home:
                robot.set_installation_pos(
                    robot.OPTIONS.INSTALLATION_POS.HORIZONTAL
                )
                robot.set_speed_percent(speed)
                try:
                    enables = robot.get_joints_enable_status_list()
                except Exception:
                    enables = None
                if enables is None or not all(enables):
                    deadline = time.monotonic() + 5.0
                    while not robot.enable():
                        if time.monotonic() > deadline:
                            raise SystemExit("[!] enable timed out")
                        time.sleep(0.02)
                q_anchor = read_arm_q(robot)
                q = list(q_anchor)
            else:
                ok, reason = run_homing(robot, args, speed, screen)
                if not ok:
                    raise SystemExit(f"[!] homing failed: {reason}")
                q_anchor = [0.0] * n
                q = read_arm_q(robot)

            state = handle_device.get_uma_state()
            if not handle_enc_ready(state):
                emergency_stop(robot)
                raise SystemExit(
                    "[!] handle data lost after enabling; e-stop sent."
                )
            raw_e = handle_e(state)
            enc_filter = EncoderFilter(
                args.smooth_tau, math.radians(args.deadband)
            )
            enc_filter.reset(raw_e, time.monotonic())
            d_filt = [0.0, 0.0, 0.0]
            filter_text = (
                f"tau={args.smooth_tau:.2f}s db={args.deadband:.2f}deg "
                f"{args.hz:.0f}Hz"
            )
            q_cmd = list(q)
            target = list(q)
            limit_flags = [False] * n
            last_handle_total = sum(state.mt_sensor_get)
            last_handle_change = time.monotonic()
            start = time.monotonic()
            last_draw = 0.0
            period = 1.0 / max(0.5, args.hz)
            warning = ""

            while True:
                now = time.monotonic()
                state = handle_device.get_uma_state()
                e = handle_e(state)
                handle_ready = handle_enc_ready(state)

                total = sum(state.mt_sensor_get)
                if total != last_handle_total:
                    last_handle_total = total
                    last_handle_change = now
                handle_stale = (now - last_handle_change) > 0.3

                q_now = read_arm_q_or_none(robot, 0.3)
                if q_now is not None:
                    q = q_now

                warning = ""
                if handle_stale:
                    warning = "handle data stale — holding"
                elif not handle_ready:
                    warning = "handle not ready — holding"
                else:
                    # Unwrap + deadband + EMA; the output is the filtered
                    # delta from the anchor pose.
                    d_filt = enc_filter.update(e, now)
                    raw_target = [
                        q_anchor[i] + signs[i] * d_filt[i]
                        if i < 3
                        else q_anchor[i]
                        for i in range(n)
                    ]
                    target = [
                        clamp(raw_target[i], lo[i], hi[i]) for i in range(n)
                    ]
                    limit_flags = [
                        abs(raw_target[i] - target[i]) > 1e-9
                        for i in range(n)
                    ]
                    # Rate-limit from the previous command, not from the
                    # noisy measured feedback.
                    q_cmd = [
                        clamp(
                            q_cmd[i]
                            + clamp(
                                target[i] - q_cmd[i],
                                -args.max_step,
                                args.max_step,
                            ),
                            lo[i],
                            hi[i],
                        )
                        for i in range(n)
                    ]
                    if q is not None and args.max_follow > 0:
                        q_cmd = [
                            clamp(
                                q_cmd[i],
                                q[i] - args.max_follow,
                                q[i] + args.max_follow,
                            )
                            for i in range(n)
                        ]
                        q_cmd = [
                            clamp(q_cmd[i], lo[i], hi[i])
                            for i in range(n)
                        ]
                    if q_now is None:
                        warning = "no arm feedback — holding"
                    else:
                        try:
                            robot.move_js([float(v) for v in q_cmd])
                        except Exception as exc:
                            emergency_stop(robot)
                            raise SystemExit(f"[!] move_js failed: {exc}")

                cols = shutil.get_terminal_size((100, 30)).columns
                frame = mapping_render(
                    q=q,
                    target=target,
                    q_cmd=q_cmd,
                    e=e,
                    d_filt=d_filt,
                    filter_text=filter_text,
                    limit_flags=limit_flags,
                    speed=speed,
                    signs=args.signs,
                    handle_ready=handle_ready,
                    warning=warning,
                    cols=cols,
                    color=screen.color,
                    elapsed=now - start,
                )
                due = (now - last_draw) >= (
                    period if sys.stdout.isatty() else 1.0
                )
                if due:
                    screen.draw(frame)
                    last_draw = now

                time.sleep(min(period, 0.05))
    except KeyboardInterrupt:
        print("\n[!] interrupted; sending emergency stop", file=sys.stderr)
        emergency_stop(robot)
        return 130
    except Exception as exc:
        print(f"[!] fatal: {exc}", file=sys.stderr)
        emergency_stop(robot)
        return 1
    finally:
        handle_device.disconnect()
        robot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
