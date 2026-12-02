#!/usr/bin/env python3
"""Live, non-scrolling terminal display for the UMA teaching-handle encoders.

Read-only: sends no reset, motor or light command.

Run from the repository root:

    .venv/bin/python tools/show_handle.py                      # both handles
    .venv/bin/python tools/show_handle.py --side left          # can_lh only
    .venv/bin/python tools/show_handle.py --side right         # can_rh only
    .venv/bin/python tools/show_handle.py --can can_lh --hz 20   # explicit bus
    .venv/bin/python tools/show_handle.py --simulate           # no hardware
    .venv/bin/python tools/show_handle.py --side right --once  # one snapshot

``--side`` resolves to the repository's CAN convention (can_lh = left handle,
can_rh = right handle) and verifies the USB serial against the udev rules before
reading, so "right" cannot silently open the left handle.

The display redraws in place on the terminal's alternate screen, so it never
scrolls or leaves a trail. When stdout is not a TTY it prints one snapshot per
second instead (use --once for a single snapshot).
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import signal
import sys
import time

from uma_sdk import UmaBase, UmaState

RESET = "\x1b[0m"
DIM = "\x1b[2m"
RED = "\x1b[31m"
YELLOW = "\x1b[33m"

CLICK_NAMES = {0: "-", 1: "click", 2: "double", 3: "long"}

# Same convention as piper_common.CAN_PAIRS / tools/udev/80-agilex-can.rules.
HANDLE_IFACES = {"left": "can_lh", "right": "can_rh"}
SIDE_LABELS = {"left": "左", "right": "右"}
ENC_IDX = (1, 2, 3)  # E1..E3 are the three knobs


# --------------------------------------------------------------------------- #
# terminal handling
# --------------------------------------------------------------------------- #
def paint(code: str, text: str, enabled: bool) -> str:
    return f"{code}{text}{RESET}" if enabled else text


class Screen:
    """Alternate-screen in-place renderer; falls back to plain prints."""

    def __init__(self, color: bool, interactive: bool = True):
        self.tty = interactive and sys.stdout.isatty()
        self.color = color and self.tty

    def __enter__(self) -> "Screen":
        if self.tty:
            sys.stdout.write("\x1b[?1049h\x1b[?25l\x1b[2J")
            sys.stdout.flush()
        return self

    def draw(self, text: str) -> None:
        if self.tty:
            sys.stdout.write("\x1b[H" + text + "\x1b[J")
        else:
            sys.stdout.write(text + "\n")
        sys.stdout.flush()

    def __exit__(self, *_exc) -> None:
        if self.tty:
            sys.stdout.write("\x1b[?25h\x1b[?1049l")
            sys.stdout.flush()


def mmss(seconds: float) -> str:
    s = int(seconds)
    return f"{s // 60:02d}:{s % 60:02d}"


# --------------------------------------------------------------------------- #
# per-axis receive-rate tracker
# --------------------------------------------------------------------------- #
class AxisTracker:
    LOOP = 10000  # UmaState.loop_len: counters wrap here

    def __init__(self) -> None:
        self.prev_counter = None
        self.prev_time = None
        self.rate = 0.0            # smoothed frames/s
        self.last_change = 0.0     # uptime of last counter change

    def update(self, counter: int, now: float) -> None:
        if self.prev_counter is None:
            self.prev_counter = counter
            self.prev_time = now
            if counter:
                self.last_change = now
            return

        delta = (counter - self.prev_counter) % self.LOOP
        dt = now - self.prev_time
        if delta and dt > 1e-6:
            instant = delta / dt
            self.rate = instant if self.rate == 0.0 else 0.75 * self.rate + 0.25 * instant
            self.last_change = now
        else:
            self.rate *= 0.9

        self.prev_counter = counter
        self.prev_time = now

    def age(self, now: float) -> float:
        return math.inf if not self.last_change else now - self.last_change

    def reset(self) -> None:
        self.prev_counter = None
        self.prev_time = None
        self.rate = 0.0
        self.last_change = 0.0


# --------------------------------------------------------------------------- #
# rendering
# --------------------------------------------------------------------------- #
def wrap_deg(deg: float) -> float:
    """Normalize an encoder angle to [-180, 180)."""
    if not math.isfinite(deg):
        return deg
    return ((deg + 180.0) % 360.0) - 180.0


def make_bar(deg: float, width: int, ascii_mode: bool) -> str:
    deg = max(-180.0, min(180.0, deg))
    pos = int(round((deg + 180.0) / 360.0 * (width - 1)))
    mid = width // 2

    if ascii_mode:
        empty, fill, mark, center = ".", "#", "|", "+"
    else:
        empty, fill, mark, center = "·", "█", "●", "┼"

    cells = [empty] * width
    lo, hi = sorted((mid, pos))
    for i in range(lo, hi + 1):
        cells[i] = fill
    cells[mid] = center
    cells[pos] = mark
    return "".join(cells)


def quat_to_euler_deg(w: float, x: float, y: float, z: float):
    """Quaternion -> roll/pitch/yaw in degrees."""
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-9:
        return 0.0, 0.0, 0.0
    w, x, y, z = w / norm, x / norm, y / norm, z / norm

    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    sin_p = max(-1.0, min(1.0, 2 * (w * y - z * x)))
    pitch = math.asin(sin_p)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def render(
    state: UmaState,
    trackers: list[AxisTracker],
    now: float,
    *,
    iface: str,
    hz: float,
    elapsed: float,
    cols: int,
    ascii_mode: bool,
    color: bool,
    show_imu: bool,
    waiting: bool,
    simulated: bool = False,
    link: str = "UP",
    hint: str = "",
    label: str = "",
) -> str:
    rule = "-" if ascii_mode else "─"
    sep = rule * max(20, min(cols - 1, 110))
    bar_w = max(12, min(41, cols - 48))
    lines: list[str] = []

    # -- header ------------------------------------------------------------
    title = " UMA handle encoders"
    if label:
        title += f" [{label}]"
    if simulated:
        title += "  [SIMULATED]"
    link_plain = f"[{link}]"
    right_plain = f"{iface}  {link_plain}  {hz:4.1f} Hz  {mmss(elapsed)}"
    pad = max(1, cols - len(title) - len(right_plain))
    link_colored = paint(RED, link_plain, color and link not in ("UP", "SIM"))
    right = f"{iface}  {link_colored}  {hz:4.1f} Hz  {mmss(elapsed)}"
    lines.append(title + " " * pad + right)
    lines.append(sep)

    # -- encoder table -----------------------------------------------------
    sensors = state.mt_sensor_states
    received = [i for i, c in enumerate(state.mt_sensor_get) if c > 0]
    active = received if received else list(range(len(sensors)))

    lines.append(
        f" {'Enc':<4}{'deg':>9}{'rad':>10}{'deg/s':>9}  "
        f"{'-180':<{max(1, bar_w - 5)}}{'+180':>5}"
    )

    if waiting is True:
        lines.append(paint(DIM, "  no encoder data", color))
    else:
        for i in active:
            sensor = sensors[i]
            tracker = trackers[i]
            age = tracker.age(now)
            deg = wrap_deg(sensor.angle_deg)
            row = (
                f" E{i:<3}{deg:>9.2f}{math.radians(deg):>10.4f}"
                f"{tracker.rate:>9.1f}  {make_bar(deg, bar_w, ascii_mode)}"
            )
            if age > 1.0:
                row = paint(RED, row + " !", color)
            elif age > 0.35:
                row = paint(YELLOW, row + " !", color)
            lines.append(row)

    # -- handle controls ---------------------------------------------------
    lines.append(sep)
    trig_raw = int(state.handle_state.trigger)
    trig = max(0, min(100, trig_raw))
    tbar_w = min(20, max(6, cols - 44))
    filled = trig * tbar_w // 100
    tbar = "=" * filled + ("-" if ascii_mode else "░") * (tbar_w - filled)
    trigger_note = f"  (raw {trig_raw})" if not 0 <= trig_raw <= 100 else ""
    lines.append(
        f" Trigger {trig:>3}%  [{tbar}]{trigger_note}"
        f"   Stick x={state.handle_state.x:>5} y={state.handle_state.y:>5}"
    )

    k1 = CLICK_NAMES.get(int(state.key1_click_type), f"?{state.key1_click_type}")
    k2 = CLICK_NAMES.get(int(state.key2_click_type), f"?{state.key2_click_type}")
    k1_n = state.key1_get if k1 != "-" else 0
    k2_n = state.key2_get if k2 != "-" else 0
    lines.append(
        f" Key1    n={k1_n:<4} last={k1:<7}"
        f"      Key2    n={k2_n:<4} last={k2}"
    )

    if show_imu:
        if state.imu_orientation_get == 0:
            lines.append(paint(DIM, " IMU     waiting for data", color))
        else:
            roll, pitch, yaw = quat_to_euler_deg(
                state.imu_orientation_state.w,
                state.imu_orientation_state.x,
                state.imu_orientation_state.y,
                state.imu_orientation_state.z,
            )
            lines.append(
                f" IMU     roll {roll:>7.1f}  pitch {pitch:>7.1f}  yaw {yaw:>7.1f}  (deg)"
            )

    # -- footer ------------------------------------------------------------
    rates = " ".join(f"E{i}:{trackers[i].rate:>3.0f}" for i in active)
    lines.append(sep)
    lines.append(f" rates(Hz) {rates}")
    if hint:
        lines.append(paint(YELLOW, " " + hint, color))
    if sys.stdout.isatty():
        lines.append(paint(DIM, " Ctrl+C to quit", color))

    return "\n".join(lines)


# --------------------------------------------------------------------------- #
# state sources
# --------------------------------------------------------------------------- #
def simulated_state(elapsed: float) -> UmaState:
    state = UmaState()
    frames = int(elapsed * 100) + 1
    for i in range(4):
        deg = math.sin(elapsed * 1.3 + i * 0.9) * 60.0
        state.mt_sensor_states[i].angle_deg = deg
        state.mt_sensor_states[i].angle_rad = math.radians(deg)
        state.mt_sensor_get[i] = frames % AxisTracker.LOOP

    state.handle_state.trigger = int((math.sin(elapsed * 0.8) + 1) * 50)
    state.handle_state.x = int(math.sin(elapsed) * 50)
    state.handle_state.y = int(math.cos(elapsed) * 50)

    state.imu_orientation_state.w = 1.0
    state.imu_orientation_state.x = 0.0
    state.imu_orientation_state.y = 0.0
    state.imu_orientation_state.z = math.sin(elapsed * 0.3)
    state.imu_orientation_get = frames % AxisTracker.LOOP

    if int(elapsed) % 7 == 0 and int(elapsed) > 0:
        state.key1_get = int(elapsed)
        state.key1_click_type = 2
    return state


def iface_state(iface: str) -> str:
    """Return 'UP', 'DOWN' or 'MISSING' for a network interface."""
    path = f"/sys/class/net/{iface}"
    if not os.path.exists(path):
        return "MISSING"
    try:
        flags = int(open(f"{path}/flags").read().strip(), 16)
    except OSError:
        return "MISSING"
    return "UP" if flags & 0x1 else "DOWN"


# --------------------------------------------------------------------------- #
# main loop
# --------------------------------------------------------------------------- #
def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--side",
        default="both",
        choices=("left", "right", "both"),
        help="which teaching handle to read (left=can_lh, right=can_rh, "
             "both=display both; default: both)",
    )
    parser.add_argument(
        "--can",
        default=None,
        help="explicit SocketCAN interface; overrides --side "
             "(e.g. can_lh, can_rh)",
    )
    parser.add_argument("--hz", type=float, default=10.0, help="redraw rate (default: 10)")
    parser.add_argument("--timeout", type=float, default=10.0,
                        help="seconds to wait for the first complete "
                             "E1/E2/E3 frame set; 0 waits forever")
    parser.add_argument("--once", action="store_true",
                        help="print one snapshot (waits until E1/E2/E3 all "
                             "have data) and exit")
    parser.add_argument("--simulate", action="store_true",
                        help="show synthetic data (no hardware)")
    parser.add_argument("--imu", dest="imu", action="store_true", default=True,
                        help="show handle IMU orientation (default: shown)")
    parser.add_argument("--no-imu", dest="imu", action="store_false",
                        help="hide the IMU orientation line")
    parser.add_argument("--ascii", action="store_true", help="ASCII bars (no Unicode)")
    parser.add_argument("--no-color", action="store_true", help="disable ANSI colors")
    return parser.parse_args()


class HandleLink:
    """One SocketCAN handle link: reconnect, stall detection, rate trackers."""

    def __init__(self, iface: str, label: str):
        self.iface = iface
        self.label = label
        self.device = None
        self.trackers = [AxisTracker() for _ in range(7)]
        self.state = UmaState()
        self.waiting = True
        self.hint = ""
        self.link = "UP"
        self.prev_total = -1
        self.last_data = 0.0
        self.next_open = 0.0
        self.enc_ready_since = None

    def close(self) -> None:
        if self.device is not None:
            try:
                self.device.disconnect()
            except Exception:
                pass
            self.device = None
        self.prev_total = -1
        self.enc_ready_since = None
        for tracker in self.trackers:
            tracker.reset()

    def enc_ready(self) -> bool:
        return all(self.state.mt_sensor_get[i] > 0 for i in ENC_IDX)

    def poll(self, now: float, args, elapsed: float) -> None:
        self.hint = ""
        self.link = iface_state(self.iface)
        if self.link != "UP":
            # The USB adapter re-enumerates -> kernel drops the interface.
            if self.device is not None:
                self.close()
            self.state = UmaState()
            self.waiting = True
            self.hint = (
                f"{self.iface} is {self.link} — USB adapter re-enumerated? "
                f"run: sudo ip link set {self.iface} up type can bitrate 1000000"
            )
            return

        if self.device is None and now >= self.next_open:
            try:
                self.device = UmaBase.open(self.iface)
                self.prev_total = -1
                self.last_data = now
            except Exception as exc:
                self.device = None
                self.next_open = now + 0.5
                self.hint = f"cannot open {self.iface}: {exc}"

        if self.device is None:
            self.state = UmaState()
            self.waiting = True
            self.hint = self.hint or f"reconnecting to {self.iface} ..."
            return

        self.state = self.device.get_uma_state()
        total = sum(self.state.mt_sensor_get)
        if total != self.prev_total:
            self.prev_total = total
            self.last_data = now

        has_data = any(self.state.mt_sensor_get)
        stalled = now - self.last_data
        self.waiting = not has_data

        if has_data and stalled > 2.0:
            # Link is up but frames stopped: reopen the socket.
            self.close()
            self.next_open = now + 1.0
            self.state = UmaState()
            self.waiting = True
            self.hint = f"no frames for {stalled:.0f}s — reopening {self.iface}"
            return
        if not has_data:
            self.hint = "waiting for encoder frames ..."
            if args.timeout > 0 and stalled > args.timeout and not args.once:
                raise SystemExit(
                    f"[!] No encoder frames on {self.iface} for "
                    f"{args.timeout:.0f}s. Check handle power, CAN wiring, "
                    "1 Mbps bitrate, and that no other process owns the bus."
                )

        if not self.waiting:
            for i, tracker in enumerate(self.trackers):
                tracker.update(self.state.mt_sensor_get[i], now)

    def frame(self, now: float, args, elapsed: float, color: bool) -> str:
        cols = shutil.get_terminal_size((100, 30)).columns
        return render(
            self.state,
            self.trackers,
            now,
            iface=self.iface,
            hz=args.hz,
            elapsed=elapsed,
            cols=cols,
            ascii_mode=args.ascii,
            color=color,
            show_imu=args.imu,
            waiting=self.waiting,
            simulated=args.simulate,
            link=self.link,
            hint=self.hint,
            label=self.label,
        )


def build_links(args) -> list[HandleLink]:
    if args.can:
        label = next(
            (SIDE_LABELS[s] for s, name in HANDLE_IFACES.items() if name == args.can),
            args.can,
        )
        return [HandleLink(args.can, label)]
    if args.side == "both":
        return [
            HandleLink(HANDLE_IFACES["left"], SIDE_LABELS["left"]),
            HandleLink(HANDLE_IFACES["right"], SIDE_LABELS["right"]),
        ]
    return [HandleLink(HANDLE_IFACES[args.side], SIDE_LABELS[args.side])]


def verify_links(links: list[HandleLink]) -> None:
    """Refuse to read a bus whose USB serial does not match its udev rule."""
    importers = [link.iface for link in links]
    try:
        from piper_common import verify_bus_identities
    except Exception as exc:  # pyAgxArm missing: still show the bus
        print(f"[can] 警告：跳过序列号核对（{exc}）", file=sys.stderr)
        return
    try:
        verify_bus_identities(importers)
    except RuntimeError as exc:
        raise SystemExit(f"[!] {exc}")


def main() -> None:
    args = parse_args()
    if args.hz <= 0:
        sys.exit("[!] --hz must be > 0")

    links = build_links(args)
    if not args.simulate:
        verify_links(links)

    start = time.monotonic()
    last_draw = 0.0
    period = 1.0 / args.hz
    plain_period = 1.0  # non-TTY output cadence

    # SIGTERM must unwind through the `with` block so the terminal is restored.
    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)

    try:
        with Screen(color=not args.no_color) as screen:
            while True:
                now = time.monotonic()
                elapsed = now - start
                frames = []

                for link in links:
                    if args.simulate:
                        link.state = simulated_state(elapsed)
                        link.waiting = False
                        link.link = "SIM"
                        link.hint = ""
                        for i, tracker in enumerate(link.trackers):
                            tracker.update(link.state.mt_sensor_get[i], now)
                    else:
                        link.poll(now, args, elapsed)
                    frames.append(link.frame(now, args, elapsed, screen.color))

                frame = "\n".join(frames)
                tty = sys.stdout.isatty()
                due = (now - last_draw) >= (period if tty else plain_period)

                if args.once:
                    ready = all(
                        link.enc_ready() or args.simulate for link in links
                    )
                    if ready or due:
                        screen.draw(frame)
                        last_draw = now
                    if ready:
                        return
                    if args.timeout > 0 and elapsed > args.timeout:
                        wait = ", ".join(
                            f"{link.iface} E{[i + 1 for i in ENC_IDX if not link.state.mt_sensor_get[i]]}"
                            for link in links
                            if not link.enc_ready() and not args.simulate
                        )
                        raise SystemExit(
                            f"[!] 等待 {args.timeout:.0f}s 仍缺编码器数据：{wait}"
                        )
                elif due:
                    screen.draw(frame)
                    last_draw = now

                time.sleep(min(period, 0.05))
    except KeyboardInterrupt:
        pass
    finally:
        for link in links:
            link.close()


if __name__ == "__main__":
    main()
