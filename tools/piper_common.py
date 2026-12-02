#!/usr/bin/env python3
"""Shared connect/read helpers for the standalone Piper tools."""

from __future__ import annotations

import glob
import queue
import re
import subprocess
import sys
import threading
import time
from pathlib import Path

from pyAgxArm import (
    AgxArmFactory,
    create_agx_arm_config,
    resolve_firmware_profile,
)

# Frame IDs used to identify each bus without sending anything.
UMA_IDS = (
    set(range(0x200, 0x207))
    | {0x20A, 0x21A, 0x23A, 0x188, 0x288, 0x388, 0x488}
)
ARM_IDS = (
    set(range(0x2A1, 0x2A9))
    | set(range(0x251, 0x257))
    | set(range(0x261, 0x267))
)

# Stable interface names, pinned to USB serials by tools/udev/80-agilex-can.rules.
# Each entry is one physical workspace side: (handle, arm). Auto-detection is
# confined to a side, so a left-side entry point can never drive the right arm
# (or vice versa) just because the other side is the only one plugged in.
CAN_PAIRS = {
    "left": ("can_lh", "can_la"),
    "right": ("can_rh", "can_ra"),
}

UDEV_RULES = Path(__file__).resolve().parent / "udev" / "80-agilex-can.rules"


def _udev_serial_map(rules_path: Path = UDEV_RULES) -> dict[str, str]:
    """Parse NAME -> USB serial pairs out of the udev rules file.

    The rules file is the single source of truth, so this cannot drift from the
    installed mapping. Returns {} when the file is unavailable.
    """
    try:
        text = rules_path.read_text(encoding="utf-8")
    except OSError:
        return {}
    text = text.replace("\\\n", " ")
    mapping = {}
    for serial, name in re.findall(
        r'ATTRS\{serial\}=="([0-9A-Fa-f]+)"[^#\n]*?NAME="([^"]+)"', text
    ):
        mapping[name] = serial.upper()
    return mapping


def _iface_serial(iface: str):
    try:
        out = subprocess.run(
            ["udevadm", "info", "--query=property", "--path=/sys/class/net/" + iface],
            capture_output=True,
            text=True,
            timeout=3,
        ).stdout
    except Exception:
        return None
    match = re.search(r"^ID_SERIAL_SHORT=(\S+)", out, re.MULTILINE)
    return match.group(1).upper() if match else None


def verify_bus_identities(names, rules_path: Path = UDEV_RULES) -> None:
    """Refuse to continue unless each interface has the serial its rule pins.

    This catches the case where the udev rules are not installed (so the kernel
    enumerates canN in plug order) and the entry point would otherwise talk to a
    different physical device than its name promises. Sends no CAN frames.
    """
    expected = _udev_serial_map(rules_path)
    if not expected:
        print(
            f"[can] 警告：找不到 {rules_path}，跳过 USB 序列号核对",
            flush=True,
        )
        return
    problems = []
    for iface in names:
        want = expected.get(iface)
        if want is None:
            continue  # custom name, nothing to compare against
        got = _iface_serial(iface)
        if got is None:
            problems.append(f"{iface}：无法读取 USB 序列号")
        elif got != want:
            problems.append(f"{iface}：实际序列号 {got} != 规则绑定的 {want}")
    if problems:
        raise RuntimeError(
            "CAN 接口身份不匹配（"
            + "；".join(problems)
            + "）。请执行 `sudo tools/install_can_udev.sh` 重新加载 udev "
            "规则并改名，然后重试。"
        )


def open_piper(can_port: str, robot_model: str = "piper_x", timeout: float = 15.0):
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
            raise TimeoutError(f"{can_port} 上没有收到 {robot_model} 固件信息")
        time.sleep(0.2)
        fw = robot.get_firmware()

    version = fw["software_version"]
    try:
        profile = resolve_firmware_profile(robot_model, version)
    except ValueError as exc:
        robot.disconnect()
        raise ValueError(
            f"固件版本 {version!r} 与 {robot_model} 不匹配：{exc}"
        ) from exc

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


def read_arm_q(robot, timeout: float = 2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ja = robot.get_joint_angles()
        if ja is not None and len(ja.msg) > 0:
            return [float(v) for v in ja.msg]
        time.sleep(0.02)
    raise TimeoutError("没有收到关节角反馈")


def read_arm_q_or_none(robot, timeout: float = 0.3):
    try:
        return read_arm_q(robot, timeout)
    except TimeoutError:
        return None


# --------------------------------------------------------------------------- #
# CAN discovery / bring-up
# --------------------------------------------------------------------------- #
def _iface_up(iface: str) -> bool:
    try:
        flags = int(open(f"/sys/class/net/{iface}/flags").read().strip(), 16)
        return bool(flags & 1)
    except OSError:
        return False


def _iface_bitrate(iface: str):
    try:
        out = subprocess.run(
            ["ip", "-details", "link", "show", iface],
            capture_output=True,
            text=True,
            timeout=2,
        ).stdout
    except Exception:
        return None
    match = re.search(r"bitrate\s+(\d+)", out)
    return int(match.group(1)) if match else None


def _bring_up(iface: str, bitrate: int) -> bool:
    cmd = ["ip", "link", "set", iface, "up", "type", "can", "bitrate", str(bitrate)]
    try:
        if subprocess.run(cmd, capture_output=True, text=True, timeout=5).returncode == 0:
            return _iface_up(iface)
    except Exception:
        pass

    # Passwordless sudo first.
    try:
        if subprocess.run(
            ["sudo", "-n"] + cmd, capture_output=True, text=True, timeout=5
        ).returncode == 0:
            return _iface_up(iface)
    except Exception:
        pass

    # Interactive sudo when running in a terminal.
    if sys.stdin is not None and sys.stdin.isatty():
        print(f"[can] 需要 sudo 权限：{' '.join(cmd)}", flush=True)
        try:
            subprocess.run(["sudo"] + cmd, timeout=120)
            return _iface_up(iface)
        except Exception:
            return False

    print(f"[can] 无法拉起 {iface}；请执行：sudo {' '.join(cmd)}", flush=True)
    return False


def _sniff_ids(iface: str, duration: float = 0.6):
    import can

    ids = set()
    try:
        bus = can.Bus(
            interface="socketcan", channel=iface, receive_own_messages=False
        )
    except Exception:
        return ids
    try:
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.1)
            if msg is not None:
                ids.add(msg.arbitration_id)
    finally:
        bus.shutdown()
    return ids


def ensure_can_buses(
    handle_hint: str = "can_lh",
    arm_hint: str = "can_la",
    bitrate: int = 1_000_000,
    auto_detect: bool = True,
    sniff_seconds: float = 0.6,
):
    """Bring up DOWN CAN interfaces and identify handle vs arm by frame IDs.

    Returns (handle_iface, arm_iface). Raises RuntimeError if the handle or
    the arm cannot be identified. Sends no CAN frames.

    Detection is confined to the workspace side that owns the hints (see
    CAN_PAIRS), and the chosen interfaces must match the USB serials pinned by
    the udev rules. A missing/wrong side therefore fails loudly instead of
    silently driving the other arm.
    """
    ifaces = sorted(
        path.rsplit("/", 1)[-1]
        for path in glob.glob("/sys/class/net/can*")
    )
    if not ifaces:
        raise RuntimeError("没有找到任何 CAN 接口（/sys/class/net/can*）")

    # Migration guard: before the udev rules are installed (or when a rename
    # failed) our adapters still carry the kernel names can0..can3, and saying
    # "handle not found" would hide the real cause. Only adapters whose serial
    # is in the rules count, so an unrelated canN device is not mistaken for a
    # failed rename.
    if handle_hint not in ifaces or arm_hint not in ifaces:
        known_serials = set(_udev_serial_map().values())
        legacy = sorted(
            iface for iface in ifaces
            if re.fullmatch(r"can\d+", iface)
            and (_iface_serial(iface) or "").upper() in known_serials
        )
        if legacy:
            raise RuntimeError(
                f"找不到 {handle_hint}/{arm_hint}，当前接口仍是旧内核名 "
                f"{', '.join(legacy)}。请执行 `sudo tools/install_can_udev.sh`，"
                "把接口固定为 can_lh/can_la/can_ra/can_rh 后重试。"
            )

    scope = next(
        (set(pair) for pair in CAN_PAIRS.values()
         if handle_hint in pair or arm_hint in pair),
        {handle_hint, arm_hint},
    )

    # Only touch the buses of this side: an unrelated adapter must not be
    # brought up or reconfigured just because it is called canN.
    for iface in ifaces:
        if iface in scope and not _iface_up(iface):
            print(f"[can] {iface} 处于 DOWN，正在以 {bitrate} bps 拉起", flush=True)
            _bring_up(iface, bitrate)

    scan = []
    for iface in ifaces:
        up = _iface_up(iface)
        rate = _iface_bitrate(iface)
        if iface in scope:
            ids = _sniff_ids(iface, sniff_seconds) if up else set()
            id_text = (
                "none"
                if not ids
                else ", ".join(f"0x{i:03X}" for i in sorted(ids)[:6])
                + ("..." if len(ids) > 6 else "")
            )
        else:
            ids = set()
            id_text = "非本侧，未监听"
        scan.append((iface, up, rate, ids))
        serial = _iface_serial(iface) if up else None
        print(
            f"[can] {iface}: {'UP' if up else 'DOWN'} "
            f"{rate if rate is not None else '?'} bps "
            f"serial={serial or '?'}  ids={id_text}",
            flush=True,
        )
        if up and rate is not None and rate != bitrate:
            print(
                f"[can] 警告：{iface} 当前是 {rate} bps，期望 {bitrate} bps；"
                "不会自动修改",
                flush=True,
            )

    if not auto_detect:
        for name in (handle_hint, arm_hint):
            if name not in ifaces or not _iface_up(name):
                raise RuntimeError(f"{name} 不存在或未 UP")
        verify_bus_identities((handle_hint, arm_hint))
        return handle_hint, arm_hint

    handle_candidates = [
        iface for iface, up, _rate, ids in scan
        if iface in scope and up and ids & UMA_IDS
    ]
    arm_candidates = [
        iface for iface, up, _rate, ids in scan
        if iface in scope and up and ids & ARM_IDS
    ]

    summary = ", ".join(
        f"{iface}:{'UP' if up else 'DOWN'}:{len(ids)}ids"
        for iface, up, _rate, ids in scan
    )
    scope_text = "/".join(sorted(scope))
    if not handle_candidates:
        raise RuntimeError(
            f"本侧总线（{scope_text}）上没有找到 UMA 示教器帧；"
            f"所有总线：{summary}。请检查示教器供电和 CAN 线，"
            "或确认 --handle-can/--arm-can 是否指到了另一侧。"
        )
    if not arm_candidates:
        raise RuntimeError(
            f"本侧总线（{scope_text}）上没有找到 Piper 机械臂帧；"
            f"所有总线：{summary}。请检查机械臂供电和 CAN 线，"
            "或确认 --handle-can/--arm-can 是否指到了另一侧。"
        )

    handle = handle_hint if handle_hint in handle_candidates else handle_candidates[0]
    arm = arm_hint if arm_hint in arm_candidates else arm_candidates[0]
    if handle == arm:
        raise RuntimeError(
            f"示教器和机械臂的帧都出现在 {handle} 上；"
            "它们必须在不同的 CAN 总线上"
        )
    if handle != handle_hint:
        print(
            f"[can] 自动选择示教器接口：{handle}（请求的是 {handle_hint}）",
            flush=True,
        )
    if arm != arm_hint:
        print(
            f"[can] 自动选择机械臂接口：{arm}（请求的是 {arm_hint}）",
            flush=True,
        )
    verify_bus_identities((handle, arm))
    return handle, arm


class KeyMonitor:
    """Poll UMA key events at ~200 Hz and queue every event.

    A slow control loop must not compare a single state snapshot: the UMA
    state stores only the latest key event, so a second double-click can be
    overwritten before the loop samples it.
    """

    def __init__(self, device, interval: float = 0.005):
        self.device = device
        self.interval = interval
        self._events: queue.Queue = queue.Queue()
        self._stop = threading.Event()
        self._thread = None
        self._prev = None

    def start(self) -> None:
        self._prev = self.device.get_uma_state().key_event_get
        self._thread = threading.Thread(
            target=self._run, name="uma-key-monitor", daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            state = self.device.get_uma_state()
            counter = state.key_event_get
            if counter != self._prev:
                self._prev = counter
                self._events.put(
                    (state.key_event_state.key_id, state.key_event_state.click_type)
                )
            time.sleep(self.interval)

    def get(self):
        try:
            return self._events.get_nowait()
        except queue.Empty:
            return None

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

