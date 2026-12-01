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
            raise TimeoutError(f"no {robot_model} firmware on {can_port}")
        time.sleep(0.2)
        fw = robot.get_firmware()

    version = fw["software_version"]
    try:
        profile = resolve_firmware_profile(robot_model, version)
    except ValueError as exc:
        robot.disconnect()
        raise ValueError(
            f"firmware {version!r} does not match {robot_model}: {exc}"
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
    raise TimeoutError("no joint-angle feedback")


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
        print(f"[can] sudo required: {' '.join(cmd)}", flush=True)
        try:
            subprocess.run(["sudo"] + cmd, timeout=120)
            return _iface_up(iface)
        except Exception:
            return False

    print(f"[can] cannot bring up {iface}; run: sudo {' '.join(cmd)}", flush=True)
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
    handle_hint: str = "can0",
    arm_hint: str = "can1",
    bitrate: int = 1_000_000,
    auto_detect: bool = True,
    sniff_seconds: float = 0.6,
):
    """Bring up DOWN CAN interfaces and identify handle vs arm by frame IDs.

    Returns (handle_iface, arm_iface). Raises RuntimeError if the handle or
    the arm cannot be identified. Sends no CAN frames.
    """
    ifaces = sorted(
        path.rsplit("/", 1)[-1]
        for path in glob.glob("/sys/class/net/can*")
    )
    if not ifaces:
        raise RuntimeError("no CAN interfaces found (/sys/class/net/can*)")

    for iface in ifaces:
        if not _iface_up(iface):
            print(f"[can] {iface} is DOWN; bringing up at {bitrate} bps", flush=True)
            _bring_up(iface, bitrate)

    scan = []
    for iface in ifaces:
        up = _iface_up(iface)
        rate = _iface_bitrate(iface)
        ids = _sniff_ids(iface, sniff_seconds) if up else set()
        scan.append((iface, up, rate, ids))
        id_text = (
            "none"
            if not ids
            else ", ".join(f"0x{i:03X}" for i in sorted(ids)[:6])
            + ("..." if len(ids) > 6 else "")
        )
        print(
            f"[can] {iface}: {'UP' if up else 'DOWN'} "
            f"{rate if rate is not None else '?'} bps  ids={id_text}",
            flush=True,
        )
        if up and rate is not None and rate != bitrate:
            print(
                f"[can] warning: {iface} is at {rate} bps, expected {bitrate}; "
                "not changed automatically",
                flush=True,
            )

    if not auto_detect:
        for name in (handle_hint, arm_hint):
            if name not in ifaces or not _iface_up(name):
                raise RuntimeError(f"{name} is not available or not UP")
        return handle_hint, arm_hint

    handle_candidates = [
        iface for iface, up, _rate, ids in scan if up and ids & UMA_IDS
    ]
    arm_candidates = [
        iface for iface, up, _rate, ids in scan if up and ids & ARM_IDS
    ]

    summary = ", ".join(
        f"{iface}:{'UP' if up else 'DOWN'}:{len(ids)}ids"
        for iface, up, _rate, ids in scan
    )
    if not handle_candidates:
        raise RuntimeError(
            "no UMA handle frames found on any CAN interface "
            f"({summary}). Check handle power, its CAN cable, and that the "
            "handle adapter is on the handle bus."
        )
    if not arm_candidates:
        raise RuntimeError(
            "no Piper arm frames found on any CAN interface "
            f"({summary}). Check arm power and its CAN cable."
        )

    handle = handle_hint if handle_hint in handle_candidates else handle_candidates[0]
    arm = arm_hint if arm_hint in arm_candidates else arm_candidates[0]
    if handle == arm:
        raise RuntimeError(
            f"handle and arm frames both appear on {handle}; "
            "they must be on separate buses"
        )
    if handle != handle_hint:
        print(
            f"[can] handle auto-selected: {handle} (requested {handle_hint})",
            flush=True,
        )
    if arm != arm_hint:
        print(
            f"[can] arm auto-selected: {arm} (requested {arm_hint})",
            flush=True,
        )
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

