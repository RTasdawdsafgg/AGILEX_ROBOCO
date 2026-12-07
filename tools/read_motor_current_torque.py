#!/usr/bin/env python3
"""与 teleop_piperx.py --live 并行运行的电机电流/力矩监视器（被动只读）。

直接打开 SocketCAN 套接字，只接收 0x251~0x256 六个关节的高速反馈帧
（由内核 CAN_RAW_FILTER 过滤），不建立 pyAgxArm 会话，也不发送任何帧：

  - 不使能、不发运动/模式/速度指令、不请求固件；
  - 不占用总线、不与 teleop 抢帧（SocketCAN 每个套接字都会收到一份副本）；
  - 不拉起、不关闭、不重配 CAN 接口；接口必须是 UP（先启动 teleop 即可）。

torque 与 SDK 的 get_motor_states() 一致：current × k × b × c。
系数取自 pyAgxArm.api.constants，默认机型 piper_x。

用法：
    uv run python tools/read_motor_current_torque.py
    uv run python tools/read_motor_current_torque.py --sides left
    uv run python tools/read_motor_current_torque.py --can can_ra --once
    uv run python tools/read_motor_current_torque.py --hz 5 --seconds 30
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time
from pathlib import Path

import can
from pyAgxArm.api.constants import (
    ROBOT_JOINT_TORQUE_B,
    ROBOT_JOINT_TORQUE_C,
    ROBOT_JOINT_TORQUE_K,
)

SIDES = {"left": "can_la", "right": "can_ra"}
JOINTS = range(1, 7)
CAN_ID_BASE = 0x251
RULES = Path(__file__).resolve().parent / "udev/80-agilex-can.rules"

# 只让内核把这 6 个 ID 的帧交给本进程，其他帧（遥操作指令、整臂状态等）直接丢弃。
CAN_FILTERS = [
    {"can_id": CAN_ID_BASE + joint - 1, "can_mask": 0x7FF, "extended": False}
    for joint in JOINTS
]

# 单个套接字每周期最多排空多少帧，避免极端情况下占住 CPU。
MAX_DRAIN = 8192
# 超过这么久没更新就认为该关节反馈中断，显示 --。
STALE_AFTER = 1.0


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--sides", choices=("both", "left", "right"), default="both",
                   help="监听哪一侧，默认 both")
    p.add_argument("--can", default=None,
                   help="只监听指定 CAN 接口，忽略 --sides")
    p.add_argument("--model", default="piper_x",
                   choices=("piper", "piper_h", "piper_l", "piper_x"),
                   help="力矩系数对应的机型，默认 piper_x")
    p.add_argument("--hz", type=float, default=5.0,
                   help="刷新频率（Hz），默认 5；只影响显示，不影响采集")
    p.add_argument("--once", action="store_true",
                   help="打印一次快照后退出")
    p.add_argument("--seconds", type=float, default=0.0,
                   help="运行多少秒后退出，0 表示一直运行到 Ctrl-C")
    return p.parse_args()


# --------------------------------------------------------------------------- #
# 接口检查（只读，绝不拉起或重配）
# --------------------------------------------------------------------------- #
def iface_up(name):
    try:
        with open(f"/sys/class/net/{name}/flags") as fh:
            flags = int(fh.read().strip(), 16)
    except OSError:
        return False
    return bool(flags & 1)


def udev_serials():
    try:
        text = RULES.read_text(encoding="utf-8").replace("\\\n", " ")
    except OSError:
        return {}
    return {
        name: serial.upper()
        for serial, name in re.findall(
            r'ATTRS\{serial\}=="([0-9A-Fa-f]+)"[^#\n]*?NAME="([^"]+)"', text
        )
    }


def iface_serial(name):
    try:
        out = subprocess.run(
            ["udevadm", "info", "--query=property",
             "--path=/sys/class/net/" + name],
            capture_output=True, text=True, timeout=3,
        ).stdout
    except Exception:
        return None
    match = re.search(r"^ID_SERIAL_SHORT=(\S+)", out, re.MULTILINE)
    return match.group(1).upper() if match else None


def check_iface(name, expected):
    if not Path(f"/sys/class/net/{name}").exists():
        raise RuntimeError(f"找不到 CAN 接口 {name}")
    want = expected.get(name)
    got = iface_serial(name)
    if want is not None and got != want:
        raise RuntimeError(
            f"{name} 的 USB 序列号 {got} 与 udev 规则绑定的 {want} 不符"
        )
    if not iface_up(name):
        raise RuntimeError(
            f"{name} 未 UP；本脚本不会拉起接口，请先启动 teleop_piperx.py"
        )


# --------------------------------------------------------------------------- #
# 被动读取
# --------------------------------------------------------------------------- #
def open_bus(name):
    return can.Bus(
        interface="socketcan",
        channel=name,
        can_filters=CAN_FILTERS,
        receive_own_messages=False,
    )


def decode_high_spd(data):
    """解析 0x251~0x256：velocity/current 为 int16，position 为 int32，大端。"""
    velocity = int.from_bytes(data[0:2], "big", signed=True) * 1e-3
    current = int.from_bytes(data[2:4], "big", signed=True) * 1e-3
    position = int.from_bytes(data[4:8], "big", signed=True) * 1e-3
    return velocity, current, position


def drain(bus, state, torque_scale, now):
    """排空套接字里已到达的帧，只保留每个关节的最新值。"""
    for _ in range(MAX_DRAIN):
        msg = bus.recv(0)
        if msg is None:
            return
        if msg.is_error_frame or msg.is_remote_frame:
            continue
        joint = msg.arbitration_id - (CAN_ID_BASE - 1)
        if not (1 <= joint <= 6) or len(msg.data) < 8:
            continue
        _, current, _ = decode_high_spd(msg.data)
        state[joint] = (
            current,
            current * torque_scale[joint - 1],
            now,
        )


def format_table(arms, snapshot, when):
    head = [f"{'joint':<7}"]
    for name, _ in arms:
        head.append(f"{name + ' I(A)':>14}")
        head.append(f"{name + ' T(N·m)':>14}")
    lines = [when, "".join(head)]

    for joint in JOINTS:
        row = [f"J{joint:<6}"]
        for name, _ in arms:
            value = snapshot.get(name, {}).get(joint)
            if value is None:
                current, torque = "--", "--"
            else:
                current, torque = f"{value[0]:+.3f}", f"{value[1]:+.3f}"
            row.append(f"{current:>14}")
            row.append(f"{torque:>14}")
        lines.append("".join(row))
    return lines


def collect(arms, scales, now):
    snapshot = {}
    for name, bus in arms:
        state = scales[name]["state"]
        drain(bus, state, scales[name]["scale"], now)
        snapshot[name] = {
            joint: (value[0], value[1])
            for joint, value in state.items()
            if now - value[2] <= STALE_AFTER
        }
    return snapshot


def stamp():
    now = time.time()
    return (time.strftime("%H:%M:%S", time.localtime(now))
            + f".{int(now * 1000) % 1000:03d}")


def print_block(arms, snapshot, when, tty, drawn):
    lines = format_table(arms, snapshot, when)
    if tty:
        if drawn:
            sys.stdout.write(f"\x1b[{drawn}A")
        sys.stdout.write("\r" + "\n".join(lines) + "\n")
        sys.stdout.write("\x1b[J")
    else:
        print("\n".join(lines), flush=True)
    sys.stdout.flush()
    return len(lines)


def main():
    args = parse_args()
    if args.hz <= 0:
        print("[!] --hz 必须大于 0", file=sys.stderr)
        return 2
    if args.seconds < 0:
        print("[!] --seconds 不能为负", file=sys.stderr)
        return 2

    if args.can:
        names = [args.can]
    else:
        names = [
            SIDES[side]
            for side in ("left", "right")
            if args.sides in ("both", side)
        ]

    torque_scale = [
        k * b * c
        for k, b, c in zip(
            ROBOT_JOINT_TORQUE_K[args.model],
            ROBOT_JOINT_TORQUE_B[args.model],
            ROBOT_JOINT_TORQUE_C[args.model],
        )
    ]

    print("被动只读：不建 SDK 会话、不发帧、不拉起接口。")
    print("torque = current × k × b × c，是估算值，不是力矩传感器。")

    expected = udev_serials()
    if not expected:
        print("[can] 警告：找不到 udev 规则，跳过序列号核对", flush=True)

    arms = []
    scales = {}
    try:
        for name in names:
            try:
                check_iface(name, expected)
                bus = open_bus(name)
            except Exception as exc:
                print(f"[!] {name} 打开失败：{exc}", file=sys.stderr, flush=True)
                continue
            arms.append((name, bus))
            scales[name] = {"state": {}, "scale": torque_scale}
            print(f"[{name}] 已打开（只接收 0x251~0x256）", flush=True)
    except Exception:
        for _, bus in arms:
            try:
                bus.shutdown()
            except Exception:
                pass
        raise

    if not arms:
        return 1

    try:
        if args.once:
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                now = time.monotonic()
                snapshot = collect(arms, scales, now)
                if all(len(state) == len(list(JOINTS))
                       for state in (scales[n]["state"] for n, _ in arms)):
                    break
                time.sleep(0.02)
            print_block(arms, collect(arms, scales, time.monotonic()),
                        stamp(), False, 0)
            return 0

        period = 1.0 / args.hz
        start = time.monotonic()
        tty = sys.stdout.isatty()
        drawn = 0
        while True:
            tick = time.monotonic()
            snapshot = collect(arms, scales, tick)
            drawn = print_block(arms, snapshot, stamp(), tty, drawn)

            if args.seconds and time.monotonic() - start >= args.seconds:
                return 0
            time.sleep(max(0.0, period - (time.monotonic() - tick)))
    except KeyboardInterrupt:
        print()
        return 0
    finally:
        for _, bus in arms:
            try:
                bus.shutdown()
            except Exception:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
