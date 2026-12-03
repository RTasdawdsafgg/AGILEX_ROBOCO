#!/usr/bin/env python3
"""Piper X 失能（释放电机），独立脚本。

默认 dry-run，只打印当前关节角和使能状态；加 --yes 才真正发送失能命令。
失能会释放电机，机械臂会因重力下沉，执行前先支撑好或确认放置在稳妥位置。

用法：
    uv run python tools/disable_piperx.py
    uv run python tools/disable_piperx.py --yes
    uv run python tools/disable_piperx.py --sides left --yes
    uv run python tools/disable_piperx.py --can can_la --yes
"""

from __future__ import annotations

import argparse
import math
import re
import subprocess
import sys
import time
from pathlib import Path

from pyAgxArm import (
    AgxArmFactory,
    create_agx_arm_config,
    resolve_firmware_profile,
)

SIDES = {"left": "can_la", "right": "can_ra"}
BITRATE = 1_000_000
RULES = Path(__file__).resolve().parent / "udev/80-agilex-can.rules"


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--sides", choices=("both", "left", "right"), default="both",
                   help="失能哪一侧，默认 both")
    p.add_argument("--can", default=None,
                   help="只操作指定 CAN 接口，忽略 --sides")
    p.add_argument("--yes", action="store_true",
                   help="真正发送失能命令；不加时只读")
    p.add_argument("--timeout", type=float, default=5.0,
                   help="单臂失能确认超时（秒），默认 5")
    return p.parse_args()


def iface_up(name):
    try:
        with open(f"/sys/class/net/{name}/flags") as fh:
            flags = int(fh.read().strip(), 16)
    except OSError:
        return False
    return bool(flags & 1)


def bring_up(name):
    cmd = ["ip", "link", "set", name, "up", "type", "can",
           "bitrate", str(BITRATE)]
    for prefix in (["sudo", "-n"], []):
        try:
            ret = subprocess.run(prefix + cmd, capture_output=True,
                                 text=True, timeout=5).returncode
        except Exception:
            continue
        if ret == 0 and iface_up(name):
            return True
    if sys.stdin.isatty():
        print(f"[can] 需要 sudo：{' '.join(cmd)}", flush=True)
        try:
            subprocess.run(["sudo"] + cmd, timeout=120)
        except Exception:
            return False
        return iface_up(name)
    return False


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


def ensure_can(name, expected):
    if not Path(f"/sys/class/net/{name}").exists():
        raise RuntimeError(
            f"找不到 CAN 接口 {name}；检查 USB-CAN，"
            "必要时执行 sudo tools/install_can_udev.sh"
        )
    want = expected.get(name)
    got = iface_serial(name)
    if want is not None and got != want:
        raise RuntimeError(
            f"{name} 的 USB 序列号 {got} 与 udev 规则绑定的 {want} 不符"
        )
    if not iface_up(name):
        print(f"[can] {name} DOWN，正在拉起", flush=True)
        if not bring_up(name):
            raise RuntimeError(
                f"无法拉起 {name}；请执行 "
                "sudo ip link set {name} up type can bitrate 1000000"
            )


def open_arm(channel):
    cfg = create_agx_arm_config(
        robot="piper_x", interface="socketcan", channel=channel
    )
    arm = AgxArmFactory.create_arm(cfg)
    arm.connect()
    deadline = time.monotonic() + 15.0
    fw = arm.get_firmware()
    while fw is None:
        if time.monotonic() > deadline:
            arm.disconnect()
            raise TimeoutError(f"{channel} 没有收到固件信息")
        time.sleep(0.2)
        fw = arm.get_firmware()
    profile = resolve_firmware_profile("piper_x", fw["software_version"])
    arm.disconnect()

    cfg = create_agx_arm_config(
        robot="piper_x",
        firmeware_version=profile,
        interface="socketcan",
        channel=channel,
    )
    arm = AgxArmFactory.create_arm(cfg)
    arm.connect()
    return arm, fw["software_version"], profile


def read_q(arm, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ja = arm.get_joint_angles()
        if ja is not None and len(ja.msg) > 0:
            return [float(v) for v in ja.msg]
        time.sleep(0.01)
    return None


def disable_arm(arm, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if arm.disable():
                return True
        except Exception:
            pass
        time.sleep(0.05)
    try:
        return not any(arm.get_joints_enable_status_list())
    except Exception:
        return False


def motor_text(enables):
    if enables is None:
        return "无使能状态反馈"
    return "[" + ", ".join("on" if v else "off" for v in enables) + "]"


def disable_one(name, args, expected):
    print(f"\n[{name}]", flush=True)
    try:
        ensure_can(name, expected)
        arm, version, profile = open_arm(name)
    except Exception as exc:
        print(f"[!] {name} 连接失败：{exc}", file=sys.stderr)
        return False

    try:
        print(f"firmware: {version}  profile={profile}")
        q = read_q(arm)
        if q is None:
            print("angles  : 没有关节角反馈")
        else:
            print(
                "angles  : "
                + "  ".join(
                    f"J{i + 1}={math.degrees(v):+.3f}" for i, v in enumerate(q)
                )
                + " deg"
            )

        try:
            before = arm.get_joints_enable_status_list()
        except Exception:
            before = None
        print(f"motors  : {motor_text(before)}")

        if before is not None and not any(before):
            print("已失能，无需操作")
            return True

        if not args.yes:
            print("dry-run：未发送失能命令；加 --yes 执行")
            return True

        print("发送失能...", flush=True)
        ok = disable_arm(arm, args.timeout)
        time.sleep(0.5)
        try:
            after = arm.get_joints_enable_status_list()
        except Exception:
            after = None
        print(f"motors  : {motor_text(after)}")
        if after is not None:
            if any(after):
                print("[!] 仍有电机报告使能", file=sys.stderr)
                return False
            return True
        return ok
    finally:
        try:
            arm.disconnect()
        except Exception:
            pass


def main():
    args = parse_args()
    if args.can:
        names = [args.can]
    else:
        names = [
            SIDES[side]
            for side in ("left", "right")
            if args.sides in ("both", side)
        ]

    print("失能会释放电机；请先支撑机械臂或确认已放置稳妥。")
    if not args.yes:
        print("当前是 dry-run，只读状态。")

    expected = udev_serials()
    if not expected:
        print("[can] 警告：找不到 udev 规则，跳过序列号核对", flush=True)

    results = [disable_one(name, args, expected) for name in names]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
