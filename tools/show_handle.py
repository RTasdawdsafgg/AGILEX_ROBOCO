#!/usr/bin/env python3
"""UMA 示教器只读观察器：3 编码器 + IMU -> J1..J6。

J1..J3 = 三个编码器相对启动锚点的增量（度）
J4..J6 = IMU 相对启动锚点的 ZYX RPY（度），再经安装旋转和符号调整

旋转换算全部调用 pyAgxArm.utiles.tf：
    quat_to_euler() / rpy_to_rot() / rot_to_rpy()
脚本只负责读 UMA_SDK 状态、做相对旋转的矩阵乘法和终端显示。

只读：不使能、不发送任何运动指令。CAN 接口需已 UP（默认 1 Mbps）。

用法：
    uv run python tools/show_handle.py
    uv run python tools/show_handle.py can_lh --rate 20
    uv run python tools/show_handle.py --once
    # 左臂常用的一组映射参数（按实际手感和符号再微调）：
    uv run python tools/show_handle.py --enc-signs -1,1,-1 \
        --imu-signs -1,-1,1 --imu-mount 0,0,90

交互键：r = 重新锚点，q / ESC = 退出
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import termios
import time
import tty

import numpy as np

from pyAgxArm.utiles.tf import quat_to_euler, rot_to_rpy, rpy_to_rot
from uma_sdk import UmaBase

ENC = (1, 2, 3)


def parse_args():
    p = argparse.ArgumentParser(
        description="只读显示 UMA 示教器的编码器/IMU 和对应的 J1..J6",
    )
    p.add_argument("channel", nargs="?", default="can_lh",
                   help="示教器 CAN 接口，默认 can_lh")
    p.add_argument("--rate", type=float, default=10.0,
                   help="显示刷新率 Hz，默认 10")
    p.add_argument("--once", action="store_true",
                   help="等待数据后打印一次快照并退出")
    p.add_argument("--enc-signs", default="1,1,1",
                   help="E1,E2,E3 -> J1,J2,J3 符号，默认 1,1,1")
    p.add_argument("--imu-signs", default="1,1,1",
                   help="IMU roll,pitch,yaw -> J4,J5,J6 符号，默认 1,1,1")
    p.add_argument("--imu-mount", default="0,0,0",
                   help="IMU -> 工具系的安装旋转 R,P,Y（度），默认 0,0,0；"
                        "roll/pitch 互换可用 0,0,90 或 0,0,-90")
    return p.parse_args()


def parse3(text, label):
    try:
        values = tuple(float(v) for v in text.split(","))
    except ValueError:
        raise SystemExit(f"{label} 需要 3 个逗号分隔的数")
    if len(values) != 3:
        raise SystemExit(f"{label} 需要 3 个数")
    return values


def handle_ready(state):
    if not all(state.mt_sensor_get[i] > 0 for i in ENC):
        return False
    if state.imu_orientation_get <= 0:
        return False
    o = state.imu_orientation_state
    return o.w * o.w + o.x * o.x + o.y * o.y + o.z * o.z > 0.01


def rot_from_state(state):
    """IMU 四元数 -> 旋转矩阵，使用 pyAgxArm 的 ZYX 旋转工具。"""
    o = state.imu_orientation_state
    roll, pitch, yaw = quat_to_euler([o.x, o.y, o.z, o.w])
    return np.asarray(rpy_to_rot(roll, pitch, yaw), dtype=float)


def compute(state, enc0, R0, enc_signs, imu_signs, mount_R):
    enc = [state.mt_sensor_states[i].angle_deg for i in ENC]
    d_enc = [enc[i] - enc0[i] for i in range(3)]
    j123 = [enc_signs[i] * d_enc[i] for i in range(3)]

    R_rel = R0.T @ rot_from_state(state)
    R_rel = mount_R.T @ R_rel @ mount_R
    rpy = [math.degrees(v) for v in rot_to_rpy(R_rel.tolist())]
    j456 = [imu_signs[i] * rpy[i] for i in range(3)]
    return enc, j123, rpy, j456


def lines_for(state, hz, enc, j123, rpy, j456, args, interactive):
    key = state.key_event_state
    out = [
        f" UMA -> J1..J6   {args.channel}   {hz:5.1f} Hz",
        f" Enc  E1 {enc[0]:+8.2f}  E2 {enc[1]:+8.2f}  E3 {enc[2]:+8.2f}  deg",
        f" IMU  roll {rpy[0]:+7.2f}  pitch {rpy[1]:+7.2f}  "
        f"yaw {rpy[2]:+7.2f}  deg (rel)",
        f" Jnt  J1 {j123[0]:+7.2f}  J2 {j123[1]:+7.2f}  J3 {j123[2]:+7.2f}  "
        f"J4 {j456[0]:+7.2f}  J5 {j456[1]:+7.2f}  J6 {j456[2]:+7.2f}  deg",
        f" Grip {state.handle_state.trigger:3d}%   "
        f"Key 0x{key.key_id:02X}/{key.click_type}",
        f" enc_signs={args.enc_signs}  imu_signs={args.imu_signs}  "
        f"imu_mount={args.imu_mount}",
    ]
    if interactive:
        out.append(" [r] re-anchor   [q/ESC] quit")
    return out


def draw(lines, is_tty):
    if is_tty:
        sys.stdout.write(
            "\033[H" + "\n".join(line + "\033[K" for line in lines) + "\033[J"
        )
    else:
        print("\n".join(lines), flush=True)
    sys.stdout.flush()


def main():
    args = parse_args()
    enc_signs = parse3(args.enc_signs, "--enc-signs")
    imu_signs = parse3(args.imu_signs, "--imu-signs")
    mount = parse3(args.imu_mount, "--imu-mount")
    mount_R = np.asarray(
        rpy_to_rot(*[math.radians(v) for v in mount]), dtype=float
    )

    try:
        device = UmaBase.open(args.channel)
    except Exception as exc:
        raise SystemExit(
            f"无法打开 {args.channel}: {exc}\n"
            "检查 USB-CAN 是否插好、接口是否 UP、波特率是否为 1 Mbps。"
        )

    is_tty = sys.stdout.isatty()
    fd = None if args.once else (
        sys.stdin.fileno() if sys.stdin.isatty() else None
    )
    saved_attr = None
    try:
        if fd is not None:
            saved_attr = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        if is_tty:
            sys.stdout.write("\033[?25l")
            sys.stdout.flush()

        enc0 = None
        R0 = None
        last_cnt = None
        last_time = time.monotonic()
        hz = 0.0
        last_draw = 0.0
        start = time.monotonic()
        period = 1.0 / max(0.5, args.rate)
        if not is_tty:
            period = max(period, 1.0)

        while True:
            now = time.monotonic()
            state = device.get_uma_state()

            if fd is not None:
                ready, _, _ = select.select([fd], [], [], 0)
                if ready:
                    key = os.read(fd, 1)
                    if key in (b"q", b"\x1b"):
                        break
                    if key == b"r":
                        enc0 = None
                        R0 = None

            if not handle_ready(state):
                if args.once:
                    if now - start > 5.0:
                        print("没有收到手柄数据（检查 CAN 接口、供电和波特率）")
                        return 2
                    time.sleep(0.02)
                    continue
                if now - last_draw >= 0.2:
                    draw([f" UMA -> J1..J6   {args.channel}   waiting ..."],
                         is_tty)
                    last_draw = now
                time.sleep(0.02)
                continue

            if enc0 is None:
                enc0 = [state.mt_sensor_states[i].angle_deg for i in ENC]
                R0 = rot_from_state(state)
                last_cnt = None

            count = state.mt_sensor_get[1]
            dt = now - last_time
            if dt > 0.2:
                if last_cnt is not None:
                    hz = ((count - last_cnt) % state.loop_len) / dt
                last_cnt = count
                last_time = now

            enc, j123, rpy, j456 = compute(
                state, enc0, R0, enc_signs, imu_signs, mount_R
            )

            if args.once:
                print("\n".join(
                    lines_for(state, hz, enc, j123, rpy, j456, args, False)
                ))
                return 0

            if now - last_draw >= period:
                draw(
                    lines_for(state, hz, enc, j123, rpy, j456, args,
                              fd is not None),
                    is_tty,
                )
                last_draw = now

            time.sleep(0.01)

    except KeyboardInterrupt:
        pass
    finally:
        if is_tty:
            sys.stdout.write("\033[?25h\033[J\n")
            sys.stdout.flush()
        if fd is not None and saved_attr is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved_attr)
        device.disconnect()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
