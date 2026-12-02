#!/usr/bin/env python3
"""UMA 双手柄 -> 双 Piper X 遥操作（会驱动真机）。

CAN 约定（均可用参数覆盖）：
    can_lh = 左示教器，can_rh = 右示教器
    can_la = 左机械臂，can_ra = 右机械臂

映射（直接关节增量，不做 IK）：
    E1/E2/E3 的增量      -> J1/J2/J3
    IMU 相对姿态          -> J4/J5/J6
    --imu-math rotvec（默认）：先把 IMU 增量旋转到工具系，再取旋转向量
        （so3_log），按分量加到 J4-J6；没有欧拉角奇异点，跨 ±90° 不跳变。
        安装旋转默认 --*-imu-mount 0,0,0（不做轴向重排）。
    --imu-math euler：旧的 RPY 增量直接加到 J4-J6，接近 pitch ±90° 会跳。
    左右手柄/机械臂方向不同，符号默认值见 --left-enc-signs 等参数。

流程：
    1. 按报文 ID 核对 4 条 CAN 的角色（只收不发）
    2. 连接两个示教器和两条机械臂，读取固件与当前关节角
    3. 打印检查清单，输入 go 确认
    4. 两侧同时使能、以 10% 速度缓慢回零
    5. 以回零位为锚点进入跟随

安全行为：
    - 速度硬上限 10%（set_speed_percent + 软件逐周期限幅）
    - 双击该侧内键 = 停止并使能该侧电机；再双击 = 使能并以当前姿态重新锚定（不重复回零）
    - ESC / Ctrl-C 退出时只停止发送，保持使能并停在最后姿态
    - 任一侧机械臂反馈丢失 / move_js 失败 / 使能失败 -> 两侧一起停止并失能

运行：
    uv run python tools/teleop_piperx.py            # 真机，需输入 go
    uv run python tools/teleop_piperx.py --dry-run  # 只计算和显示，不使能、不发送
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import select
import shutil
import signal
import sys
import termios
import time
import tty

import numpy as np

from pyAgxArm.api.constants import ROBOT_JOINT_LIMIT_PRESET
from uma_sdk import UmaBase

# 复用仓库里已有的连接/按键/显示辅助，不重复造轮子。
# _iface_* / _sniff_ids 是 piper_common 内部的 CAN 辅助，这里直接复用以支持 4 条总线。
from piper_common import (
    ARM_IDS,
    UMA_IDS,
    KeyMonitor,
    _bring_up,
    _iface_bitrate,
    _iface_up,
    _sniff_ids,
    open_piper,
    read_arm_q,
    read_arm_q_or_none,
)
from show_handle import Screen, mmss, paint
from uma_piperx_map import quat_to_rot, rot_to_rpy, rpy_to_rot, so3_log

SPEED_CAP = 10
ENC_IDX = (1, 2, 3)
DOUBLE_CLICK = 2
INNER_KEY = {"left": 0x02, "right": 0x01}
GREEN = "\x1b[32m"
RED = "\x1b[31m"
YELLOW = "\x1b[33m"
DIM = "\x1b[2m"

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


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def _join_negative_values(argv):
    """把 `--left-enc-signs -1,1,-1` 改成 `--left-enc-signs=-1,1,-1`。"""
    flags = {
        "--left-enc-signs",
        "--right-enc-signs",
        "--left-imu-signs",
        "--right-imu-signs",
        "--left-imu-mount",
        "--right-imu-mount",
    }
    out = []
    i = 0
    while i < len(argv):
        if argv[i] in flags and i + 1 < len(argv) and argv[i + 1].startswith("-"):
            out.append(f"{argv[i]}={argv[i + 1]}")
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


def parse_args(argv=None):
    argv = _join_negative_values(sys.argv[1:] if argv is None else argv)
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--left-handle", default="can_lh", help="左示教器 CAN，默认 can_lh")
    p.add_argument("--right-handle", default="can_rh", help="右示教器 CAN，默认 can_rh")
    p.add_argument("--left-arm", default="can_la", help="左机械臂 CAN，默认 can_la")
    p.add_argument("--right-arm", default="can_ra", help="右机械臂 CAN，默认 can_ra")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--bitrate", type=int, default=1_000_000, help="CAN 波特率")
    p.add_argument("--speed", type=int, default=SPEED_CAP,
                   help=f"速度百分比，默认且上限 {SPEED_CAP}")
    p.add_argument("--hz", type=float, default=50.0, help="控制频率 Hz，默认 50")

    p.add_argument("--left-enc-signs", default="-1,1,-1",
                   help="左 E1,E2,E3 -> J1,J2,J3 符号，默认 -1,1,-1")
    p.add_argument("--right-enc-signs", default="-1,-1,1",
                   help="右 E1,E2,E3 -> J1,J2,J3 符号，默认 -1,-1,1")
    p.add_argument("--left-imu-signs", default="-1,-1,1",
                   help="左 IMU roll,pitch,yaw -> J4,J5,J6 符号，默认 -1,-1,1")
    p.add_argument("--right-imu-signs", default="-1,-1,1",
                   help="右 IMU roll,pitch,yaw -> J4,J5,J6 符号，默认 -1,-1,1")
    p.add_argument("--imu-math", choices=("rotvec", "euler"), default="rotvec",
                   help="rotvec：IMU 增量在工具系取旋转向量，无欧拉奇异（默认）；"
                        "euler：旧的 RPY 增量")
    p.add_argument("--left-imu-mount", default="0,0,0",
                   help="左 IMU 安装旋转 R,P,Y（度），默认 0,0,0（不旋转）；"
                        "0,0,90 会把 roll/pitch 互换，90,0,90 是循环置换")
    p.add_argument("--right-imu-mount", default="0,0,0",
                   help="右 IMU 安装旋转 R,P,Y（度），默认 0,0,0（不旋转）；"
                        "0,0,90 会把 roll/pitch 互换，90,0,90 是循环置换")
    p.add_argument("--left-imu-mount-invert", action="store_true",
                   help="左安装旋转反向（Rm·Δ·Rmᵀ 而不是 Rmᵀ·Δ·Rm）")
    p.add_argument("--right-imu-mount-invert", action="store_true",
                   help="右安装旋转反向（Rm·Δ·Rmᵀ 而不是 Rmᵀ·Δ·Rm）")

    p.add_argument("--max-step", type=float, default=0.02,
                   help="每周期最大关节增量 rad，默认 0.02")
    p.add_argument("--max-follow", type=float, default=0.3,
                   help="指令与反馈最大偏差 rad，默认 0.3")
    p.add_argument("--smooth-tau", type=float, default=0.12,
                   help="编码器 EMA 时间常数 s，默认 0.12")
    p.add_argument("--deadband", type=float, default=0.05,
                   help="编码器死区 度，默认 0.05")
    p.add_argument("--imu-tau", type=float, default=0.08,
                   help="IMU EMA 时间常数 s，默认 0.08")
    p.add_argument("--imu-deadband", type=float, default=0.2,
                   help="IMU 死区 度，默认 0.2")

    p.add_argument("--no-home", action="store_true", help="跳过启动回零")
    p.add_argument("--home-vel", type=float, default=0.2,
                   help="回零速度 rad/s，默认 0.2")
    p.add_argument("--home-tol-deg", type=float, default=0.5,
                   help="回零到位阈值 度，默认 0.5")
    p.add_argument("--home-timeout", type=float, default=120.0,
                   help="回零超时 s，默认 120")

    p.add_argument("--no-gripper", action="store_true", help="不初始化、不控制夹爪")
    p.add_argument("--gripper-max", type=float, default=0.1,
                   help="扳机松开时开口 m，默认 0.1")
    p.add_argument("--gripper-min", type=float, default=0.0,
                   help="扳机按到底时开口 m，默认 0")
    p.add_argument("--gripper-force", type=float, default=1.0,
                   help="夹持力 N，默认 1.0")
    p.add_argument("--gripper-speed", type=float, default=0.5,
                   help="夹爪软件限速 m/s，默认 0.5")
    p.add_argument("--gripper-invert", action="store_true",
                   help="反转扳机方向（按下=张开）")

    p.add_argument("--double-window", type=float, default=0.45,
                   help="两次单击在此时间内也算双击 s，默认 0.45")
    p.add_argument("--dry-run", action="store_true",
                   help="只计算和显示，不使能、不发送")
    p.add_argument("--yes", action="store_true", help="跳过 go 确认")
    p.add_argument("--disable-on-exit", action="store_true",
                   help="正常退出时撤销使能（默认保持使能）")
    p.add_argument("--no-color", action="store_true")
    return p.parse_args(argv)


def parse_signs(text, label):
    try:
        values = tuple(float(v) for v in text.split(","))
    except ValueError:
        raise SystemExit(f"[!] {label} 需要 3 个逗号分隔的数")
    if len(values) != 3 or any(v not in (-1.0, 0.0, 1.0) for v in values):
        raise SystemExit(f"[!] {label} 只能取 -1/0/1，例如 -1,1,-1")
    return values


def parse_mount(text, label):
    try:
        values = tuple(float(v) for v in text.split(","))
    except ValueError:
        raise SystemExit(f"[!] {label} 需要 3 个逗号分隔的角度")
    if len(values) != 3:
        raise SystemExit(f"[!] {label} 需要 3 个逗号分隔的角度")
    return values


# --------------------------------------------------------------------------- #
# 小工具
# --------------------------------------------------------------------------- #
def clamp(value, low, high):
    return max(low, min(high, value))


def wrap_to_pi(value):
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def handle_enc_ready(state):
    return all(state.mt_sensor_get[i] > 0 for i in ENC_IDX)


def handle_imu_ready(state):
    o = state.imu_orientation_state
    norm = math.sqrt(o.w * o.w + o.x * o.x + o.y * o.y + o.z * o.z)
    return state.imu_orientation_get > 0 and norm > 0.1


def handle_ready(state):
    return handle_enc_ready(state) and handle_imu_ready(state)


def handle_e(state):
    return [state.mt_sensor_states[i].angle_rad for i in ENC_IDX]


def imu_rotation(state):
    o = state.imu_orientation_state
    return quat_to_rot(o.w, o.x, o.y, o.z)


def mount_conjugate(R, mount_rpy_deg, invert=False):
    """Rotate an IMU delta into the tool/wrist frame.

    Default direction matches teleop_piperx_dual.py (Rmᵀ·R·Rm); pass
    invert=True for the opposite mount convention (Rm·R·Rmᵀ).
    """
    Rm = rpy_to_rot(*[math.radians(v) for v in mount_rpy_deg])
    if invert:
        return Rm @ R @ Rm.T
    return Rm.T @ R @ Rm


def joint_limits(robot):
    table = ROBOT_JOINT_LIMIT_PRESET[robot]
    lo = [table[f"joint{i}"][0] for i in range(1, 7)]
    hi = [table[f"joint{i}"][1] for i in range(1, 7)]
    return lo, hi


def fmt_q(q):
    if q is None:
        return "waiting"
    return " ".join(f"{math.degrees(v):+7.2f}" for v in q)


def fmt_deg(values):
    return " ".join(f"{math.degrees(v):+7.2f}" for v in values)


class AngleFilter:
    """角度增量解包 + 死区 + EMA。编码器和 IMU 共用。"""

    def __init__(self, tau, deadband_rad):
        self.tau = max(0.0, float(tau))
        self.deadband = max(0.0, float(deadband_rad))
        self.prev_raw = None
        self.unwrapped = None
        self.filt = None
        self.last_t = None

    def reset(self, raws, now):
        self.prev_raw = [float(v) for v in raws]
        self.unwrapped = [0.0] * len(raws)
        self.filt = [0.0] * len(raws)
        self.last_t = float(now)

    def update(self, raws, now):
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


# --------------------------------------------------------------------------- #
# 机械臂状态 / 使能
# --------------------------------------------------------------------------- #
def read_status(robot):
    try:
        st = robot.get_arm_status()
        return st.msg if st is not None else None
    except Exception:
        return None


# A disabled Piper X sags a couple of degrees past the preset J2/J3 limits
# (J2 >= 0, J3 <= 0). The startup homing pulls it back inside, so a small
# excursion is only a warning; a large one is still a hard fault.
LIMIT_TOLERANCE_DEG = 5.0


def limit_excess(q, lo, hi):
    """Yield (joint_index, degrees outside the limit) for out-of-range joints."""
    for i, value in enumerate(q):
        if value < lo[i]:
            yield i, math.degrees(value - lo[i])
        elif value > hi[i]:
            yield i, math.degrees(value - hi[i])


def precheck_state(robot, q, lo, hi, limit_tolerance_deg: float = 0.0):
    hard = []
    st = read_status(robot)
    if st is not None:
        code = int(getattr(st, "arm_status", 0) or 0)
        if code != 0:
            hard.append(f"arm_status={ARM_STATUS.get(code, f'0x{code:02X}')}")
        err = int(getattr(st, "err_code", 0) or 0)
        if err:
            hard.append(f"err_code=0x{err:04X}")
    for i, excess in limit_excess(q, lo, hi):
        if abs(excess) > limit_tolerance_deg + 1e-9:
            hard.append(f"J{i + 1}={math.degrees(q[i]):+.3f} deg 超限")
    return hard


def enable_motors(robot, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if robot.enable():
                return True
        except Exception:
            pass
        time.sleep(0.05)
    try:
        return all(robot.get_joints_enable_status_list())
    except Exception:
        return False


def disable_motors(robot, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if robot.disable():
                return True
        except Exception:
            pass
        time.sleep(0.05)
    try:
        return not any(robot.get_joints_enable_status_list())
    except Exception:
        return False


def emergency_stop(robot):
    try:
        robot.electronic_emergency_stop()
    except Exception:
        pass


# --------------------------------------------------------------------------- #
# CAN 角色核对（只收不发）
# --------------------------------------------------------------------------- #
def detect_buses(args):
    ifaces = sorted(
        path.rsplit("/", 1)[-1] for path in glob.glob("/sys/class/net/can*")
    )
    if not ifaces:
        raise RuntimeError(
            "没有找到 can* 接口。检查 USB-CAN 是否插好、驱动是否加载 "
            "(sudo modprobe gs_usb)。"
        )

    for iface in ifaces:
        if not _iface_up(iface):
            print(f"[can] {iface} 未 UP，尝试以 {args.bitrate} bps 拉起 ...",
                  flush=True)
            _bring_up(iface, args.bitrate)

    roles = {}
    for iface in ifaces:
        if not _iface_up(iface):
            roles[iface] = "down"
            print(f"[can] {iface}: DOWN", flush=True)
            continue
        ids = _sniff_ids(iface, 0.6)
        uma = bool(ids & UMA_IDS)
        arm = bool(ids & ARM_IDS)
        if uma and arm:
            roles[iface] = "both"
        elif uma:
            roles[iface] = "uma"
        elif arm:
            roles[iface] = "piper"
        else:
            roles[iface] = "unknown"
        rate = _iface_bitrate(iface)
        id_text = (
            "none"
            if not ids
            else ", ".join(f"0x{i:03X}" for i in sorted(ids)[:6])
            + ("..." if len(ids) > 6 else "")
        )
        print(f"[can] {iface}: {roles[iface]:<7} "
              f"{rate if rate is not None else '?'} bps  ids={id_text}",
              flush=True)
        if rate is not None and rate != args.bitrate:
            print(f"[can] 警告：{iface} 当前 {rate} bps，期望 {args.bitrate} bps；"
                  "未自动修改。", flush=True)

    expected = {
        args.left_handle: "uma",
        args.right_handle: "uma",
        args.left_arm: "piper",
        args.right_arm: "piper",
    }
    problems = []
    for iface, want in expected.items():
        if iface not in ifaces:
            problems.append(f"{iface} 不存在")
        elif roles.get(iface) != want:
            problems.append(f"{iface} 期望 {want}，实际 {roles.get(iface)}")
    if problems:
        raise RuntimeError(
            "CAN 角色与给定映射不一致：\n  " + "\n  ".join(problems)
            + "\n请检查接线/上电，或用 --left-handle/--right-handle/"
            "--left-arm/--right-arm 指定实际接口。"
        )


# --------------------------------------------------------------------------- #
# 单侧状态
# --------------------------------------------------------------------------- #
class Side:
    def __init__(self, name, args, handle_dev, handle_iface, robot, arm_iface,
                 lo, hi):
        self.name = name
        self.args = args
        self.handle = handle_dev
        self.handle_iface = handle_iface
        self.robot = robot
        self.arm_iface = arm_iface
        self.lo = lo
        self.hi = hi

        self.enc_signs = (
            args.left_enc_signs if name == "left" else args.right_enc_signs
        )
        self.imu_signs = (
            args.left_imu_signs if name == "left" else args.right_imu_signs
        )
        self.imu_mount = (
            args.left_imu_mount if name == "left" else args.right_imu_mount
        )
        self.imu_mount_invert = (
            args.left_imu_mount_invert
            if name == "left" else args.right_imu_mount_invert
        )
        self.inner_key = INNER_KEY[name]
        self.install = "LEFT" if name == "left" else "RIGHT"

        self.effector = None
        self.key_monitor = None

        self.state = None
        self.ready = False
        self.stale = False
        self.enc = None
        self.last_sig = None
        self.last_change = time.monotonic()

        self.enc_filter = AngleFilter(
            args.smooth_tau, math.radians(args.deadband)
        )
        self.imu_filter = AngleFilter(
            args.imu_tau, math.radians(args.imu_deadband)
        )
        self.imu_vec_filter = AngleFilter(
            args.imu_tau, math.radians(args.imu_deadband)
        )
        self.d_vec = [0.0, 0.0, 0.0]
        self.R_imu_base = None
        self.d_enc = [0.0, 0.0, 0.0]
        self.d_rpy = [0.0, 0.0, 0.0]
        self.rpy = np.zeros(3)

        self.q = None
        self.q_cmd = None
        self.q_anchor = None
        self.target = None
        self.following = False
        self.motors_on = False
        self.last_arm_rx = time.monotonic()
        self.arm_dead = False

        self.trigger = 0
        self.grip_cmd = None
        self.grip_sent = None
        self.grip_t = 0.0
        self.limit_flags = [False] * 6

        self.warning = ""
        self.gesture_msg = ""
        self.pending_single = {}
        self.seen_events = 0
        self.last_event = None

    # ---- 读取 -------------------------------------------------------------
    def refresh_handle(self, now):
        self.state = self.handle.get_uma_state()
        self.ready = handle_ready(self.state)
        self.enc = handle_e(self.state) if handle_enc_ready(self.state) else None
        self.trigger = int(clamp(float(self.state.handle_state.trigger), 0, 100))
        sig = (
            tuple(self.state.mt_sensor_get[i] for i in ENC_IDX),
            self.state.imu_orientation_get,
        )
        if sig != self.last_sig:
            self.last_sig = sig
            self.last_change = now
        self.stale = (now - self.last_change) > 0.3

    def read_arm(self, now):
        q_now = read_arm_q_or_none(self.robot, 0.05)
        if q_now is not None:
            self.q = q_now
            self.last_arm_rx = now
        self.arm_dead = (now - self.last_arm_rx) > 0.5
        return q_now is not None

    def gripper_status(self):
        if self.effector is None:
            return None
        try:
            gs = self.effector.get_gripper_status()
            if gs is None:
                return None
            return (
                float(gs.msg.value),
                float(gs.msg.force),
                bool(gs.msg.foc_status.driver_enable_status),
            )
        except Exception:
            return None

    # ---- 锚点 / 使能 -------------------------------------------------------
    def start_follow(self):
        q_now = read_arm_q_or_none(self.robot, 0.3)
        if q_now is not None:
            self.q = q_now
        if self.q is None:
            raise RuntimeError(f"{self.name} 机械臂无关节反馈")

        hard = precheck_state(
            self.robot, self.q, self.lo, self.hi,
            limit_tolerance_deg=LIMIT_TOLERANCE_DEG,
        )
        if hard:
            raise RuntimeError(
                f"{self.name} 机械臂预检失败: " + "; ".join(hard)
            )

        state = self.handle.get_uma_state()
        if not handle_ready(state):
            self.gesture_msg = "使能失败：手柄数据缺失"
            return

        if not self.args.dry_run:
            if not enable_motors(self.robot):
                raise RuntimeError(f"{self.name} 使能失败")
            self.robot.set_speed_percent(self.args.speed)
            self.q = read_arm_q(self.robot)
            state = self.handle.get_uma_state()

        now = time.monotonic()
        self.state = state
        self.trigger = int(clamp(float(state.handle_state.trigger), 0, 100))
        self.R_imu_base = imu_rotation(state)
        self.enc_filter.reset(handle_e(state), now)
        self.imu_filter.reset([0.0, 0.0, 0.0], now)
        self.imu_vec_filter.reset([0.0, 0.0, 0.0], now)
        self.q_anchor = list(self.q)
        self.q_cmd = list(self.q)
        self.target = list(self.q)
        self.d_enc = [0.0, 0.0, 0.0]
        self.d_rpy = [0.0, 0.0, 0.0]
        self.d_vec = [0.0, 0.0, 0.0]
        self.limit_flags = [False] * 6
        self.following = True
        self.motors_on = True
        self.gesture_msg = ""

    def stop_follow(self):
        self.following = False
        if not self.args.dry_run:
            q_now = read_arm_q_or_none(self.robot, 0.2)
            if q_now is not None:
                self.q = q_now
            try:
                if self.q is not None:
                    self.robot.move_js([float(v) for v in self.q])
            except Exception:
                pass
            if disable_motors(self.robot):
                self.motors_on = False
                self.gesture_msg = ""
            else:
                self.gesture_msg = "失能未确认，电机可能仍在使能"
        else:
            self.motors_on = False
            self.gesture_msg = ""

    # ---- 按键 -------------------------------------------------------------
    def process_keys(self, now):
        while True:
            event = self.key_monitor.get()
            if event is None:
                break
            key_id, click_type = event
            self.seen_events += 1
            self.last_event = (key_id, click_type)

            is_double = click_type == DOUBLE_CLICK
            if click_type == 1:
                prev = self.pending_single.get(key_id)
                if prev is not None and (now - prev) <= self.args.double_window:
                    is_double = True
                    self.pending_single.pop(key_id, None)
                else:
                    self.pending_single[key_id] = now
            elif click_type == DOUBLE_CLICK:
                self.pending_single.pop(key_id, None)

            if not is_double or key_id != self.inner_key:
                continue

            if self.following:
                self.stop_follow()
            else:
                self.start_follow()

    # ---- 映射 -------------------------------------------------------------
    def update_mapping(self, now):
        if not self.following:
            self.warning = self.gesture_msg
            return
        if self.stale or not self.ready:
            self.warning = "手柄数据超时/缺失 -> 保持"
            return

        if self.enc is not None:
            self.d_enc = self.enc_filter.update(self.enc, now)
        if self.R_imu_base is not None and handle_imu_ready(self.state):
            R_delta = self.R_imu_base.T @ imu_rotation(self.state)
            self.rpy = rot_to_rpy(R_delta)
            if self.args.imu_math == "rotvec":
                R_tool = mount_conjugate(
                    R_delta, self.imu_mount, self.imu_mount_invert
                )
                self.d_vec = self.imu_vec_filter.update(so3_log(R_tool), now)
                self.d_rpy = list(self.d_vec)   # UI shows the control delta
            else:
                self.d_rpy = self.imu_filter.update(self.rpy, now)

        raw = list(self.q_anchor)
        for i in range(3):
            raw[i] += self.enc_signs[i] * self.d_enc[i]
            raw[3 + i] += self.imu_signs[i] * (
                self.d_vec[i] if self.args.imu_math == "rotvec"
                else self.d_rpy[i]
            )

        self.target = [
            clamp(raw[i], self.lo[i], self.hi[i]) for i in range(6)
        ]
        self.limit_flags = [
            abs(raw[i] - self.target[i]) > 1e-9 for i in range(6)
        ]

        q_cmd = [
            clamp(
                self.q_cmd[i]
                + clamp(self.target[i] - self.q_cmd[i],
                        -self.args.max_step, self.args.max_step),
                self.lo[i],
                self.hi[i],
            )
            for i in range(6)
        ]
        if self.q is not None and self.args.max_follow > 0:
            q_cmd = [
                clamp(q_cmd[i], self.q[i] - self.args.max_follow,
                      self.q[i] + self.args.max_follow)
                for i in range(6)
            ]
            q_cmd = [
                clamp(q_cmd[i], self.lo[i], self.hi[i]) for i in range(6)
            ]
        self.q_cmd = q_cmd
        self.warning = self.gesture_msg

    def send(self):
        if self.args.dry_run or not self.following:
            return
        if self.stale or not self.ready:
            return
        self.robot.move_js([float(v) for v in self.q_cmd])

    # ---- 夹爪 -------------------------------------------------------------
    def step_gripper(self, now):
        if self.args.no_gripper or self.effector is None:
            return
        if (self.args.dry_run or not self.following or not self.motors_on
                or self.stale):
            return
        ratio = self.trigger / 100.0
        span = self.args.gripper_max - self.args.gripper_min
        g_target = self.args.gripper_min + span * (
            ratio if self.args.gripper_invert else 1.0 - ratio
        )
        step = self.args.gripper_speed / self.args.hz
        self.grip_cmd += float(
            np.clip(g_target - self.grip_cmd, -step, step)
        )
        if now - self.grip_t >= 0.05:
            if (self.grip_sent is None
                    or abs(self.grip_cmd - self.grip_sent) >= 0.002):
                try:
                    self.effector.move_gripper_m(
                        value=float(self.grip_cmd),
                        force=float(self.args.gripper_force),
                    )
                    self.grip_sent = self.grip_cmd
                    self.grip_t = now
                except Exception as exc:
                    self.effector = None
                    self.gesture_msg = f"夹爪失败: {exc}"


# --------------------------------------------------------------------------- #
# 回零
# --------------------------------------------------------------------------- #
def home_all(sides, args, stop):
    if args.no_home:
        return True, ""
    targets = [np.clip(np.zeros(6), s.lo, s.hi) for s in sides]
    dt = 1.0 / args.hz
    deadline = time.monotonic() + args.home_timeout
    while not stop["flag"] and time.monotonic() < deadline:
        done = True
        for side, target in zip(sides, targets):
            q_now = read_arm_q_or_none(side.robot, 0.2)
            if q_now is None:
                return False, f"{side.name} 回零时无关节反馈"
            side.q = q_now
            delta = target - np.array(side.q_cmd)
            if np.max(np.abs(delta)) > math.radians(args.home_tol_deg):
                done = False
            step = args.home_vel * dt
            side.q_cmd = list(
                np.clip(
                    np.array(side.q_cmd) + np.clip(delta, -step, step),
                    side.lo,
                    side.hi,
                )
            )
            if not args.dry_run:
                side.robot.move_js([float(v) for v in side.q_cmd])
        if done:
            return True, ""
        time.sleep(dt)
    return False, "回零超时" if not stop["flag"] else "回零被中断"


# --------------------------------------------------------------------------- #
# 终端
# --------------------------------------------------------------------------- #
class EscReader:
    """cbreak 模式下单字节 ESC 退出。"""

    def __init__(self):
        self.fd = None
        if sys.stdin is not None and sys.stdin.isatty():
            try:
                self.fd = sys.stdin.fileno()
            except (OSError, ValueError):
                self.fd = None
        self.saved = None

    def __enter__(self):
        if self.fd is not None:
            try:
                self.saved = termios.tcgetattr(self.fd)
                tty.setcbreak(self.fd)
            except termios.error:
                self.fd = None
                self.saved = None
        return self

    def pressed(self):
        if self.fd is None:
            return False
        try:
            ready, _, _ = select.select([self.fd], [], [], 0)
            if not ready:
                return False
            data = os.read(self.fd, 1)
        except OSError:
            return False
        return data == b"\x1b"

    def __exit__(self, *_exc):
        if self.fd is not None and self.saved is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
            except termios.error:
                pass


def render(sides, args, elapsed, cols, color):
    rule = "─" * max(20, min(cols - 1, 110))
    title = " UMA 双手柄 -> Piper X 双臂"
    right = f"{args.imu_math}  spd={args.speed}%  {mmss(elapsed)}"
    pad = max(1, cols - len(title) - len(right))
    lines = [title + " " * pad + right, rule]

    for s in sides:
        if s.arm_dead:
            state = paint(RED, "ARM LOST", color)
        elif s.following:
            state = paint(GREEN, "FOLLOW", color)
        elif s.motors_on:
            state = paint(YELLOW, "MOTORS ON", color)
        else:
            state = paint(YELLOW, "MOTORS OFF", color)
        if args.dry_run:
            state += "  " + paint(YELLOW, "DRY", color)

        lines.append(
            f" {s.name.upper():<5} handle={s.handle_iface:<4} "
            f"arm={s.arm_iface:<4}  {state}"
        )
        lines.append(f"   Arm  {fmt_q(s.q)} deg")
        lines.append(f"   Cmd  {fmt_q(s.q_cmd)} deg")
        if s.enc is None:
            lines.append("   Enc  waiting")
        else:
            lines.append(
                f"   Enc  {fmt_deg(s.enc)} deg"
                f"   dE {fmt_deg(s.d_enc)}"
            )
        lines.append(
            f"   IMU  {fmt_deg(s.rpy)} deg"
            f"   {'dv' if args.imu_math == 'rotvec' else 'd '} "
            f"{fmt_deg(s.d_rpy)}"
        )

        gs = s.gripper_status()
        if gs is None:
            gtxt = "off" if args.no_gripper else "waiting"
        else:
            cmd_mm = (s.grip_cmd if s.grip_cmd is not None else 0.0) * 1000
            gtxt = (f"cmd {cmd_mm:5.1f} mm  "
                    f"act {gs[0] * 1000:5.1f} mm  "
                    f"force {gs[1]:4.2f} N")
        lines.append(f"   Grip trig={s.trigger:3d}%  {gtxt}")

        flags = []
        if s.stale:
            flags.append("手柄超时->保持")
        if any(s.limit_flags):
            flags.append("关节限位夹紧")
        if s.warning:
            flags.append(s.warning)
        lines.append(
            "   Status " + ("正常" if not flags else "  ".join(flags))
        )
        lines.append(rule)

    lines.append(paint(
        DIM,
        " 双击内键：左 0x02 / 右 0x01 = 使能/失能（失能会掉力矩）"
        "    ESC / Ctrl-C = 退出",
        color,
    ))
    return "\n".join(lines)


# --------------------------------------------------------------------------- #
# 主程序
# --------------------------------------------------------------------------- #
def wait_handle(device, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        state = device.get_uma_state()
        if handle_ready(state):
            return True
        time.sleep(0.05)
    return False


def stop_all(sides, emergency=False):
    if emergency:
        for s in sides:
            emergency_stop(s.robot)
    for s in sides:
        disable_motors(s.robot)


def main():
    args = parse_args()

    if not 1 <= args.speed <= SPEED_CAP:
        print(f"[!] --speed 必须在 1..{SPEED_CAP}", file=sys.stderr)
        return 2
    if args.hz < 5:
        print("[!] --hz 至少为 5", file=sys.stderr)
        return 2
    if args.max_step <= 0 or args.max_follow < 0:
        print("[!] --max-step 必须 > 0，--max-follow 必须 >= 0",
              file=sys.stderr)
        return 2
    if not (0.0 <= args.gripper_min <= args.gripper_max <= 0.1):
        print("[!] 需要 0 <= --gripper-min <= --gripper-max <= 0.1",
              file=sys.stderr)
        return 2
    if args.gripper_speed <= 0 or not 0.0 <= args.gripper_force <= 3.0:
        print("[!] 夹爪速度需 > 0，力需在 0..3 N", file=sys.stderr)
        return 2
    if args.home_vel <= 0 or args.home_timeout <= 0:
        print("[!] --home-vel 和 --home-timeout 必须 > 0", file=sys.stderr)
        return 2
    if args.double_window < 0:
        print("[!] --double-window 必须 >= 0", file=sys.stderr)
        return 2
    if len({args.left_handle, args.right_handle,
            args.left_arm, args.right_arm}) != 4:
        print("[!] 四条 CAN 接口必须互不相同", file=sys.stderr)
        return 2

    args.left_enc_signs = parse_signs(args.left_enc_signs, "--left-enc-signs")
    args.right_enc_signs = parse_signs(args.right_enc_signs, "--right-enc-signs")
    args.left_imu_signs = parse_signs(args.left_imu_signs, "--left-imu-signs")
    args.right_imu_signs = parse_signs(args.right_imu_signs, "--right-imu-signs")
    args.left_imu_mount = parse_mount(args.left_imu_mount, "--left-imu-mount")
    args.right_imu_mount = parse_mount(args.right_imu_mount, "--right-imu-mount")

    stop = {"flag": False}

    def on_signal(_signum, _frame):
        stop["flag"] = True

    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)

    handles = {}
    robots = []
    sides = []
    fatal = False
    exit_note = ""
    t_start = time.monotonic()

    try:
        detect_buses(args)

        for name in ("left", "right"):
            iface = getattr(args, f"{name}_handle")
            print(f"连接{name}示教器 {iface} ...", flush=True)
            device = UmaBase.open(iface)
            if not wait_handle(device):
                device.disconnect()
                raise RuntimeError(f"{name} 示教器无数据 ({iface})")
            handles[name] = device

        for name in ("left", "right"):
            iface = getattr(args, f"{name}_arm")
            print(f"连接{name}机械臂 {iface} ...", flush=True)
            robot, fw, profile = open_piper(iface, args.robot)
            robots.append(robot)
            q = read_arm_q(robot, 3.0)
            lo, hi = joint_limits(args.robot)
            hard = precheck_state(
                robot, q, lo, hi, limit_tolerance_deg=LIMIT_TOLERANCE_DEG
            )
            if hard:
                raise RuntimeError(
                    f"{name} 机械臂预检失败: " + "; ".join(hard)
                )
            for i, excess in limit_excess(q, lo, hi):
                print(
                    f"  注意：{name} J{i + 1} 在软件限位外 {excess:+.2f}°"
                    "（未使能时下沉/编码器偏置），回零会拉回",
                    flush=True,
                )

            side = Side(
                name, args, handles[name],
                getattr(args, f"{name}_handle"), robot, iface, lo, hi,
            )
            side.q = q
            side.q_cmd = list(q)
            side.target = list(q)
            side.last_arm_rx = time.monotonic()

            if not args.no_gripper:
                try:
                    side.effector = robot.init_effector(
                        robot.OPTIONS.EFFECTOR.AGX_GRIPPER
                    )
                    gs = side.gripper_status()
                    side.grip_cmd = (
                        clamp(gs[0], args.gripper_min, args.gripper_max)
                        if gs is not None
                        else args.gripper_min
                    )
                except Exception as exc:
                    print(f"[!] {name} 夹爪初始化失败，继续不驱动夹爪: {exc}",
                          file=sys.stderr)
                    side.effector = None
                    side.grip_cmd = None

            sides.append(side)
            print(
                f"  {name}: fw={fw.get('software_version', '?')} "
                f"profile={profile}  q={fmt_q(q)} deg",
                flush=True,
            )

        print("\n─── 启动检查 ───")
        for s in sides:
            print(f"  {s.name:<5} 手柄 {s.handle_iface} -> 机械臂 {s.arm_iface}"
                  f"  安装位 {s.install}")
            print(f"        编码器符号 {s.enc_signs}")
            if args.imu_math == "rotvec":
                print(f"        IMU rotvec 安装旋转 {s.imu_mount}°"
                      f"{'（反向）' if s.imu_mount_invert else ''}"
                      f"  符号 {s.imu_signs}")
            else:
                print(f"        IMU euler 符号 {s.imu_signs}")
        print(f"  IMU 运算  : " + (
            "rotvec（矩阵增量 → 旋转向量，无欧拉奇异）"
            if args.imu_math == "rotvec" else "euler（RPY 增量）"
        ))
        print(f"  速度      : {args.speed}% (硬上限 {SPEED_CAP}%)")
        print(f"  控制频率  : {args.hz:.0f} Hz  每周期限幅 {args.max_step} rad")
        print(f"  回零      : "
              + ("跳过" if args.no_home
                 else f"两侧缓慢回零 {args.home_vel} rad/s"))
        print(f"  夹爪      : "
              + ("关闭" if args.no_gripper
                 else f"比例控制 {args.gripper_max * 1000:.0f} -> "
                      f"{args.gripper_min * 1000:.0f} mm"))
        print(f"  模式      : "
              + ("空跑，不使能、不发送" if args.dry_run else "真机运行"))
        print("  确认工作空间内无人，急停可用。")

        if not args.dry_run:
            if not args.yes:
                if not (sys.stdin is not None and sys.stdin.isatty()):
                    raise RuntimeError("非交互环境请加 --yes 确认")
                if input("  输入 go 开始：").strip().lower() != "go":
                    print("已取消。")
                    return 0

            for s in sides:
                pos = getattr(s.robot.OPTIONS.INSTALLATION_POS, s.install)
                s.robot.set_installation_pos(pos)
                s.robot.set_speed_percent(args.speed)

            print("使能两侧 ...", flush=True)
            for s in sides:
                if not enable_motors(s.robot):
                    raise RuntimeError(f"{s.name} 使能失败")
                s.motors_on = True
                s.robot.set_speed_percent(args.speed)
            for s in sides:
                s.q = read_arm_q(s.robot, 3.0)
                s.q_cmd = list(s.q)

            if not args.no_home:
                print("两侧缓慢回零 ...", flush=True)
                ok, msg = home_all(sides, args, stop)
                if not ok:
                    raise RuntimeError(f"回零失败: {msg}")
                print("回零完成，当前指令: "
                      + " | ".join(
                          f"{s.name} {fmt_q(s.q_cmd)}" for s in sides
                      ) + " deg")

        now = time.monotonic()
        for s in sides:
            state = s.handle.get_uma_state()
            s.state = state
            s.R_imu_base = imu_rotation(state)
            s.enc_filter.reset(handle_e(state), now)
            s.imu_filter.reset([0.0, 0.0, 0.0], now)
            s.imu_vec_filter.reset([0.0, 0.0, 0.0], now)
            s.q_anchor = list(s.q_cmd)
            s.following = True
            s.last_arm_rx = now
            s.key_monitor = KeyMonitor(s.handle)
            s.key_monitor.start()

        t_start = time.monotonic()
        dt = 1.0 / args.hz
        draw_period = 0.1 if sys.stdout.isatty() else 1.0
        last_draw = 0.0

        print("进入跟随。双击内键可单独停止该侧。", flush=True)
        with Screen(color=not args.no_color, interactive=True) as screen, \
                EscReader() as esc:
            while not stop["flag"]:
                loop_t = time.monotonic()
                if esc.pressed():
                    exit_note = "ESC"
                    break

                for s in sides:
                    s.refresh_handle(loop_t)
                    s.read_arm(loop_t)
                    if s.arm_dead:
                        fatal = True
                        exit_note = f"{s.name} 机械臂反馈丢失"
                        break
                    s.process_keys(loop_t)
                    # 使能/失能可能阻塞数秒；用新时间戳刷新，避免滤波器吃到旧 dt。
                    now2 = time.monotonic()
                    s.refresh_handle(now2)
                    s.update_mapping(now2)
                    s.send()
                    s.step_gripper(now2)
                if fatal:
                    break

                if loop_t - last_draw >= draw_period:
                    cols = shutil.get_terminal_size((100, 30)).columns
                    screen.draw(render(
                        sides, args, loop_t - t_start, cols, screen.color
                    ))
                    last_draw = loop_t

                sleep = dt - (time.monotonic() - loop_t)
                if sleep > 0:
                    time.sleep(sleep)

    except KeyboardInterrupt:
        exit_note = "Ctrl+C"
    except Exception as exc:
        fatal = True
        exit_note = f"fatal: {exc}"
        print(f"\n[!] {exit_note}", file=sys.stderr)
    finally:
        for s in sides:
            if s.key_monitor is not None:
                s.key_monitor.stop()
                s.key_monitor = None

        if fatal:
            stop_all(sides, emergency=True)
        else:
            for s in sides:
                if (s.following and s.motors_on
                        and not args.dry_run and s.q is not None):
                    try:
                        s.robot.move_js([float(v) for v in s.q])
                    except Exception:
                        pass
            if args.disable_on_exit:
                for s in sides:
                    disable_motors(s.robot)

        for robot in robots:
            try:
                robot.disconnect()
            except Exception:
                pass
        for device in handles.values():
            try:
                device.disconnect()
            except Exception:
                pass

        if exit_note:
            print(f"\n退出：{exit_note}")
        if fatal:
            if any(s.motors_on for s in sides):
                print("两侧已停止并使能撤销。")
            else:
                print("启动失败，未使能机械臂。")
        elif args.dry_run:
            print("空跑结束：未使能、未发送任何指令。")
        elif not any(s.motors_on for s in sides):
            print("机械臂未使能，已退出。")
        else:
            print("机械臂保持使能并停在最后姿态。")

    return 0 if not fatal else 1


if __name__ == "__main__":
    raise SystemExit(main())
