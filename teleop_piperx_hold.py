#!/usr/bin/env python3
"""双侧 UMA 示教器 -> 双侧 Piper X 遥操作（锚点保持版，单文件）。

    左：示教器 can_lh -> 机械臂 can_la
    右：示教器 can_rh -> 机械臂 can_ra

与 teleop_piperx.py 的唯一区别：**运行中永不重锚**。

1. 通信中断恢复后继续用启动锚点，机械臂按限速追上中断期间人手的运动，
   而不是把当前姿态当成新零位。
2. E1/E2/E3 改为用绝对编码器角相对锚点求差；利用 piper_x 关节行程
   （每个都 < 360°）唯一确定圈数，因此中断期间转过的角度也能恢复。
3. 控制器报错时暂停跟随，错误清除后自动恢复，仍不重锚。

锚点唯一的前提：启动/使能那一刻示教器已经在磁吸底座上。

风险：中断期间如果大幅移动了示教器，恢复后机械臂会主动追过去（速度受
10% 上限和 MAX_STEP 约束）。运行前确认工作空间无人、无遮挡。

E1/E2/E3 -> J1/J2/J3；IMU 用启动锚点的相对旋转 R_anchor^T @ R_now，
再做轴名对齐：IMU yaw -> J4、pitch -> J5、roll -> J6。实测旋转方向与
IMU 相反，三轴符号默认 -1（左右臂相同）。扣动扳机（>=30%）夹住，松开
（<=10%）张开。

ESC / q 退出：停止跟随，把最后一次指令再发一遍并默认保持使能，因此
机械臂停在最后姿态；加 --disable-on-exit 才会失能（失能后会下垂）。

    uv run python teleop_piperx_hold.py                 # dry-run
    uv run python teleop_piperx_hold.py --live
"""

from __future__ import annotations

import argparse
import math
import os
import re
import select
import subprocess
import sys
import termios
import time
import tty
from pathlib import Path

import numpy as np

from pyAgxArm import (
    AgxArmFactory,
    create_agx_arm_config,
    resolve_firmware_profile,
)
from pyAgxArm.api.constants import ROBOT_JOINT_LIMIT_PRESET
from uma_sdk import UmaBase

SIDES = {
    "left": ("can_lh", "can_la"),
    "right": ("can_rh", "can_ra"),
}
ENC_IDX = (1, 2, 3)
BITRATE = 1_000_000
MAX_SPEED = 10
# 单帧跳变保护：超过这个角度就当作数据中断/毛刺，不累加。
MAX_ENC_STEP = math.radians(30.0)
RULES = Path(__file__).resolve().parent / "tools/udev/80-agilex-can.rules"

# 按实测：IMU yaw -> J4，IMU pitch -> J5，IMU roll -> J6。
IMU_TO_JOINT = np.array([
    [0.0, 0.0, 1.0],
    [0.0, 1.0, 0.0],
    [1.0, 0.0, 0.0],
])

# 实测方向：右臂 J1 与左臂同向，J2/J3 相反；IMU 三轴左右臂都取 -1。
ENC_SIGNS = {
    "left": (-1.0, 1.0, -1.0),
    "right": (-1.0, -1.0, 1.0),
}
IMU_SIGNS = (-1.0, -1.0, -1.0)

SMOOTH_TAU = 0.12
ENC_DEADBAND = math.radians(0.05)
IMU_TAU = 0.08
IMU_DEADBAND = math.radians(0.2)
MAX_STEP = 0.02
MAX_FOLLOW = 0.3

GRIPPER_OPEN_M = 0.1
GRIPPER_FORCE = 1.0
GRIPPER_CLOSE_TRIGGER = 30
GRIPPER_OPEN_TRIGGER = 10


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--live", action="store_true",
                   help="使能、回零并发送指令；不加时只读显示")
    p.add_argument("--speed", type=int, default=MAX_SPEED,
                   help=f"遥操作速度百分比，最大 {MAX_SPEED}")
    p.add_argument("--home-speed", type=int, default=5,
                   help="启动回零速度百分比，最大 10")
    p.add_argument("--home-q", default="0,0,0,0,0,0",
                   help="启动回零目标 J1..J6（弧度），默认全零")
    p.add_argument("--no-home", action="store_true",
                   help="不回零，使能后从当前位姿开始")
    p.add_argument("--home-tol", type=float, default=1.0,
                   help="回零到位容差（度），默认 1.0")
    p.add_argument("--home-timeout", type=float, default=60.0,
                   help="单臂回零超时（秒），默认 60")
    p.add_argument("--hz", type=float, default=50.0)
    p.add_argument("--disable-on-exit", action="store_true",
                   help="退出时失能（默认保持使能以维持最后姿态）")
    return p.parse_args()


def parse6(text, label):
    values = [float(v) for v in str(text).split(",")]
    if len(values) != 6:
        raise SystemExit(f"{label} 需要 6 个逗号分隔的数（弧度）")
    return values


def clamp(value, low, high):
    return max(low, min(high, value))


# --------------------------------------------------------------------------- #
# CAN 接口
# --------------------------------------------------------------------------- #
def iface_up(name):
    try:
        flags = int(Path(f"/sys/class/net/{name}/flags").read_text().strip(), 16)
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


def ensure_buses():
    expected = udev_serials()
    if not expected:
        print(f"[can] 警告：找不到 {RULES}，跳过序列号核对", flush=True)
    names = sorted({name for pair in SIDES.values() for name in pair})
    for name in names:
        if not Path(f"/sys/class/net/{name}").exists():
            raise SystemExit(
                f"找不到 CAN 接口 {name}；检查 USB-CAN 是否插好，"
                "必要时执行 sudo tools/install_can_udev.sh"
            )
        want = expected.get(name)
        got = iface_serial(name)
        if want is not None and got != want:
            raise SystemExit(
                f"{name} 的 USB 序列号 {got} 与 udev 规则绑定的 {want} 不符，"
                "请重新执行 sudo tools/install_can_udev.sh"
            )
        if not iface_up(name):
            print(f"[can] {name} DOWN，以 {BITRATE} bps 拉起", flush=True)
            if not bring_up(name):
                raise SystemExit(
                    f"无法拉起 {name}；请执行 "
                    f"sudo ip link set {name} up type can bitrate {BITRATE}"
                )


# --------------------------------------------------------------------------- #
# 机械臂
# --------------------------------------------------------------------------- #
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
    try:
        effector = arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
    except Exception as exc:
        print(f"[{channel}] 夹爪初始化失败，继续但不控制夹爪：{exc}",
              flush=True)
        effector = None
    arm.connect()
    return arm, effector


def read_q_or_none(arm, timeout=0.1):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ja = arm.get_joint_angles()
        if ja is not None and len(ja.msg) > 0:
            return [float(v) for v in ja.msg]
        time.sleep(0.01)
    return None


def read_q(arm, timeout=1.0):
    q = read_q_or_none(arm, timeout)
    if q is None:
        raise TimeoutError("没有收到关节角反馈")
    return q


def enable_arm(arm, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if arm.enable():
                return True
        except Exception:
            pass
        time.sleep(0.05)
    try:
        return all(arm.get_joints_enable_status_list())
    except Exception:
        return False


def disable_arm(arm, timeout=5.0):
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


# --------------------------------------------------------------------------- #
# 数学
# --------------------------------------------------------------------------- #
def quat_to_mat(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def so3_log(R):
    cos_t = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    theta = math.acos(cos_t)
    if theta < 1e-8:
        return 0.5 * np.array([
            R[2, 1] - R[1, 2],
            R[0, 2] - R[2, 0],
            R[1, 0] - R[0, 1],
        ])
    if abs(theta - math.pi) < 1e-4:
        vals, vecs = np.linalg.eig(R)
        axis = vecs[:, int(np.argmin(np.abs(vals - 1.0)))].real
        axis /= max(float(np.linalg.norm(axis)), 1e-12)
        return axis * theta
    k = theta / (2.0 * math.sin(theta))
    return k * np.array([
        R[2, 1] - R[1, 2],
        R[0, 2] - R[2, 0],
        R[1, 0] - R[0, 1],
    ])


def filter_axis(prev, target, dt, tau, deadband):
    """带死区的 EMA；误差小于死区时保持原值。"""
    if abs(target - prev) < deadband:
        return prev
    alpha = 1.0 - math.exp(-dt / tau) if tau > 0 else 1.0
    return prev + alpha * (target - prev)


def unwrap_encoder(raw, anchor_raw, q_anchor, sign, lo, hi, prev):
    """把可能回绕的绝对编码器角展开成相对锚点的增量。

    piper_x 每个关节的行程都小于 2π，所以候选 raw + 2πk 里最多只有一个
    能让 q_anchor + sign * delta 落在 [lo, hi]。据此唯一确定圈数：
    即使 angle_rad 是单圈值、中断期间转过半圈以上，恢复后也能还原真实
    增量；如果 angle_rad 本身是多圈连续值，k = 0 的候选自然落在限位内，
    同样适用。

    返回 (delta, ok)。没有任何候选落在限位内时，退回最接近 prev 的候选
    并返回 ok=False，调用方应保持上一值并报警。
    """
    eps = 1e-6
    base = raw - anchor_raw
    # base - k0*2π 把差值折回 ±π；±2 圈足够覆盖单圈回绕和中断跨圈。
    # angle_rad 若为多圈连续值，k0 就是真实圈数，同样适用。
    k0 = round(base / math.tau)
    best = None
    for j in range(-2, 3):
        delta = base - (k0 + j) * math.tau
        q = q_anchor + sign * delta
        if lo - eps <= q <= hi + eps:
            if best is None or abs(delta - prev) < abs(best - prev):
                best = delta
    if best is not None:
        return best, True
    fallback = min(
        (base - (k0 + j) * math.tau for j in (-1, 0, 1)),
        key=lambda d: abs(d - prev),
    )
    return fallback, False


# --------------------------------------------------------------------------- #
# 单侧
# --------------------------------------------------------------------------- #
class Side:
    def __init__(self, name, args):
        self.name = name
        self.args = args
        self.handle_can, self.arm_can = SIDES[name]
        self.enc_signs = ENC_SIGNS[name]
        self.imu_signs = IMU_SIGNS
        table = ROBOT_JOINT_LIMIT_PRESET["piper_x"]
        self.lo = [table[f"joint{i}"][0] for i in range(1, 7)]
        self.hi = [table[f"joint{i}"][1] for i in range(1, 7)]

        self.handle = None
        self.arm = None
        self.effector = None
        self.gripper_state = None
        self.q = None
        self.q_anchor = None
        self.q_cmd = None
        self.enc_anchor_raw = None
        self.enc_acc = None
        self.enc_filt = None
        self.quat_anchor = None
        self.rot_filt = None
        self.last_t = None
        self.last_sig = None
        self.last_change = 0.0
        self.following = False
        self.warning = ""
        self.notice = ""
        self.notice_until = 0.0
        self.resync = False
        self.fault = False

    def connect(self):
        self.handle = UmaBase.open(self.handle_can)
        deadline = time.monotonic() + 10.0
        state = self.handle.get_uma_state()
        while not handle_ready(state):
            if time.monotonic() > deadline:
                raise TimeoutError(f"{self.handle_can} 示教器未就绪")
            time.sleep(0.05)
            state = self.handle.get_uma_state()
        self.arm, self.effector = open_arm(self.arm_can)
        self.q = read_q(self.arm)
        if self.args.live:
            self.arm.set_installation_pos(
                self.arm.OPTIONS.INSTALLATION_POS.HORIZONTAL
            )

    def home(self):
        target = parse6(self.args.home_q, "--home-q")
        for i in range(6):
            if not self.lo[i] <= target[i] <= self.hi[i]:
                raise SystemExit(f"{self.name} 侧 --home-q J{i + 1} 超出限位")
        if all(abs(v) < 1e-12 for v in target):
            print(f"[{self.name}] 警告：全零位姿落在 J2 下限 / J3 上限上，"
                  "这两个关节只能单向运动", flush=True)
        print(f"[{self.name}] 使能并回零 {target} ...", flush=True)
        if not enable_arm(self.arm):
            raise RuntimeError(f"{self.name} 侧使能超时")
        self.arm.set_speed_percent(min(self.args.home_speed, 10))
        self.arm.move_j(target)
        deadline = time.monotonic() + self.args.home_timeout
        err = float("inf")
        while time.monotonic() < deadline:
            q = read_q_or_none(self.arm, 0.3)
            if q is not None:
                err = max(
                    abs(math.degrees(q[i] - target[i])) for i in range(6)
                )
                if err <= self.args.home_tol:
                    self.q = q
                    break
            time.sleep(0.05)
        else:
            raise TimeoutError(
                f"{self.name} 侧回零超时，最后误差 {err:.1f}°"
            )
        self.arm.set_speed_percent(min(self.args.speed, MAX_SPEED))
        print(f"[{self.name}] 回零完成", flush=True)

    def enable_current(self):
        if not enable_arm(self.arm):
            raise RuntimeError(f"{self.name} 侧使能超时")
        self.arm.set_speed_percent(min(self.args.speed, MAX_SPEED))
        self.q = read_q(self.arm)

    def _set_anchor(self, state, q):
        """把当前手柄姿态和机械臂姿态设为新锚点，输出不跳。"""
        self.q_anchor = [clamp(q[i], self.lo[i], self.hi[i]) for i in range(6)]
        self.q_cmd = list(q)
        self.enc_anchor_raw = handle_enc(state)
        self.enc_acc = [0.0, 0.0, 0.0]
        self.enc_filt = [0.0, 0.0, 0.0]
        self.quat_anchor = handle_quat(state)
        self.rot_filt = [0.0, 0.0, 0.0]

    def anchor(self, now):
        state = self.handle.get_uma_state()
        if not handle_ready(state):
            raise RuntimeError(f"{self.name} 侧示教器未就绪")
        self._set_anchor(state, self.q)
        self.last_t = now
        self.last_sig = state_sig(state)
        self.last_change = now
        self.following = True
        self.notice = ""
        self.notice_until = 0.0
        self.resync = False

    def resume(self, state, now):
        """数据中断恢复：保留启动锚点，继续跟随并追上中断期间的运动。

        与 teleop_piperx.py 的 clutch 语义相反：这里不调用 _set_anchor，
        quat_anchor / enc_anchor_raw / q_anchor 全部保持不变。IMU 是绝对
        姿态，编码器用绝对角 + 关节限位还原圈数，因此中断期间的运动可以
        被完整恢复，机械臂按 MAX_STEP / 10% 速度上限追过去。
        """
        self.last_sig = state_sig(state)
        self.last_change = now
        self.notice = "数据中断后继续跟随（未重锚，将追上中断期间的运动）"
        self.notice_until = now + 3.0

    def poll(self, now):
        state = self.handle.get_uma_state()
        if not handle_ready(state):
            self.warning = "示教器数据未就绪，保持不动"
            self.resync = True
            return
        sig = state_sig(state)
        if sig != self.last_sig:
            self.last_sig = sig
            self.last_change = now
        if now - self.last_change > 0.3:
            self.warning = "示教器数据超时，保持不动"
            self.resync = True
            return

        q_now = read_q_or_none(self.arm, 0.1)
        if q_now is None:
            self.warning = "机械臂反馈超时，保持不动"
            self.resync = True
            return
        self.q = q_now

        st = self.arm.get_arm_status()
        if st is not None:
            msg = st.msg
            code = int(getattr(msg, "arm_status", 0) or 0)
            err = int(getattr(msg, "err_code", 0) or 0)
            if code != 0 or err != 0:
                self.q_cmd = list(self.q)
                self.warning = (
                    f"控制器报错 status=0x{code:02X} err=0x{err:04X}"
                    "（已暂停跟随，故障清除后自动恢复，不重锚）"
                )
                if not self.fault:
                    self.fault = True
                    try:
                        self.arm.move_js([float(v) for v in self.q])
                    except Exception:
                        pass
                return
        if self.fault:
            # 状态恢复可读（或已无故障码）即恢复跟随，但锚点保持不变。
            self.fault = False
            self.notice = "控制器故障已清除，继续跟随（未重锚）"
            self.notice_until = now + 3.0

        dt = max(1e-4, min(0.1, now - self.last_t))
        self.last_t = now
        enc = handle_enc(state)
        quat = handle_quat(state)

        resumed = self.resync
        if resumed:
            # 中断恢复：保留锚点，继续跟随（见 resume 的说明）。
            self.resume(state, now)
            self.resync = False

        warning = ""
        enc_jump = False
        for i in range(3):
            delta, in_limits = unwrap_encoder(
                enc[i], self.enc_anchor_raw[i], self.q_anchor[i],
                self.enc_signs[i], self.lo[i], self.hi[i], self.enc_acc[i],
            )
            if not in_limits:
                # 没有任何圈数候选落在关节限位内：保持上一值，等下一帧。
                enc_jump = True
                continue
            # 正常帧仍做单帧跳变保护；中断恢复帧信任绝对角 + 限位。
            if not resumed and abs(delta - self.enc_acc[i]) > MAX_ENC_STEP:
                enc_jump = True
                continue
            self.enc_acc[i] = delta
            self.enc_filt[i] = filter_axis(
                self.enc_filt[i], self.enc_acc[i], dt,
                SMOOTH_TAU, ENC_DEADBAND,
            )
        if enc_jump:
            warning = "编码器读数异常，该轴保持上一值"

        # IMU 是绝对姿态：用启动锚点的相对旋转，一次求出旋转向量。
        # 不能把每帧的 so3_log 相加：SO(3) 不可交换，摇一圈回到同一姿态后
        # 累加和一般不为 0，会留下几十度的“零点漂移”。
        R_anchor = quat_to_mat(*self.quat_anchor)
        R_now = quat_to_mat(*quat)
        rel = so3_log(R_anchor.T @ R_now)
        for i in range(3):
            self.rot_filt[i] = filter_axis(
                self.rot_filt[i], float(rel[i]), dt,
                IMU_TAU, IMU_DEADBAND,
            )

        if now < self.notice_until:
            warning = "；".join(p for p in (warning, self.notice) if p)

        imu_joint = IMU_TO_JOINT @ np.asarray(self.rot_filt)
        raw = list(self.q_anchor)
        for i in range(3):
            raw[i] += self.enc_signs[i] * self.enc_filt[i]
            raw[3 + i] += self.imu_signs[i] * float(imu_joint[i])
        target = [clamp(raw[i], self.lo[i], self.hi[i]) for i in range(6)]

        self.q_cmd = [
            clamp(
                self.q_cmd[i]
                + clamp(target[i] - self.q_cmd[i], -MAX_STEP, MAX_STEP),
                self.lo[i], self.hi[i],
            )
            for i in range(6)
        ]
        self.q_cmd = [
            clamp(self.q_cmd[i],
                  self.q[i] - MAX_FOLLOW, self.q[i] + MAX_FOLLOW)
            for i in range(6)
        ]

        if self.args.live:
            self.arm.move_js([float(v) for v in self.q_cmd])
        grip_warning = self.gripper_step(state)
        self.warning = "；".join(p for p in (warning, grip_warning) if p)

    def gripper_step(self, state):
        trig = int(clamp(float(state.handle_state.trigger), 0, 100))
        if trig >= GRIPPER_CLOSE_TRIGGER:
            want = "CLOSED"
        elif trig <= GRIPPER_OPEN_TRIGGER:
            want = "OPEN"
        else:
            return ""
        if want == self.gripper_state:
            return ""
        if self.args.live and self.effector is not None:
            try:
                self.effector.move_gripper_m(
                    value=0.0 if want == "CLOSED" else GRIPPER_OPEN_M,
                    force=GRIPPER_FORCE,
                )
            except Exception as exc:
                self.effector = None
                return f"夹爪命令失败，已停用夹爪控制: {exc}"
        self.gripper_state = want
        return ""

    def stop(self):
        if self.arm is None or not self.args.live:
            return
        q_hold = read_q_or_none(self.arm, 0.2) or self.q_cmd
        if q_hold is not None:
            try:
                self.arm.move_js([float(v) for v in q_hold])
                time.sleep(0.1)
            except Exception:
                pass
        if self.args.disable_on_exit:
            ok = disable_arm(self.arm)
            print(f"[{self.name}] " + ("已失能" if ok else "失能未确认！"),
                  flush=True)
        else:
            print(f"[{self.name}] 保持使能以维持最后姿态；"
                  "需要失能请运行 tools/disable_piperx.py 或加 --disable-on-exit",
                  flush=True)

    def close(self):
        if self.handle is not None:
            try:
                self.handle.disconnect()
            except Exception:
                pass
        if self.arm is not None:
            try:
                self.arm.disconnect()
            except Exception:
                pass


# --------------------------------------------------------------------------- #
# 示教器
# --------------------------------------------------------------------------- #
def handle_enc(state):
    return [state.mt_sensor_states[i].angle_rad for i in ENC_IDX]


def handle_quat(state):
    o = state.imu_orientation_state
    return (o.w, o.x, o.y, o.z)


def handle_ready(state):
    if not all(state.mt_sensor_get[i] > 0 for i in ENC_IDX):
        return False
    o = state.imu_orientation_state
    norm = math.sqrt(o.w * o.w + o.x * o.x + o.y * o.y + o.z * o.z)
    return state.imu_orientation_get > 0 and norm > 0.1


def state_sig(state):
    return (
        tuple(state.mt_sensor_get[i] for i in ENC_IDX),
        state.imu_orientation_get,
    )


def wrap_to_pi(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class QuitReader:
    def __init__(self):
        self.fd = None
        self.saved = None
        if sys.stdin is not None and sys.stdin.isatty():
            self.fd = sys.stdin.fileno()

    def __enter__(self):
        if self.fd is not None:
            self.saved = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)
        return self

    def pressed(self):
        if self.fd is None:
            return False
        ready, _, _ = select.select([self.fd], [], [], 0)
        if not ready:
            return False
        return any(ch in os.read(self.fd, 32) for ch in (b"q", b"Q", b"\x1b"))

    def __exit__(self, *_exc):
        if self.fd is not None and self.saved is not None:
            termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)


def draw(sides, elapsed, is_tty):
    lines = [f" {elapsed:6.1f}s  [q/ESC] 退出"]
    for side in sides:
        q = side.q_cmd if side.q_cmd is not None else side.q
        joints = " ".join(f"{math.degrees(v):+7.1f}" for v in q)
        grip = side.gripper_state or "--"
        lines.append(
            f" {side.name:5s} J1..J6 {joints}  grip {grip}  {side.warning}"
        )
    if is_tty:
        sys.stdout.write(
            "\033[H" + "\n".join(line + "\033[K" for line in lines) + "\033[J"
        )
    else:
        print("\n".join(lines), flush=True)
    sys.stdout.flush()


def main():
    args = parse_args()
    if args.speed > MAX_SPEED:
        print(f"速度上限 {MAX_SPEED}%，已下调", flush=True)
        args.speed = MAX_SPEED
    if args.home_speed > MAX_SPEED:
        args.home_speed = MAX_SPEED

    sides = [Side("left", args), Side("right", args)]
    quit_reader = None
    crashed = False
    try:
        ensure_buses()
        for side in sides:
            side.connect()

        quit_reader = QuitReader().__enter__()
        if args.live:
            for side in sides:
                if args.no_home:
                    side.enable_current()
                else:
                    side.home()
        now = time.monotonic()
        for side in sides:
            side.anchor(now)
        if not args.live:
            print("dry-run：不使能、不发指令；加 --live 实机运行", flush=True)

        is_tty = sys.stdout.isatty()
        period = 1.0 / max(1.0, args.hz)
        draw_period = 0.1 if is_tty else 1.0
        last_draw = 0.0
        start = time.monotonic()
        while True:
            now = time.monotonic()
            if quit_reader.pressed():
                break
            for side in sides:
                if side.following:
                    side.poll(now)
            if now - last_draw >= draw_period:
                draw(sides, now - start, is_tty)
                last_draw = now
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        crashed = True
        if args.live:
            for side in sides:
                if side.arm is not None:
                    try:
                        side.arm.electronic_emergency_stop()
                    except Exception:
                        pass
        print(f"错误：{exc}", file=sys.stderr, flush=True)
        return 1
    finally:
        if quit_reader is not None:
            quit_reader.__exit__(None, None, None)
        for side in sides:
            if not crashed:
                try:
                    side.stop()
                except Exception as exc:
                    print(f"[{side.name}] 停止时出错：{exc}", flush=True)
            side.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
