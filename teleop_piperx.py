#!/usr/bin/env python3
"""双侧 UMA 示教器 -> 双侧 Piper X 遥操作（单文件）。

    左：示教器 can_lh -> 机械臂 can_la
    右：示教器 can_rh -> 机械臂 can_ra

启动时核对 udev 规则里的 USB 序列号并拉起 DOWN 的 CAN 接口；--live 时
先使能双臂（未使能会因重力下垂），再以 home-speed 回 home-q（默认全零）。
E1/E2/E3 -> J1/J2/J3；IMU 用旋转矩阵累积相对旋转，再做轴名对齐：
IMU yaw -> J4、pitch -> J5、roll -> J6。实测旋转方向与 IMU 相反，
三轴符号默认 -1（左右臂相同）。

ESC / q 退出：停止跟随，把最后一次指令再发一遍并默认保持使能，因此
机械臂停在最后姿态；加 --disable-on-exit 才会失能（失能后会下垂）。

    uv run python teleop_piperx.py                 # dry-run
    uv run python teleop_piperx.py --live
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
MAX_IMU_STEP = math.radians(45.0)
RULES = Path(__file__).resolve().parent / "tools/udev/80-agilex-can.rules"

# 按实测：IMU yaw -> J4，IMU pitch -> J5，IMU roll -> J6。
IMU_TO_JOINT = np.array([
    [0.0, 0.0, 1.0],
    [0.0, 1.0, 0.0],
    [1.0, 0.0, 0.0],
])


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
    p.add_argument("--left-enc-signs", default="-1,1,-1",
                   help="左侧 E1,E2,E3 -> J1,J2,J3 符号")
    p.add_argument("--right-enc-signs", default="-1,-1,1",
                   help="右侧 E1,E2,E3 -> J1,J2,J3 符号"
                        "（右臂 J2/J3 与左臂相反，J1 同向）")
    p.add_argument("--left-imu-signs", default="-1,-1,-1",
                   help="左侧轴名对齐后 J4,J5,J6 的符号")
    p.add_argument("--right-imu-signs", default="-1,-1,-1",
                   help="右侧轴名对齐后 J4,J5,J6 的符号")
    p.add_argument("--smooth-tau", type=float, default=0.12,
                   help="编码器 EMA 时间常数（秒），默认 0.12")
    p.add_argument("--deadband", type=float, default=0.05,
                   help="编码器死区（度），默认 0.05")
    p.add_argument("--imu-tau", type=float, default=0.08,
                   help="IMU EMA 时间常数（秒），默认 0.08")
    p.add_argument("--imu-deadband", type=float, default=0.2,
                   help="IMU 死区（度），默认 0.2")
    p.add_argument("--max-step", type=float, default=0.02,
                   help="每周期最大关节变化（弧度），默认 0.02")
    p.add_argument("--max-follow", type=float, default=0.3,
                   help="指令与反馈最大偏差（弧度），默认 0.3")
    p.add_argument("--hz", type=float, default=50.0)
    p.add_argument("--disable-on-exit", action="store_true",
                   help="退出时失能（默认保持使能以维持最后姿态）")
    return p.parse_args()


def parse3(text, label):
    values = [float(v) for v in str(text).split(",")]
    if len(values) != 3:
        raise SystemExit(f"{label} 需要 3 个逗号分隔的数")
    return values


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
    arm.connect()
    return arm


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


def home_arm(arm, target, speed, tol_deg, timeout):
    """使能并 move_j 到 target，等到位后返回实际关节角。"""
    if not enable_arm(arm):
        raise RuntimeError("使能超时")
    arm.set_speed_percent(speed)
    arm.move_j(target)
    deadline = time.monotonic() + timeout
    err = float("inf")
    while time.monotonic() < deadline:
        q = read_q_or_none(arm, 0.3)
        if q is not None:
            err = max(
                abs(math.degrees(q[i] - target[i])) for i in range(6)
            )
            if err <= tol_deg:
                return q
        time.sleep(0.05)
    raise TimeoutError(
        f"回零超时，仍未到 {tol_deg:g}° 容差内（最后误差 {err:.1f}°）"
    )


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


# --------------------------------------------------------------------------- #
# 单侧
# --------------------------------------------------------------------------- #
class Side:
    def __init__(self, name, args):
        self.name = name
        self.args = args
        self.handle_can, self.arm_can = SIDES[name]
        self.enc_signs = parse3(
            args.left_enc_signs if name == "left" else args.right_enc_signs,
            "--enc-signs",
        )
        self.imu_signs = parse3(
            args.left_imu_signs if name == "left" else args.right_imu_signs,
            "--imu-signs",
        )
        table = ROBOT_JOINT_LIMIT_PRESET["piper_x"]
        self.lo = [table[f"joint{i}"][0] for i in range(1, 7)]
        self.hi = [table[f"joint{i}"][1] for i in range(1, 7)]

        self.handle = None
        self.arm = None
        self.q = None
        self.q_anchor = None
        self.q_cmd = None
        self.enc_prev = None
        self.enc_acc = None
        self.enc_filt = None
        self.quat_prev = None
        self.rot_acc = None
        self.rot_filt = None
        self.last_t = None
        self.last_sig = None
        self.last_change = 0.0
        self.following = False
        self.warning = ""
        self.resync = False

    def connect(self):
        self.handle = UmaBase.open(self.handle_can)
        deadline = time.monotonic() + 10.0
        state = self.handle.get_uma_state()
        while not handle_ready(state):
            if time.monotonic() > deadline:
                raise TimeoutError(f"{self.handle_can} 示教器未就绪")
            time.sleep(0.05)
            state = self.handle.get_uma_state()
        self.arm = open_arm(self.arm_can)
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
        self.q = home_arm(
            self.arm, target, min(self.args.home_speed, 10),
            self.args.home_tol, self.args.home_timeout,
        )
        self.arm.set_speed_percent(min(self.args.speed, MAX_SPEED))
        print(f"[{self.name}] 回零完成", flush=True)

    def enable_current(self):
        if not enable_arm(self.arm):
            raise RuntimeError(f"{self.name} 侧使能超时")
        self.arm.set_speed_percent(min(self.args.speed, MAX_SPEED))
        self.q = read_q(self.arm)

    def anchor(self, now):
        state = self.handle.get_uma_state()
        if not handle_ready(state):
            raise RuntimeError(f"{self.name} 侧示教器未就绪")
        self.q_anchor = [
            clamp(self.q[i], self.lo[i], self.hi[i]) for i in range(6)
        ]
        self.q_cmd = list(self.q)
        self.enc_prev = handle_enc(state)
        self.enc_acc = [0.0, 0.0, 0.0]
        self.enc_filt = [0.0, 0.0, 0.0]
        self.quat_prev = handle_quat(state)
        self.rot_acc = [0.0, 0.0, 0.0]
        self.rot_filt = [0.0, 0.0, 0.0]
        self.last_t = now
        self.last_sig = state_sig(state)
        self.last_change = now
        self.following = True
        self.resync = False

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
                self.following = False
                self.q_cmd = list(self.q)
                self.warning = f"控制器报错 status=0x{code:02X} err=0x{err:04X}"
                self.resync = True
                try:
                    self.arm.move_js([float(v) for v in self.q])
                except Exception:
                    pass
                return

        dt = max(1e-4, min(0.1, now - self.last_t))
        self.last_t = now
        enc = handle_enc(state)
        quat = handle_quat(state)

        if self.resync:
            # 数据中断后恢复：以当前值为新起点，不累计中断期间的跳变。
            self.enc_prev = list(enc)
            self.quat_prev = quat
            self.resync = False
            warning = "数据恢复，已重新同步"
        else:
            warning = ""
            enc_jump = False
            for i in range(3):
                step = wrap_to_pi(enc[i] - self.enc_prev[i])
                self.enc_prev[i] = enc[i]
                if abs(step) > MAX_ENC_STEP:
                    enc_jump = True
                    continue
                self.enc_acc[i] += step
                self.enc_filt[i] = filter_axis(
                    self.enc_filt[i], self.enc_acc[i], dt,
                    self.args.smooth_tau, math.radians(self.args.deadband),
                )
            if enc_jump:
                warning = "编码器单帧跳变，已忽略"

            R_prev = quat_to_mat(*self.quat_prev)
            R_now = quat_to_mat(*quat)
            step = so3_log(R_prev.T @ R_now)
            self.quat_prev = quat
            if float(np.linalg.norm(step)) > MAX_IMU_STEP:
                warning = "；".join(p for p in (warning, "IMU 单帧跳变，已忽略") if p)
            else:
                for i in range(3):
                    self.rot_acc[i] += float(step[i])
                    self.rot_filt[i] = filter_axis(
                        self.rot_filt[i], self.rot_acc[i], dt,
                        self.args.imu_tau,
                        math.radians(self.args.imu_deadband),
                    )

        imu_joint = IMU_TO_JOINT @ np.asarray(self.rot_filt)
        raw = list(self.q_anchor)
        for i in range(3):
            raw[i] += self.enc_signs[i] * self.enc_filt[i]
            raw[3 + i] += self.imu_signs[i] * float(imu_joint[i])
        target = [clamp(raw[i], self.lo[i], self.hi[i]) for i in range(6)]

        self.q_cmd = [
            clamp(
                self.q_cmd[i]
                + clamp(target[i] - self.q_cmd[i],
                        -self.args.max_step, self.args.max_step),
                self.lo[i], self.hi[i],
            )
            for i in range(6)
        ]
        if self.args.max_follow > 0:
            self.q_cmd = [
                clamp(self.q_cmd[i],
                      self.q[i] - self.args.max_follow,
                      self.q[i] + self.args.max_follow)
                for i in range(6)
            ]

        if self.args.live:
            self.arm.move_js([float(v) for v in self.q_cmd])
        self.warning = warning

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
        lines.append(f" {side.name:5s} J1..J6 {joints}  {side.warning}")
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
