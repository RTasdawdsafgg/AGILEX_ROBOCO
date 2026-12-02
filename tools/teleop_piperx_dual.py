#!/usr/bin/env python3
"""双侧 UMA 示教器 -> 双侧 Piper X 机械臂遥操作。

两侧固定映射（由 tools/udev/80-agilex-can.rules 按 USB 序列号绑定）：

    左侧：示教器 can_lh -> 机械臂 can_la
    右侧：示教器 can_rh -> 机械臂 can_ra

功能：
* 同时打开两侧示教器和机械臂；如果 CAN 接口的 USB 序列号与 udev 规则
  不一致，会直接报错，不会驱动错误的一侧。
* `--live` 启动时：使能两侧机械臂，以 --home-speed（<=10%）回零，然后
  开始跟随。加 --no-home 可跳过回零。
* 每侧 E1/E2/E3 -> J1/J2/J3。
* 默认 `--imu-mode world`：把 IMU 姿态映射到世界/基座坐标系下的末端
  姿态，并用 J4-J6 补偿 J1-J3 的旋转，J1 转动时末端朝向不会跟着转。
  腕部安装旋转默认 `--*-wrist-mount 90,0,90`、符号 `--*-wrist-signs 1,1,1`，
  与根目录右臂参考脚本 `teleop_piperx.py` 一致。
  `--imu-mode joint` 是旧的直接 J4-J6 映射。
* 所有编码器和 IMU 输入都会做解缠、死区和 EMA 滤波；目标再做
  --max-step 和 --max-follow 限幅。
* 速度硬上限 10%。
* 按 `q` 或 ESC 退出：双臂先保持当前位姿，再失能。Ctrl+C 同样处理。

空跑（默认，不发送电机/夹爪指令）：

    uv run python tools/teleop_piperx_dual.py

实机运行：

    uv run python tools/teleop_piperx_dual.py --live
    uv run python tools/teleop_piperx_dual.py --live --imu-mode world
    uv run python tools/teleop_piperx_dual.py --live --sides left
    uv run python tools/teleop_piperx_dual.py --self-test
"""

from __future__ import annotations

import argparse
import math
import os
import select
import shutil
import sys
import termios
import time
import tty
from types import SimpleNamespace

import numpy as np

# Direct execution from tools/ must be able to import the sibling modules.
HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

from piper_common import (  # noqa: E402
    CAN_PAIRS,
    ensure_can_buses,
    open_piper,
    read_arm_q,
    read_arm_q_or_none,
)
from show_handle import Screen, mmss, paint  # noqa: E402
from uma_sdk import UmaBase  # noqa: E402

from teleop_piperx_left import (  # noqa: E402
    AngleFilter,
    Gripper,
    PiperWrist,
    anchor_warnings,
    clamp,
    disable_motors,
    emergency_stop,
    enable_motors,
    handle_e,
    handle_enc_ready,
    handle_imu_ready,
    handle_ready,
    joint_limits,
    parse_pose,
    parse_signs,
    quat_to_rot,
    relative_rpy,
    rpy_to_rot,
    run_startup_home,
    so3_log,
    READY_Q,
)

SPEED_CAP = 10
HOME_SPEED_CAP = 10
DEFAULT_SPEED = 10
DEFAULT_HOME_SPEED = 5
GREEN = "\x1b[32m"
RED = "\x1b[31m"
YELLOW = "\x1b[33m"

DEFAULT_ENC_SIGNS = {
    "left": "-1,1,-1",
    # Right handle is the mirror of the left one. Verify at low speed.
    "right": "1,1,-1",
}
DEFAULT_IMU_SIGNS = {
    "left": "-1,-1,1",
    "right": "-1,-1,1",
}

ARM_STATUS_ZH = {
    0x00: "正常",
    0x01: "急停",
    0x02: "无解",
    0x03: "奇异位形",
    0x04: "目标超限",
    0x05: "关节通信错误",
    0x06: "刹车未释放",
    0x07: "碰撞",
    0x08: "示教超速",
    0x09: "关节状态错误",
    0x0A: "其他错误",
    0x0B: "示教记录中",
    0x0C: "示教执行中",
    0x0D: "示教暂停",
    0x0E: "主控温度过高",
    0x0F: "电阻温度过高",
    0xFF: "未知",
}


def mount_conjugate(R: np.ndarray, mount_rpy_deg) -> np.ndarray:
    """把 IMU 手柄坐标系下的旋转换到工具/腕部坐标系。

    与根目录 teleop_piperx.py 的 --wrist-mount 约定一致：
    Rm = Rz(yaw) @ Ry(pitch) @ Rx(roll)，R_tool = Rm.T @ R @ Rm。
    本机默认 90,0,90，对应 IMU pitch->J4、yaw->J5、roll->J6。
    """
    Rm = rpy_to_rot(*[math.radians(v) for v in mount_rpy_deg])
    return Rm.T @ R @ Rm


def err_code_zh(code: int) -> str:
    """Decode the Piper feedback err_code bitfield."""
    if code == 0:
        return "无"
    parts = []
    for i in range(6):
        if code & (1 << i):
            parts.append(f"J{i + 1} 通信异常")
    for i in range(6):
        if code & (1 << (8 + i)):
            parts.append(f"J{i + 1} 角度超限")
    return "；".join(parts) if parts else "未知故障"


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--sides", choices=("both", "left", "right"), default="both",
                   help="运行哪一侧：both=双侧，left=左，right=右（默认 both）")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--speed", type=int, default=DEFAULT_SPEED,
                   help=f"遥操作速度百分比，硬上限 {SPEED_CAP}%%")
    p.add_argument("--home-speed", type=int, default=DEFAULT_HOME_SPEED,
                   help=f"启动回零速度百分比，硬上限 {HOME_SPEED_CAP}%%")
    p.add_argument("--home-tol", type=float, default=1.0,
                   help="回零到位容差，单位度（默认 1.0）")
    p.add_argument("--home-timeout", type=float, default=60.0,
                   help="单臂回零超时，单位秒（默认 60）")
    p.add_argument(
        "--ready-q",
        default=",".join(f"{v:g}" for v in READY_Q),
        help="启动位姿（J1..J6，弧度）与遥操作锚点；"
             f"默认 {','.join(f'{v:g}' for v in READY_Q)}。"
             "传 0,0,0,0,0,0 可退回旧的零位回零（J2/J3 会贴着限位）",
    )
    p.add_argument("--no-home", action="store_true",
                   help="不回零，只使能并从当前位姿开始跟随")
    p.add_argument("--imu-mode", choices=("world", "joint"), default="world",
                   help="world：保持末端在世界/基座坐标系中的目标朝向，"
                        "用 J4-J6 补偿 J1-J3（默认）；"
                        "joint：把 IMU 增量直接加到 J4-J6")
    p.add_argument("--left-enc-signs", default=DEFAULT_ENC_SIGNS["left"],
                   help="左侧 E1,E2,E3 -> J1,J2,J3 的符号")
    p.add_argument("--right-enc-signs", default=DEFAULT_ENC_SIGNS["right"],
                   help="右侧 E1,E2,E3 -> J1,J2,J3 的符号")
    p.add_argument("--left-imu-signs", default=DEFAULT_IMU_SIGNS["left"],
                   help="joint 模式下左侧 IMU roll,pitch,yaw 符号")
    p.add_argument("--right-imu-signs", default=DEFAULT_IMU_SIGNS["right"],
                   help="joint 模式下右侧 IMU roll,pitch,yaw 符号")
    p.add_argument("--left-wrist-mount", default="90,0,90",
                   help="world 模式左侧 IMU 安装旋转 R,P,Y（度），"
                        "默认 90,0,90（与根目录 teleop_piperx.py 一致）")
    p.add_argument("--right-wrist-mount", default="90,0,90",
                   help="world 模式右侧 IMU 安装旋转 R,P,Y（度），"
                        "默认 90,0,90")
    p.add_argument("--left-wrist-signs", default="1,1,1",
                   help="world 模式左侧 J4,J5,J6 符号（1 或 -1）")
    p.add_argument("--right-wrist-signs", default="1,1,1",
                   help="world 模式右侧 J4,J5,J6 符号（1 或 -1）")
    p.add_argument("--left-wrist-invert", action="store_true",
                   help="world 模式左侧 IMU 旋转整体反向（安装朝向相反时用）")
    p.add_argument("--right-wrist-invert", action="store_true",
                   help="world 模式右侧 IMU 旋转整体反向")
    p.add_argument("--left-installation-pos", default="horizontal",
                   choices=("horizontal", "left", "right"),
                   help="左臂安装姿态")
    p.add_argument("--right-installation-pos", default="horizontal",
                   choices=("horizontal", "left", "right"),
                   help="右臂安装姿态")
    p.add_argument("--smooth-tau", type=float, default=0.15,
                   help="编码器 EMA 时间常数，单位秒（默认 0.15）")
    p.add_argument("--deadband", type=float, default=0.10,
                   help="编码器死区，单位度（默认 0.10）")
    p.add_argument("--imu-tau", type=float, default=0.12,
                   help="IMU EMA 时间常数，单位秒（默认 0.12）")
    p.add_argument("--imu-deadband", type=float, default=0.30,
                   help="IMU 死区，单位度（默认 0.30）")
    p.add_argument("--max-step", type=float, default=0.015,
                   help="每周期最大关节变化，单位弧度（默认 0.015）")
    p.add_argument("--max-follow", type=float, default=0.25,
                   help="指令与反馈之间允许的最大误差，单位弧度（默认 0.25）")
    p.add_argument("--max-wrist-residual", type=float, default=5.0,
                   help="腕部 IK 残差超过该角度时暂停本侧输出；0=不暂停（默认 5°）")
    p.add_argument("--hz", type=float, default=50.0,
                   help="控制循环频率（默认 50）")
    p.add_argument("--trigger-close", type=int, default=30,
                   help="扳机大于等于该百分比时夹爪闭合")
    p.add_argument("--trigger-open", type=int, default=10,
                   help="扳机小于等于该百分比时夹爪张开")
    p.add_argument("--gripper-open", type=float, default=0.07,
                   help="夹爪张开宽度，单位米（默认 0.07）")
    p.add_argument("--gripper-force", type=float, default=1.0,
                   help="夹爪力度，单位牛（默认 1.0）")
    p.add_argument("--no-gripper", action="store_true",
                   help="不初始化、不控制夹爪")
    p.add_argument("--live", action="store_true",
                   help="使能/回零/发送指令；不加此参数只做 dry-run")
    p.add_argument("--no-auto-can", action="store_true",
                   help="使用固定的 can 名称，不按帧 ID 自动识别")
    p.add_argument("--log", default=None,
                   help="把错误和状态变化追加到指定日志文件，便于排查间歇故障")
    p.add_argument("--no-color", action="store_true")
    p.add_argument("--self-test", action="store_true",
                   help="运行离线自检后退出")
    return p.parse_args(argv)


def selected_sides(args):
    if args.sides == "both":
        return ("left", "right")
    return (args.sides,)


def parse_three_floats(text: str, label: str):
    try:
        values = tuple(float(v) for v in str(text).split(","))
    except ValueError:
        raise SystemExit(f"[!] {label} 需要三个用逗号分隔的数字")
    if len(values) != 3:
        raise SystemExit(f"[!] {label} 需要三个用逗号分隔的数字")
    return values


# --------------------------------------------------------------------------- #
# quit key (q / ESC)
# --------------------------------------------------------------------------- #
class QuitReader:
    """Put stdin in cbreak mode and return True on q/Q/ESC."""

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

    def pressed(self) -> bool:
        if self.fd is None:
            return False
        try:
            ready, _, _ = select.select([self.fd], [], [], 0)
            if not ready:
                return False
            data = os.read(self.fd, 32)
        except OSError:
            return False
        return any(ch in data for ch in (b"q", b"Q", b"\x1b"))

    def __exit__(self, *_exc):
        if self.fd is not None and self.saved is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.saved)
            except termios.error:
                pass


# --------------------------------------------------------------------------- #
# one side
# --------------------------------------------------------------------------- #
class Side:
    def __init__(self, name: str, args):
        self.name = name
        self.args = args
        self.handle_can, self.arm_can = CAN_PAIRS[name]
        self.handle = None
        self.robot = None
        self.effector = None
        self.gripper = None

        self.wrist = PiperWrist(args.robot)
        self.lo, self.hi = joint_limits(args.robot)
        self.enc_signs = parse_signs(
            args.left_enc_signs if name == "left" else args.right_enc_signs,
            f"--{name}-enc-signs",
        )
        self.imu_signs = parse_signs(
            args.left_imu_signs if name == "left" else args.right_imu_signs,
            f"--{name}-imu-signs",
        )
        self.wrist_mount = parse_three_floats(
            args.left_wrist_mount if name == "left" else args.right_wrist_mount,
            f"--{name}-wrist-mount",
        )
        self.wrist_signs = parse_signs(
            args.left_wrist_signs if name == "left" else args.right_wrist_signs,
            f"--{name}-wrist-signs",
        )
        self.wrist_invert = (
            args.left_wrist_invert
            if name == "left" else args.right_wrist_invert
        )
        self.installation_pos = (
            args.left_installation_pos
            if name == "left" else args.right_installation_pos
        )

        self.q = None
        self.q_anchor = None
        self.q_cmd = None
        self.target = None
        self.R_imu_base = None
        self.R_anchor = None
        self.enc_filter = AngleFilter(
            args.smooth_tau, math.radians(args.deadband)
        )
        self.imu_filter = AngleFilter(
            args.imu_tau, math.radians(args.imu_deadband)
        )
        self.d_enc = [0.0, 0.0, 0.0]
        self.d_rpy = [0.0, 0.0, 0.0]
        self.rpy = np.zeros(3)
        self.limit_flags = [False] * 6
        self.anchor_notes = []
        self.anchor_mode = "-"
        self.following = False
        self.motors_on = False
        self.trigger = 0
        self.gripper_text = "--"
        self.warning = ""
        self.stale = False
        self.last_sig = None
        self.last_change = 0.0
        self.teleop_start = None
        self.fw = {}
        self.profile = None
        self.shutdown_note = ""
        self.arm_status = -1
        self.motion_status = -1
        self.err_code = 0
        self.enables = None
        self._log_key = None

    # ---- connect ---------------------------------------------------------
    def connect_handle(self):
        self.handle = UmaBase.open(self.handle_can)
        deadline = time.monotonic() + 10.0
        state = self.handle.get_uma_state()
        while not handle_ready(state):
            if time.monotonic() > deadline:
                raise TimeoutError(
                    f"{self.name} 侧示教器 {self.handle_can} 未就绪"
                    f"（mt_sensor_get={state.mt_sensor_get}, "
                    f"imu_orientation_get={state.imu_orientation_get}）"
                )
            time.sleep(0.05)
            state = self.handle.get_uma_state()

    def connect_arm(self):
        self.robot, fw, profile = open_piper(self.arm_can, self.args.robot)
        self.fw = fw
        self.profile = profile
        self.q = read_arm_q(self.robot)
        pos = {
            "horizontal": self.robot.OPTIONS.INSTALLATION_POS.HORIZONTAL,
            "left": self.robot.OPTIONS.INSTALLATION_POS.LEFT,
            "right": self.robot.OPTIONS.INSTALLATION_POS.RIGHT,
        }[self.installation_pos]
        self.robot.set_installation_pos(pos)
        self.robot.set_speed_percent(self.args.home_speed)
        if not self.args.no_gripper:
            try:
                self.effector = self.robot.init_effector(
                    self.robot.OPTIONS.EFFECTOR.AGX_GRIPPER
                )
                self.gripper = Gripper(
                    self.effector,
                    self.args.gripper_open,
                    self.args.gripper_force,
                    self.args.trigger_close,
                    self.args.trigger_open,
                )
            except Exception as exc:
                print(
                    f"[{self.name}] 夹爪初始化失败，将继续但不控制夹爪：{exc}",
                    file=sys.stderr,
                )
        try:
            self.motors_on = all(self.robot.get_joints_enable_status_list())
        except Exception:
            self.motors_on = False

    # ---- startup ---------------------------------------------------------
    def home(self):
        home_args = SimpleNamespace(
            robot=self.args.robot,
            installation_pos=self.installation_pos,
            home_tol=self.args.home_tol,
            home_timeout=self.args.home_timeout,
        )
        ok, q_home, reason = run_startup_home(
            self.robot,
            home_args,
            self.args.home_speed,
            target=self.args.ready_q,
        )
        if not ok:
            return False, reason
        self.q = q_home
        self.robot.set_speed_percent(self.args.speed)
        self.motors_on = True
        return True, ""

    def enable_current(self):
        if not enable_motors(self.robot):
            return False, "使能超时"
        self.robot.set_speed_percent(self.args.speed)
        try:
            self.q = read_arm_q(self.robot)
        except TimeoutError as exc:
            return False, f"使能后没有关节反馈：{exc}"
        self.motors_on = True
        return True, ""

    def anchor(self):
        state = self.handle.get_uma_state()
        if not handle_ready(state):
            raise RuntimeError(f"{self.name} 侧示教器数据丢失，无法建立锚点")
        o = state.imu_orientation_state
        self.R_imu_base = quat_to_rot(o.w, o.x, o.y, o.z)
        now = time.monotonic()
        self.enc_filter.reset(handle_e(state), now)
        self.imu_filter.reset([0.0, 0.0, 0.0], now)

        home_anchor = self.args.live and not self.args.no_home
        actual_q = list(self.q)
        # Anchor on the measured pose, clamped into the preset limits. It used
        # to be hard-coded to all zeros after homing, but the stock zero pose
        # sits exactly on the J2 lower / J3 upper limit, so that anchor left
        # no travel in one direction for either joint and they looked stuck.
        self.q_anchor = [
            clamp(actual_q[i], self.lo[i], self.hi[i]) for i in range(6)
        ]
        self.R_anchor = self.wrist.full_rot(actual_q)
        self.anchor_notes = anchor_warnings(self.q_anchor, self.lo, self.hi)
        self.anchor_mode = "启动位姿" if home_anchor else "当前位姿"
        self.q_cmd = list(actual_q)
        self.target = list(actual_q)
        self.d_enc = [0.0, 0.0, 0.0]
        self.d_rpy = [0.0, 0.0, 0.0]
        self.limit_flags = [False] * 6
        self.trigger = int(clamp(float(state.handle_state.trigger), 0, 100))
        self.last_sig = (
            tuple(state.mt_sensor_get[i] for i in (1, 2, 3)),
            state.imu_orientation_get,
        )
        self.last_change = now
        self.stale = False
        self.following = True
        self.teleop_start = now
        if self.gripper is not None:
            try:
                self.gripper_text = self.gripper.force_sync(
                    self.trigger, self.motors_on, not self.args.live
                )
            except Exception as exc:
                self.gripper_text = "错误"
                self.warning = f"夹爪命令失败: {exc}"
        return now

    # ---- per-cycle -------------------------------------------------------
    def _read_arm_status(self):
        try:
            st = self.robot.get_arm_status()
            if st is not None:
                self.arm_status = int(getattr(st.msg, "arm_status", -1))
                self.motion_status = int(
                    getattr(st.msg, "motion_status", -1)
                )
                self.err_code = int(
                    getattr(st.msg, "err_code", 0) or 0
                )
        except Exception:
            pass
        try:
            self.enables = self.robot.get_joints_enable_status_list()
        except Exception:
            self.enables = None

    def _status_warning(self) -> str:
        if not self.args.live:
            return ""
        parts = []
        if self.arm_status not in (-1, 0):
            parts.append(
                "机械臂状态异常："
                + ARM_STATUS_ZH.get(
                    self.arm_status, f"未知(0x{self.arm_status:02X})"
                )
                + "（请复位或断电重启后重试）"
            )
        if self.err_code:
            parts.append(
                f"控制器故障码 0x{self.err_code:04X}"
                f"（{err_code_zh(self.err_code)}）"
                "（请记录故障码并检查对应关节）"
            )
        if (
            self.following
            and self.enables is not None
            and not all(self.enables)
        ):
            off = [
                f"J{i + 1}" for i, on in enumerate(self.enables) if not on
            ]
            parts.append(
                "以下关节电机未使能："
                + ", ".join(off)
                + "（检查该关节供电/驱动或复位急停）"
            )
        return "；".join(parts)

    def poll(self, now: float):
        state = self.handle.get_uma_state()
        ready = handle_ready(state)
        enc = handle_e(state) if handle_enc_ready(state) else None
        self.trigger = int(clamp(float(state.handle_state.trigger), 0, 100))
        self._read_arm_status()
        status_warning = self._status_warning()

        sig = (
            tuple(state.mt_sensor_get[i] for i in (1, 2, 3)),
            state.imu_orientation_get,
        )
        if sig != self.last_sig:
            self.last_sig = sig
            self.last_change = now
        self.stale = (now - self.last_change) > 0.3

        q_now = read_arm_q_or_none(self.robot, 0.10)
        if q_now is not None:
            self.q = q_now

        # If the controller reports a fault or one joint's motor drops out,
        # stop following this side and hold instead of dragging the joint.
        controller_fault = (
            self.arm_status not in (-1, 0) or bool(self.err_code)
        )
        motor_dropout = (
            self.enables is not None and not all(self.enables)
        )
        if (
            self.args.live
            and self.following
            and (controller_fault or motor_dropout)
        ):
            self.following = False
            if self.q is not None:
                try:
                    self.robot.move_js([float(v) for v in self.q])
                except Exception:
                    pass
            self.warning = status_warning
            self._gripper_step()
            return

        if not self.following:
            return

        if enc is not None:
            self.d_enc = self.enc_filter.update(enc, now)
        if self.R_imu_base is not None and handle_imu_ready(state):
            self.rpy = relative_rpy(state, self.R_imu_base)
            self.d_rpy = self.imu_filter.update(self.rpy, now)

        if not ready or self.stale:
            self.warning = "；".join(
                part for part in (
                    status_warning,
                    "手柄数据超时，保持不动（检查示教器供电/CAN 线）",
                )
                if part
            )
            self._gripper_step()
            return
        if q_now is None or self.q is None:
            self.warning = "；".join(
                part for part in (
                    status_warning,
                    "机械臂反馈超时，保持不动（检查机械臂供电/CAN 线）",
                )
                if part
            )
            self._gripper_step()
            return

        raw = list(self.q_anchor)
        for i in range(3):
            raw[i] += self.enc_signs[i] * self.d_enc[i]
        q123 = [clamp(raw[i], self.lo[i], self.hi[i]) for i in range(3)]

        wrist_warning = ""
        if self.args.imu_mode == "world":
            # Match the right-arm reference teleop_piperx.py: rotate the IMU
            # delta from the handle frame into the tool/wrist frame before
            # solving J4-J6. Without this 90,0,90 mount the wrist is asked for
            # the wrong orientation and J4 quickly pins at its limit.
            R_delta = rpy_to_rot(*self.d_rpy)
            if self.wrist_invert:
                R_delta = R_delta.T
            R_w = mount_conjugate(R_delta, self.wrist_mount)
            R_target = self.R_anchor @ R_w
            R_wrist = self.wrist.wrist_base_rot(q123).T @ R_target
            q456, _residual = self.wrist.solve_wrist(
                R_wrist, self.q_cmd[3:6]
            )
            q456 = np.clip(
                np.asarray(q456, dtype=float)
                * np.asarray(self.wrist_signs, dtype=float),
                self.lo[3:6],
                self.hi[3:6],
            )
            residual = float(
                np.linalg.norm(
                    so3_log(R_wrist @ self.wrist.wrist_rot(q456).T)
                )
            )
            raw[3:6] = [float(v) for v in q456]
            if residual > math.radians(3.0):
                at_limit = [
                    f"J{4 + i}"
                    for i, value in enumerate(q456)
                    if value <= self.lo[3 + i] + 1e-4
                    or value >= self.hi[3 + i] - 1e-4
                ]
                detail = (
                    "已达限位：" + ", ".join(at_limit)
                    if at_limit else "目标姿态不可达"
                )
                wrist_warning = (
                    "腕部 IK 残差 "
                    f"{math.degrees(residual):.1f}°（{detail}）；"
                    "请减小 J1 转动范围、重新锚点，或改用 --imu-mode joint"
                )
        else:
            for i in range(3):
                raw[3 + i] += self.imu_signs[i] * self.d_rpy[i]

        if (
            self.args.live
            and self.args.imu_mode == "world"
            and self.args.max_wrist_residual > 0
            and math.degrees(residual) > self.args.max_wrist_residual
        ):
            self.warning = (
                (wrist_warning + "；" if wrist_warning else "")
                + "腕部目标不可达，已暂停本侧输出；"
                "请把示教器转回可工作范围"
            )
            self.q_cmd = list(self.q)
            self.target = list(self.q)
            self.limit_flags = [False] * 6
            try:
                self.robot.move_js([float(v) for v in self.q])
            except Exception:
                pass
            self._gripper_step()
            return

        target = [clamp(raw[i], self.lo[i], self.hi[i]) for i in range(6)]
        self.limit_flags = [
            abs(raw[i] - target[i]) > 1e-9 for i in range(6)
        ]
        self.target = target
        self.q_cmd = [
            clamp(
                self.q_cmd[i]
                + clamp(
                    target[i] - self.q_cmd[i],
                    -self.args.max_step,
                    self.args.max_step,
                ),
                self.lo[i],
                self.hi[i],
            )
            for i in range(6)
        ]
        if self.q is not None and self.args.max_follow > 0:
            self.q_cmd = [
                clamp(
                    self.q_cmd[i],
                    self.q[i] - self.args.max_follow,
                    self.q[i] + self.args.max_follow,
                )
                for i in range(6)
            ]
            self.q_cmd = [
                clamp(self.q_cmd[i], self.lo[i], self.hi[i])
                for i in range(6)
            ]

        if self.args.live:
            try:
                self.robot.move_js([float(v) for v in self.q_cmd])
                self.warning = "；".join(
                    part for part in (status_warning, wrist_warning) if part
                )
            except Exception as exc:
                self.following = False
                emergency_stop(self.robot)
                raise RuntimeError(
                    f"{self.name} 侧机械臂指令发送失败: {exc}"
                ) from exc
        else:
            self.warning = "；".join(
                part for part in (status_warning, wrist_warning) if part
            )

        self._gripper_step()

    def _gripper_step(self):
        if self.gripper is None:
            return
        try:
            self.gripper_text = self.gripper.step(
                self.trigger,
                self.motors_on and self.following,
                not self.args.live,
            )
        except Exception as exc:
            self.gripper.effector = None
            self.gripper_text = "错误"
            self.warning = "；".join(
                part for part in (self.warning, f"夹爪命令失败: {exc}") if part
            )

    # ---- shutdown --------------------------------------------------------
    def hold_and_disable(self):
        if self.robot is None:
            return
        if self.q is not None:
            try:
                self.robot.move_js([float(v) for v in self.q])
            except Exception:
                pass
        if disable_motors(self.robot):
            self.motors_on = False
            self.shutdown_note = "电机已失能"
        else:
            self.shutdown_note = "失能未确认，请立即检查机械臂"
        self.following = False

    def fatal_stop(self):
        if self.args.live and self.robot is not None:
            emergency_stop(self.robot)
            self.motors_on = False
            self.shutdown_note = "已发送电子急停"
        self.following = False

    def close(self):
        if self.handle is not None:
            try:
                self.handle.disconnect()
            except Exception:
                pass
            self.handle = None
        if self.robot is not None:
            try:
                self.robot.disconnect()
            except Exception:
                pass
            self.robot = None


# --------------------------------------------------------------------------- #
# rendering
# --------------------------------------------------------------------------- #
def render(sides, elapsed: float, cols: int, color: bool) -> str:
    rule = "─" * max(20, min(cols - 1, 126))
    lines = [
        " 双侧 UMA 示教器 -> 双侧 Piper X 遥操作"
        f"    {mmss(elapsed)}    q/ESC = 退出并失能",
        rule,
    ]
    for side in sides:
        label = "左侧" if side.name == "left" else "右侧"
        paused = "已暂停本侧输出" in side.warning
        state_color = GREEN if side.following and not paused else YELLOW
        state_text = (
            "已暂停" if paused else ("跟随中" if side.following else "空闲")
        )
        motor = "已使能" if side.motors_on else "未使能"
        status_text = ARM_STATUS_ZH.get(side.arm_status)
        if status_text is None:
            status_text = (
                "未知" if side.arm_status < 0
                else f"未知(0x{side.arm_status:02X})"
            )
        lines.append(
            paint(state_color, f" {label}", color)
            + f" 示教={side.handle_can} 机械臂={side.arm_can}"
            + f"  固件={side.fw.get('software_version', '?')}"
            + f"  电机={motor}  状态={state_text}"
            + f"  控制器={status_text}  故障码=0x{side.err_code:04X}"
        )
        if side.q is None:
            lines.append("  机械臂：等待反馈 ...")
        else:
            lines.append(
                "  关节  "
                + "  ".join(
                    f"J{i + 1}={math.degrees(v):+7.2f}"
                    for i, v in enumerate(side.q)
                )
                + " °"
            )
            if side.target is not None:
                lines.append(
                    "  目标  "
                    + "  ".join(
                        f"J{i + 1}={math.degrees(v):+7.2f}"
                        for i, v in enumerate(side.target)
                    )
                    + " °"
                )
        if side.q is not None:
            enc = "  ".join(
                f"E{i + 1}={math.degrees(side.d_enc[i]):+6.2f}"
                for i in range(3)
            )
            imu = "  ".join(
                f"{n}={math.degrees(side.d_rpy[i]):+6.2f}"
                for i, n in enumerate(("横滚", "俯仰", "偏航"))
            )
            lines.append(f"  输入  编码器 {enc}  IMU {imu}")
        if side.anchor_notes:
            lines.append(
                paint(
                    YELLOW,
                    f"  锚点({side.anchor_mode})行程不足：" + "；".join(side.anchor_notes),
                    color,
                )
            )
        lines.append(
            f"  夹爪 {side.gripper_text:<6}  扳机={side.trigger:3d}%"
            f"  方向 编码器={side.enc_signs} IMU={side.imu_signs}"
        )
        if (
            side.args.live
            and side.enables is not None
            and not all(side.enables)
        ):
            off = [
                f"J{i + 1}" for i, on in enumerate(side.enables) if not on
            ]
            lines.append(
                paint(RED, "  电机未使能：" + ", ".join(off), color)
            )
        if side.limit_flags and any(side.limit_flags):
            lim = [f"J{i + 1}" for i, flag in enumerate(side.limit_flags) if flag]
            lines.append(
                paint(YELLOW, "  关节限位，目标已截断：" + ", ".join(lim), color)
            )
        if side.stale:
            lines.append(paint(RED, "  手柄数据超时", color))
        if side.warning:
            lines.append(paint(RED, "  错误：" + side.warning, color))
        lines.append("")
    lines.append(rule)
    lines.append(
        " 空跑：不发送电机/夹爪指令    实机：--live    "
        "IMU 模式：" + (sides[0].args.imu_mode if sides else "?")
    )
    return "\n".join(lines)


# --------------------------------------------------------------------------- #
# self test
# --------------------------------------------------------------------------- #
def self_test() -> int:
    ok = SPEED_CAP == 10 and HOME_SPEED_CAP == 10
    if not ok:
        print("失败：速度上限不是 10%")

    # The startup anchor must sit inside the preset limits with travel on
    # both sides of every joint, otherwise E1..E3 look dead in one direction.
    lo, hi = joint_limits("piper_x")
    bad = [
        f"J{i + 1}" for i in range(6) if not lo[i] <= READY_Q[i] <= hi[i]
    ]
    if bad:
        print("失败：启动位姿超出 piper_x 关节限位：" + ", ".join(bad))
        ok = False
    tight = [
        f"J{i + 1}={math.degrees(min(down, up)):.1f}°"
        for i, (down, up) in enumerate(
            (READY_Q[i] - lo[i], hi[i] - READY_Q[i]) for i in range(6)
        )
        if min(down, up) < math.radians(15.0)
    ]
    if tight:
        print("失败：启动位姿留出的行程不足（<15°）：" + ", ".join(tight))
        ok = False

    wrist = PiperWrist("piper_x")
    q0 = np.array(READY_Q, dtype=float)
    R0 = wrist.full_rot(q0)
    q123 = [0.5, q0[1], q0[2]]
    R_wrist = wrist.wrist_base_rot(q123).T @ R0
    q456, residual = wrist.solve_wrist(R_wrist, q0[3:])
    full = wrist.full_rot(q123 + [float(v) for v in q456])
    err = float(np.linalg.norm(so3_log(R0 @ full.T)))
    if residual > math.radians(1.0) or err > math.radians(1.0):
        print(
            "失败：世界坐标腕部补偿不正确："
            f"残差={math.degrees(residual):.3f}°，"
            f"整体误差={math.degrees(err):.3f}°"
        )
        ok = False

    # The reference wrist mount 90,0,90 must turn an IMU pitch delta into
    # J4 motion (not into a J4 limit).
    R_w = mount_conjugate(rpy_to_rot(0.0, 0.2, 0.0), (90.0, 0.0, 90.0))
    R_wrist = wrist.wrist_base_rot(q0[:3]).T @ (R0 @ R_w)
    q456, mount_res = wrist.solve_wrist(R_wrist, q0[3:])
    if mount_res > math.radians(1.0) or abs(math.degrees(q456[0])) < 5.0:
        print(
            "失败：腕部安装旋转 90,0,90 没有把 IMU pitch 正确映射到 J4："
            f"J4={math.degrees(q456[0]):.2f}°，残差={math.degrees(mount_res):.3f}°"
        )
        ok = False

    print("自检：", "通过" if ok else "失败")
    return 0 if ok else 1


def log_side_changes(log_f, side: Side):
    """Append a line when a side's error/status state changes."""
    if log_f is None:
        return
    key = (
        side.warning,
        side.arm_status,
        side.motion_status,
        side.err_code,
        tuple(side.enables) if side.enables is not None else None,
        tuple(side.limit_flags),
        side.stale,
    )
    if key == side._log_key:
        return
    side._log_key = key
    q_text = (
        " ".join(
            f"J{i + 1}={math.degrees(v):+.2f}"
            for i, v in enumerate(side.q)
        )
        if side.q is not None
        else "无反馈"
    )
    target_text = (
        " ".join(
            f"J{i + 1}={math.degrees(v):+.2f}"
            for i, v in enumerate(side.target)
        )
        if side.target is not None
        else "无"
    )
    d_enc_text = " ".join(
        f"dE{i + 1}={math.degrees(v):+.2f}"
        for i, v in enumerate(side.d_enc)
    )
    d_imu_text = " ".join(
        f"d{n}={math.degrees(v):+.2f}"
        for n, v in zip(("R", "P", "Y"), side.d_rpy)
    )
    limit_text = (
        "限位截断[" + ",".join(
            f"J{i + 1}" for i, flag in enumerate(side.limit_flags) if flag
        ) + "]"
        if any(side.limit_flags)
        else "限位截断=无"
    )
    log_f.write(
        f"{time.strftime('%Y-%m-%d %H:%M:%S')} "
        f"[{'左' if side.name == 'left' else '右'}] "
        f"错误={side.warning or '无'} "
        f"arm_status={side.arm_status} motion={side.motion_status} "
        f"err=0x{side.err_code:04X}"
        f"({err_code_zh(side.err_code)}) "
        f"电机={side.enables} 关节={q_text} "
        f"目标={target_text} {d_enc_text} {d_imu_text} "
        f"{limit_text} stale={int(bool(side.stale))}\n"
    )


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def main() -> int:
    args = parse_args()
    if args.self_test:
        return self_test()

    if args.speed > SPEED_CAP:
        print(f"[!] --speed 不能超过 {SPEED_CAP}%", file=sys.stderr)
        return 2
    if args.home_speed > HOME_SPEED_CAP:
        print(
            f"[!] --home-speed 不能超过 {HOME_SPEED_CAP}%",
            file=sys.stderr,
        )
        return 2
    if args.home_tol <= 0 or args.home_timeout <= 0:
        print("[!] --home-tol 和 --home-timeout 必须大于 0", file=sys.stderr)
        return 2
    if args.max_step <= 0 or args.max_follow < 0:
        print("[!] --max-step 必须大于 0，--max-follow 不能小于 0",
              file=sys.stderr)
        return 2
    if args.max_wrist_residual < 0:
        print("[!] --max-wrist-residual 不能小于 0", file=sys.stderr)
        return 2
    if args.hz <= 0:
        print("[!] --hz 必须大于 0", file=sys.stderr)
        return 2
    if not 0 <= args.trigger_open < args.trigger_close <= 100:
        print("[!] 需要满足 0 <= --trigger-open < --trigger-close <= 100",
              file=sys.stderr)
        return 2
    ready_q = parse_pose(args.ready_q)
    args.ready_q = ready_q

    sides = [Side(name, args) for name in selected_sides(args)]
    all_sides = sides

    if not args.no_home:
        for side in sides:
            bad = [
                f"J{i + 1}={math.degrees(ready_q[i]):+.1f}°"
                for i in range(6)
                if not side.lo[i] <= ready_q[i] <= side.hi[i]
            ]
            if bad:
                print(
                    "[!] --ready-q 超出 piper_x 关节限位："
                    + ", ".join(bad),
                    file=sys.stderr,
                )
                return 2

    # ---- bus detection (same-side only, serial-verified) ------------------
    try:
        for side in sides:
            handle_hint, arm_hint = CAN_PAIRS[side.name]
            handle_can, arm_can = ensure_can_buses(
                handle_hint,
                arm_hint,
                auto_detect=not args.no_auto_can,
            )
            side.handle_can = handle_can
            side.arm_can = arm_can
    except RuntimeError as exc:
        print(f"[!] {exc}", file=sys.stderr)
        return 2

    # ---- handles first: both must be alive before any arm is touched ------
    try:
        for side in sides:
            name = "左侧" if side.name == "left" else "右侧"
            print(f"[{name}] 正在打开示教器 {side.handle_can} ...", flush=True)
            side.connect_handle()
    except Exception as exc:
        print(f"[!] 示教器打开失败：{exc}", file=sys.stderr)
        for side in all_sides:
            side.close()
        return 2

    # ---- arms -------------------------------------------------------------
    try:
        for side in sides:
            name = "左侧" if side.name == "left" else "右侧"
            print(f"[{name}] 正在打开机械臂 {side.arm_can} ...", flush=True)
            side.connect_arm()
    except Exception as exc:
        print(f"[!] 机械臂打开失败：{exc}", file=sys.stderr)
        for side in all_sides:
            side.close()
        return 2

    print()
    print(f"遥操作速度：{args.speed}%（硬上限 {SPEED_CAP}%）")
    print(f"回零速度  ：{args.home_speed}%（硬上限 {HOME_SPEED_CAP}%）")
    print(f"IMU 模式  ：{args.imu_mode}")
    print(
        "启动位姿  ："
        + "  ".join(
            f"J{i + 1}={math.degrees(v):+.1f}" for i, v in enumerate(ready_q)
        )
        + " °"
        if not args.no_home
        else "启动位姿  ：--no-home（按当前位姿建锚点）"
    )
    for side in sides:
        name = "左侧" if side.name == "left" else "右侧"
        print(
            f"{name}：示教={side.handle_can} 机械臂={side.arm_can}"
            f"  固件={side.fw.get('software_version', '?')}"
            f"  安装={side.installation_pos}"
            f"  方向 编码器={side.enc_signs} IMU={side.imu_signs}"
            f"  腕部安装={side.wrist_mount} 腕部符号={side.wrist_signs}"
            f"{' 腕部反向' if side.wrist_invert else ''}"
        )
        if not args.no_home:
            notes = anchor_warnings(ready_q, side.lo, side.hi)
            if notes:
                print(f"       [!] 锚点行程不足：{'；'.join(notes)}")
    print(
        "电机      ："
        + "  ".join(
            f"{'左' if s.name == 'left' else '右'}={'已使能' if s.motors_on else '未使能'}"
            for s in sides
        )
    )

    # ---- startup motion ---------------------------------------------------
    if args.live:
        for side in sides:
            name = "左侧" if side.name == "left" else "右侧"
            if args.no_home:
                print(
                    f"[{name}] 正在使能，从当前位姿开始跟随（--no-home）...",
                    flush=True,
                )
                ok, reason = side.enable_current()
            else:
                print(
                    f"[{name}] 正在使能，并以 {args.home_speed}% 速度回零 ...",
                    flush=True,
                )
                ok, reason = side.home()
            if not ok:
                print(f"[!] {name}启动失败：{reason}", file=sys.stderr)
                for other in all_sides:
                    if other.robot is not None:
                        emergency_stop(other.robot)
                for other in all_sides:
                    other.close()
                return 2

    # Capture both anchors together, after both arms are ready.
    try:
        for side in sides:
            side.anchor()
    except Exception as exc:
        print(f"[!] 建立跟随锚点失败：{exc}", file=sys.stderr)
        for other in all_sides:
            other.fatal_stop()
            other.close()
        return 2

    log_f = None
    if args.log:
        try:
            log_f = open(args.log, "a", encoding="utf-8", buffering=1)
            log_f.write(
                f"\n===== {time.strftime('%Y-%m-%d %H:%M:%S')} "
                "teleop_piperx_dual 启动 =====\n"
            )
        except OSError as exc:
            print(f"[!] 无法打开日志文件 {args.log}：{exc}", file=sys.stderr)
            for side in all_sides:
                side.close()
            return 2

    if args.live:
        print("开始跟随；按 q 或 ESC 退出并失能双臂。")
    else:
        print("空跑：只计算目标；按 q 或 ESC 退出。")
    print()

    start = time.monotonic()
    last_draw = 0.0
    period = 1.0 / max(1.0, args.hz)
    exit_note = ""
    fatal = False
    last_shutdown = []

    try:
        with Screen(color=not args.no_color, interactive=True) as screen, \
                QuitReader() as keys:
            while True:
                now = time.monotonic()
                for side in sides:
                    side.poll(now)
                    log_side_changes(log_f, side)
                if keys.pressed():
                    exit_note = "q/ESC"
                    break
                if now - last_draw >= 0.1:
                    cols = shutil.get_terminal_size((120, 40)).columns
                    screen.draw(
                        render(sides, now - start, cols, screen.color)
                    )
                    last_draw = now
                time.sleep(period)
    except KeyboardInterrupt:
        exit_note = "Ctrl+C"
    except Exception as exc:
        fatal = True
        exit_note = f"fatal: {exc}"
        print(f"\n[!] 致命错误：{exc}", file=sys.stderr)
    finally:
        for side in sides:
            if fatal:
                side.fatal_stop()
            elif args.live:
                side.hold_and_disable()
            last_shutdown.append((side.name, side.shutdown_note))
        for side in sides:
            side.close()
        if log_f is not None:
            try:
                log_f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} 退出：{exit_note}\n")
                log_f.close()
            except Exception:
                pass

    print(f"退出（{exit_note or '正常结束'}）")
    for name, note in last_shutdown:
        label = "左侧" if name == "left" else "右侧"
        print(f"  {label}：{note or '已关闭'}")
    return 130 if exit_note.startswith("fatal") else 0


if __name__ == "__main__":
    raise SystemExit(main())
