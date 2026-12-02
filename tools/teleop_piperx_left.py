#!/usr/bin/env python3
"""UMA left handle -> Piper X left arm teleoperation.

What it does
------------
* Auto-detects which CAN interface is the teaching handle (master) and which
  is the Piper X arm (slave) by sniffing frame IDs; no frames are sent.
* E1/E2/E3 -> J1/J2/J3 by direct joint delta (same scheme as
  teleop_piperx_direct.py, but J1 is inverted because J1 runs backwards on
  this left arm).
* IMU roll/pitch/yaw (relative to the start pose) -> J4/J5/J6.
  The default `--imu-mode joint` adds the IMU delta directly to the wrist
  joints, so rotating J1 also rotates the flange. `--imu-mode world` keeps
  the flange orientation in the base frame and solves J4/J5/J6 to compensate
  J1-J3 rotation.
* With --live, startup immediately enables all motors and moves all six
  joints to the ready pose (--ready-q, default 0,0.8,-0.8,0,0.5,0 rad) at
  --home-speed (default 10%), then starts following from that pose. The stock
  zero pose sits exactly on the J2/J3 limits (J2 >= 0, J3 <= 0), so anchoring
  there would leave one direction of each joint unusable; the ready pose
  leaves travel on both sides. Use --ready-q 0,0,0,0,0,0 for the old homing
  behaviour, or --no-home to enable and follow from the current pose.
* Trigger pressed -> gripper closes; trigger released -> gripper opens.
* Double-click the inner key to toggle the motor enable state:
    ON  -> double-click : stop following and disable all motors.
    OFF -> double-click : enable all motors, capture the current pose as the
                          new anchor, start following (no second homing).
  Disabling the motors removes the holding torque, so the arm may sink.
* Speed is hard-capped at 20%; startup homing is hard-capped at 10%.
* ESC exits. On exit the last measured pose is commanded (motors stay
  enabled), so the arm holds instead of jumping.

Run from the repository root:

    .venv/bin/python tools/teleop_piperx_left.py                 # dry run
    .venv/bin/python tools/teleop_piperx_left.py --live          # drive arm
    .venv/bin/python tools/teleop_piperx_left.py --live --imu-mode world
    .venv/bin/python tools/teleop_piperx_left.py --live --imu-signs -1,-1,1
    .venv/bin/python tools/teleop_piperx_left.py --self-test     # offline math

The key gestures are only acted on when --live is given; without it the
script computes and displays everything but sends no motor/gripper command.
"""

from __future__ import annotations

import argparse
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
from pyAgxArm.utiles.mdh_kinematics import get_mdh
from uma_sdk import UmaBase

from piper_common import (
    CAN_PAIRS,
    KeyMonitor,
    ensure_can_buses,
    open_piper,
    read_arm_q,
    read_arm_q_or_none,
)
from show_handle import Screen, paint, mmss

SPEED_CAP = 20
ENC_IDX = (1, 2, 3)
# Non-singular startup pose used as the teleoperation anchor. The stock zero
# pose sits exactly on the J2/J3 preset limits (lo[1] == 0, hi[2] == 0), so an
# all-zero anchor leaves no travel in the negative J2 / positive J3 direction
# and those joints look "stuck". Same pose as teleop_piper_test.py:64.
READY_Q = (0.0, 0.8, -0.8, 0.0, 0.5, 0.0)
INNER_KEY = {"left": 0x02, "right": 0x01}
DOUBLE_CLICK = 2
# A disabled arm sags a few degrees past the J2/J3 preset limits; the startup
# homing pulls it back. Treat small excursions as a warning, not a hard fault.
LIMIT_TOLERANCE_DEG = 5.0
CLICK_NAMES = {0: "-", 1: "single", 2: "double", 3: "long"}
GREEN = "\x1b[32m"
RED = "\x1b[31m"
YELLOW = "\x1b[33m"
DIM = "\x1b[2m"

ARM_STATUS = {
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


# --------------------------------------------------------------------------- #
# CLI
# --------------------------------------------------------------------------- #
def parse_args(argv=None):
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--handle-can", default=None,
                   help="handle CAN hint (default: left=can_lh, right=can_rh)")
    p.add_argument("--arm-can", default=None,
                   help="arm CAN hint (default: left=can_la, right=can_ra)")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--side", default="left", choices=("left", "right"),
                   help="handle side; selects the inner key id (left=0x02)")
    p.add_argument("--inner-key", default=None,
                   help="override the inner key id, e.g. 0x01 (default: "
                        "left=0x02, right=0x01)")
    p.add_argument("--any-key", action="store_true",
                   help="diagnostic: accept a double-click from ANY key id")
    p.add_argument("--double-window", type=float, default=0.45,
                   help="two single clicks within this many seconds also "
                        "count as a double-click (default 0.45)")
    p.add_argument("--installation-pos", default="horizontal",
                   choices=("horizontal", "left", "right"),
                   help="arm mounting orientation (default horizontal)")
    p.add_argument("--speed", type=int, default=SPEED_CAP,
                   help=f"speed percent; hard-capped at {SPEED_CAP}")
    p.add_argument("--home-speed", type=int, default=10,
                   help="startup homing speed percent; hard-capped at 10")
    p.add_argument("--home-tol", type=float, default=1.0,
                   help="startup homing tolerance in degrees (default 1.0)")
    p.add_argument("--home-timeout", type=float, default=60.0,
                   help="startup homing timeout in seconds (default 60)")
    p.add_argument(
        "--ready-q",
        default=",".join(f"{v:g}" for v in READY_Q),
        help="startup pose (J1..J6, rad) and teleoperation anchor; "
             f"default {','.join(f'{v:g}' for v in READY_Q)}. "
             "Pass 0,0,0,0,0,0 to home to the stock zero pose",
    )
    p.add_argument("--no-home", action="store_true",
                   help="skip startup homing; enable and follow from the "
                        "current pose")
    p.add_argument("--enc-signs", default="-1,1,-1",
                   help="E1,E2,E3 -> J1,J2,J3 signs (default -1,1,-1; "
                        "J1 is inverted for this left arm)")
    p.add_argument("--imu-signs", default="-1,-1,1",
                   help="IMU roll,pitch,yaw signs: joint mode -> J4,J5,J6; "
                        "world mode -> delta orientation axes "
                        "(default -1,-1,1, matching UMA_Control imu_reverse)")
    p.add_argument("--imu-mode", choices=("joint", "world"), default="joint",
                   help="joint: add IMU delta directly to J4-J6 (old behavior); "
                        "world: keep flange orientation in the base frame and "
                        "solve J4-J6 to compensate J1-J3")
    p.add_argument("--max-step", type=float, default=0.02,
                   help="max joint change per frame in rad (default 0.02)")
    p.add_argument("--max-follow", type=float, default=0.3,
                   help="max command-vs-feedback error in rad (default 0.3)")
    p.add_argument("--smooth-tau", type=float, default=0.12,
                   help="encoder EMA time constant in seconds (default 0.12)")
    p.add_argument("--deadband", type=float, default=0.05,
                   help="encoder deadband in degrees (default 0.05)")
    p.add_argument("--imu-tau", type=float, default=0.08,
                   help="IMU EMA time constant in seconds (default 0.08)")
    p.add_argument("--imu-deadband", type=float, default=0.2,
                   help="IMU deadband in degrees (default 0.2)")
    p.add_argument("--hz", type=float, default=50.0)
    p.add_argument("--trigger-close", type=int, default=30,
                   help="trigger percent at/above which the gripper closes")
    p.add_argument("--trigger-open", type=int, default=10,
                   help="trigger percent at/below which the gripper opens")
    p.add_argument("--gripper-open", type=float, default=0.07,
                   help="gripper opening width in metres (default 0.07)")
    p.add_argument("--gripper-force", type=float, default=1.0,
                   help="gripper force in N (default 1.0)")
    p.add_argument("--no-gripper", action="store_true",
                   help="do not initialize or command the gripper")
    p.add_argument("--live", action="store_true",
                   help="enable motors, home to zero (unless --no-home), and "
                        "send commands")
    p.add_argument("--no-auto-can", action="store_true",
                   help="do not auto-detect the buses; use the hints as-is")
    p.add_argument("--no-color", action="store_true")
    p.add_argument("--self-test", action="store_true",
                   help="run offline math/self tests and exit")
    return p.parse_args(argv)


# --------------------------------------------------------------------------- #
# small helpers (shared with teleop_piperx_direct.py)
# --------------------------------------------------------------------------- #
def model_label(robot: str) -> str:
    return "Piper X" if robot == "piper_x" else "Piper"


def handle_enc_ready(state) -> bool:
    return all(state.mt_sensor_get[i] > 0 for i in ENC_IDX)


def handle_imu_ready(state) -> bool:
    o = state.imu_orientation_state
    norm = math.sqrt(o.w * o.w + o.x * o.x + o.y * o.y + o.z * o.z)
    return state.imu_orientation_get > 0 and norm > 0.1


def handle_ready(state) -> bool:
    return handle_enc_ready(state) and handle_imu_ready(state)


def handle_e(state):
    return [state.mt_sensor_states[i].angle_rad for i in ENC_IDX]


def joint_limits(robot: str):
    table = ROBOT_JOINT_LIMIT_PRESET[robot]
    lo = [table[f"joint{i}"][0] for i in range(1, 7)]
    hi = [table[f"joint{i}"][1] for i in range(1, 7)]
    return lo, hi


def parse_pose(text, label: str = "--ready-q"):
    """Parse a 6-value comma separated joint pose in radians."""
    try:
        values = [float(v) for v in str(text).replace(" ", "").split(",")]
    except ValueError:
        raise SystemExit(f"[!] {label} 需要 6 个用逗号分隔的数字（弧度）")
    if len(values) != 6:
        raise SystemExit(f"[!] {label} 需要 6 个用逗号分隔的数字（弧度）")
    return values


def anchor_warnings(anchor, lo, hi, min_travel_deg: float = 15.0):
    """Describe anchors that leave a joint with little or no travel."""
    notes = []
    for i in range(len(anchor)):
        value = anchor[i]
        if value < lo[i] - 1e-6 or value > hi[i] + 1e-6:
            notes.append(
                f"J{i + 1}={math.degrees(value):+.1f}° 超出限位"
                f"[{math.degrees(lo[i]):+.1f}°,{math.degrees(hi[i]):+.1f}°]"
            )
            continue
        down_deg = math.degrees(value - lo[i])
        up_deg = math.degrees(hi[i] - value)
        if min(down_deg, up_deg) >= min_travel_deg:
            continue
        if down_deg < up_deg:
            notes.append(f"J{i + 1} 只能往 + 方向 {up_deg:.0f}°（- 方向已到限位）")
        else:
            notes.append(f"J{i + 1} 只能往 - 方向 {down_deg:.0f}°（+ 方向已到限位）")
    return notes


def clamp(value, low, high):
    return max(low, min(high, value))


def wrap_to_pi(value: float) -> float:
    return (value + math.pi) % (2.0 * math.pi) - math.pi


def emergency_stop(robot) -> None:
    try:
        robot.electronic_emergency_stop()
    except Exception:
        pass


def read_status(robot):
    try:
        st = robot.get_arm_status()
        return st.msg if st is not None else None
    except Exception:
        return None


def precheck_state(robot, q, lo, hi, check_limits: bool = True):
    """Return hard faults (must clear before enabling).

    ``check_limits=False`` is used for startup homing: a small encoder offset
    can put the current pose just outside the software limits while zero is
    still reachable and inside them.
    """
    hard = []
    st = read_status(robot)
    if st is not None:
        code = int(getattr(st, "arm_status", 0) or 0)
        if code != 0:
            hard.append(f"机械臂状态={ARM_STATUS.get(code, f'0x{code:02X}')}")
        err = int(getattr(st, "err_code", 0) or 0)
        if err:
            hard.append(f"控制器故障码=0x{err:04X}")
    if check_limits:
        for i, value in enumerate(q):
            excess = (
                value - lo[i] if value < lo[i]
                else value - hi[i] if value > hi[i]
                else 0.0
            )
            if abs(excess) > math.radians(LIMIT_TOLERANCE_DEG) + 1e-9:
                hard.append(
                    f"J{i + 1}={math.degrees(value):+.3f}° 超出关节限位"
                )
    return hard


def enable_motors(robot, timeout: float = 5.0) -> bool:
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


def disable_motors(robot, timeout: float = 5.0) -> bool:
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


def run_startup_home(robot, args, speed, timeout: float = 5.0, target=None):
    """Enable the motors and move all joints to ``target`` (default: zero).

    Returns (ok, last_q, reason). The arm is enabled before move_j. On a
    move failure or timeout an electronic emergency stop is sent before
    returning. ``target`` is in radians, J1..J6; the tool default is
    ``READY_Q`` so the teleoperation anchor is not on the J2/J3 limits.
    """
    q = read_arm_q(robot)
    n = len(q)
    lo, hi = joint_limits(args.robot)

    target = [0.0] * n if target is None else [float(v) for v in target]
    if len(target) != n:
        return False, q, f"启动位姿长度 {len(target)} != 关节数 {n}"
    label = "回零" if all(abs(v) < 1e-12 for v in target) else "回启动位姿"

    hard = precheck_state(robot, q, lo, hi, check_limits=False)
    if hard:
        return False, q, f"无法{label}：" + "；".join(hard)

    bad_target = [
        f"J{i + 1}" for i in range(n) if not lo[i] <= target[i] <= hi[i]
    ]
    if bad_target:
        return False, q, f"{label}目标超出关节限位：" + ", ".join(bad_target)

    outside = [
        f"J{i + 1}={math.degrees(value):+.3f}"
        for i, value in enumerate(q)
        if value < lo[i] - 1e-6 or value > hi[i] + 1e-6
    ]
    if outside:
        print(
            f"[{label}] 警告：当前位姿略微超出软件限位，正向限位内移动："
            + ", ".join(outside),
            flush=True,
        )

    pos = {
        "horizontal": robot.OPTIONS.INSTALLATION_POS.HORIZONTAL,
        "left": robot.OPTIONS.INSTALLATION_POS.LEFT,
        "right": robot.OPTIONS.INSTALLATION_POS.RIGHT,
    }[args.installation_pos]
    robot.set_installation_pos(pos)
    robot.set_speed_percent(speed)
    if not enable_motors(robot, timeout):
        return False, q, "使能超时"

    try:
        q = read_arm_q(robot)
    except TimeoutError as exc:
        return False, q, f"使能后没有关节反馈：{exc}"

    try:
        robot.move_j(target)
    except Exception as exc:
        emergency_stop(robot)
        return False, q, f"move_j 被控制器拒绝：{exc}"

    def max_deviation(q_now) -> float:
        return max(
            abs(math.degrees(q_now[i] - target[i])) for i in range(n)
        )

    start = time.monotonic()
    last_q = q
    last_print = start
    best_dev = max_deviation(last_q)
    last_progress = start
    while True:
        now = time.monotonic()
        q_now = read_arm_q_or_none(robot, 0.2)
        if q_now is not None:
            last_q = q_now
        max_dev = max_deviation(last_q)

        if max_dev <= args.home_tol:
            if sys.stdout.isatty():
                print()
            return True, last_q, ""

        if max_dev < best_dev - 0.05:
            best_dev = max_dev
            last_progress = now

        st = read_status(robot)
        motion_code = getattr(st, "motion_status", None) if st else None
        code = int(getattr(st, "arm_status", -1)) if st else -1
        err = int(getattr(st, "err_code", 0) or 0) if st else 0

        # motion_status is sometimes latched at 1 from an earlier command.
        # Only trust it once the arm has had time to start moving and has
        # made no progress for a full second.
        if (
            now - start >= 1.0
            and motion_code == 1
            and now - last_progress >= 1.0
        ):
            emergency_stop(robot)
            return False, last_q, (
                "控制器报告未到达目标位置 "
                f"（机械臂状态={ARM_STATUS.get(code, code)}，"
                f"故障码=0x{err:04X}）"
            )

        if now - start > args.home_timeout:
            emergency_stop(robot)
            worst = max(
                range(n),
                key=lambda i: abs(last_q[i] - target[i]),
            )
            return False, last_q, (
                f"{label}超时（{args.home_timeout:.1f} 秒），"
                f"最大偏差 {abs(math.degrees(last_q[worst] - target[worst])):.2f}°"
                f"（J{worst + 1}）"
            )

        if now - last_print >= 0.5:
            line = (
                f"[{label}] 最大偏差 {max_dev:7.3f}°"
                f"  motion={motion_code} arm={code} err=0x{err:04X}"
            )
            if sys.stdout.isatty():
                print("\r" + line, end="", flush=True)
            else:
                print(line, flush=True)
            last_print = now
        time.sleep(0.05)


# --------------------------------------------------------------------------- #
# rotation tools (same conventions as uma_piperx_map.py / UMA_Control)
# --------------------------------------------------------------------------- #
def quat_to_rot(w, x, y, z) -> np.ndarray:
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-9:
        return np.eye(3)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rot_to_rpy(R) -> np.ndarray:
    """Rz(yaw)·Ry(pitch)·Rx(roll) decomposition, matching UMA_Control."""
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def imu_rotation(state) -> np.ndarray:
    o = state.imu_orientation_state
    return quat_to_rot(o.w, o.x, o.y, o.z)


def relative_rpy(state, R_base) -> np.ndarray:
    """IMU orientation delta expressed in the anchor frame."""
    return rot_to_rpy(R_base.T @ imu_rotation(state))


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Inverse of rot_to_rpy(): Rz(yaw) * Ry(pitch) * Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def so3_log(R: np.ndarray) -> np.ndarray:
    """Rotation matrix -> rotation vector, robust near 0 and pi."""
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
        norm = float(np.linalg.norm(axis))
        return axis / max(norm, 1e-12) * theta
    k = theta / (2.0 * math.sin(theta))
    return k * np.array([
        R[2, 1] - R[1, 2],
        R[0, 2] - R[2, 0],
        R[1, 0] - R[0, 1],
    ])


class PiperWrist:
    """Position/orientation helpers for compensating J1-J3 rotation.

    The first three joints define the wrist base frame. Given a desired
    flange orientation in the arm base frame, solve J4-J6 so the flange keeps
    that orientation even when J1 (or J2/J3) moves.
    """

    def __init__(self, robot: str):
        self.mdh = get_mdh(robot)
        table = ROBOT_JOINT_LIMIT_PRESET[robot]
        self.lo = np.array(
            [table[f"joint{i}"][0] for i in range(1, 7)], dtype=float
        )
        self.hi = np.array(
            [table[f"joint{i}"][1] for i in range(1, 7)], dtype=float
        )

    @staticmethod
    def _link(link, q: float) -> np.ndarray:
        d, a, alpha, offset = link
        theta = q + offset
        ca, sa = math.cos(alpha), math.sin(alpha)
        ct, st = math.cos(theta), math.sin(theta)
        return np.array([
            [ct, -st, 0.0, a],
            [st * ca, ct * ca, -sa, -d * sa],
            [st * sa, ct * sa, ca, d * ca],
            [0.0, 0.0, 0.0, 1.0],
        ])

    def _rot(self, values, indices) -> np.ndarray:
        T = np.eye(4)
        for i, q in zip(indices, values):
            T = T @ self._link(self.mdh[i], q)
        return T[:3, :3]

    def full_rot(self, q) -> np.ndarray:
        return self._rot(q, range(6))

    def wrist_base_rot(self, q123) -> np.ndarray:
        return self._rot(q123, range(3))

    def wrist_rot(self, q456) -> np.ndarray:
        return self._rot(q456, range(3, 6))

    def solve_wrist(self, R_target, seed, iterations: int = 40):
        """Solve J4-J6 for R_target = R_03(q123) * R_36(q456).

        Returns (q456, residual_rad). Joint limits are enforced; a large
        residual means the requested orientation is not reachable.
        """
        q = np.clip(
            np.array(seed, dtype=float), self.lo[3:], self.hi[3:]
        )
        eps = 1e-5
        for _ in range(iterations):
            R_cur = self.wrist_rot(q)
            err = so3_log(R_target @ R_cur.T)
            if float(np.linalg.norm(err)) < 1e-4:
                break
            J = np.zeros((3, 3))
            for i in range(3):
                q2 = q.copy()
                q2[i] += eps
                R2 = self.wrist_rot(q2)
                J[:, i] = so3_log(R2 @ R_cur.T) / eps
            try:
                dq = J.T @ np.linalg.solve(
                    J @ J.T + 1e-4 * np.eye(3), err
                )
            except np.linalg.LinAlgError:
                break
            step = float(np.linalg.norm(dq))
            if step > 0.2:
                dq *= 0.2 / step
            q = np.clip(q + dq, self.lo[3:], self.hi[3:])
            if float(np.max(np.abs(dq))) < 1e-7:
                break
        R_cur = self.wrist_rot(q)
        residual = float(np.linalg.norm(so3_log(R_target @ R_cur.T)))
        return q, residual


# --------------------------------------------------------------------------- #
# encoder / IMU filter
# --------------------------------------------------------------------------- #
class AngleFilter:
    """Unwrap angle deltas, then apply a deadband + EMA.

    Used for both the absolute encoders (E1..E3) and the IMU Euler angles.
    ``reset()`` establishes the zero anchor; ``update()`` returns the filtered
    delta from that anchor in radians.
    """

    def __init__(self, tau: float, deadband_rad: float):
        self.tau = max(0.0, float(tau))
        self.deadband = max(0.0, float(deadband_rad))
        self.prev_raw = None
        self.unwrapped = None
        self.filt = None
        self.last_t = None

    def reset(self, raws, now: float) -> None:
        self.prev_raw = [float(v) for v in raws]
        self.unwrapped = [0.0] * len(raws)
        self.filt = [0.0] * len(raws)
        self.last_t = float(now)

    def update(self, raws, now: float):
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
# terminal: single-byte ESC reader
# --------------------------------------------------------------------------- #
class EscReader:
    """Put stdin in cbreak mode so a single ESC byte can end the program."""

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


# --------------------------------------------------------------------------- #
# gripper
# --------------------------------------------------------------------------- #
class Gripper:
    def __init__(self, effector, open_m, force, close_thr, open_thr):
        self.effector = effector
        self.open_m = open_m
        self.force = force
        self.close_thr = close_thr
        self.open_thr = open_thr
        self.state = None  # None | "OPEN" | "CLOSED"

    def desired(self, trigger) -> str:
        trig = clamp(float(trigger), 0.0, 100.0)
        if trig >= self.close_thr:
            return "CLOSED"
        if trig <= self.open_thr:
            return "OPEN"
        return self.state or "OPEN"

    def step(self, trigger, enabled: bool, dry_run: bool) -> str:
        want = self.desired(trigger)
        if not enabled:
            return self.state or "--"
        if dry_run:
            self.state = want
            return want
        if self.effector is None:
            return "--"
        if want != self.state:
            width = 0.0 if want == "CLOSED" else self.open_m
            self.effector.move_gripper_m(value=width, force=self.force)
            self.state = want
        return want

    def force_sync(self, trigger, enabled: bool, dry_run: bool) -> str:
        self.state = None
        return self.step(trigger, enabled, dry_run)


# --------------------------------------------------------------------------- #
# rendering
# --------------------------------------------------------------------------- #
def render(
    *,
    screen,
    args,
    state,
    enc,
    d_enc,
    rpy,
    d_rpy,
    trigger,
    gripper_text,
    q,
    q_cmd,
    target,
    limit_flags,
    motors_on,
    following,
    ready,
    stale,
    warning,
    elapsed,
    cols,
    inner_key,
    seen_events,
    last_event,
):
    color = screen.color
    rule = "─" * max(20, min(cols - 1, 112))
    title = f" {model_label(args.robot)} left teleop"
    right = (
        f"handle={args.handle_can}  arm={args.arm_can}"
        f"  spd={args.speed}%  {mmss(elapsed)}"
    )
    pad = max(1, cols - len(title) - len(right))
    lines = [title + " " * pad + right, rule]

    if following:
        state_text = paint(GREEN, "FOLLOWING", color)
    elif motors_on:
        state_text = paint(YELLOW, "MOTORS ON — IDLE", color)
    else:
        state_text = paint(YELLOW, "MOTORS OFF", color)
    if args.live:
        motor_line = f" State    {state_text}"
    else:
        motor_line = (
            f" State    {state_text}   "
            + paint(YELLOW, "DRY RUN (no commands sent)", color)
        )
    lines.append(motor_line)

    if not ready:
        lines.append(paint(RED, " Handle   no encoder / IMU data", color))
    elif enc is None:
        lines.append(paint(DIM, " Handle   waiting ...", color))
    else:
        raw = "  ".join(f"E{i + 1}={math.degrees(enc[i]):+8.2f}" for i in range(3))
        if d_enc is None:
            delta = "  dE=--"
        else:
            delta = "  " + "  ".join(
                f"dE{i + 1}={math.degrees(d_enc[i]):+6.2f}" for i in range(3)
            )
        lines.append(f" Enc E    {raw} deg{delta}")

        if rpy is None:
            lines.append(paint(DIM, " IMU      waiting ...", color))
        else:
            rp = "  ".join(
                f"{name}={math.degrees(rpy[i]):+7.2f}"
                for i, name in enumerate(("roll", "pitch", "yaw"))
            )
            if d_rpy is None:
                dr = "  d=--"
            else:
                dr = "  " + "  ".join(
                    f"d{name}={math.degrees(d_rpy[i]):+6.2f}"
                    for i, name in enumerate(("roll", "pitch", "yaw"))
                )
            lines.append(f" IMU      {rp} deg (from anchor){dr}")

        bar_w = min(20, max(6, cols - 56))
        trig = int(clamp(float(trigger), 0, 100))
        filled = trig * bar_w // 100
        bar = "=" * filled + "-" * (bar_w - filled)
        lines.append(
            f" Trigger  [{bar}] {trig:3d}%   Gripper {gripper_text}"
        )
        k1 = CLICK_NAMES.get(int(getattr(state, "key1_click_type", 0)), "?")
        k2 = CLICK_NAMES.get(int(getattr(state, "key2_click_type", 0)), "?")
        if last_event is None:
            last_text = "none yet"
        else:
            kid, ctype = last_event
            last_text = f"0x{kid:02X}/{CLICK_NAMES.get(ctype, ctype)}"
        lines.append(
            f" Key      bus={getattr(state, 'key_event_get', 0):<5} "
            f"seen={seen_events:<4} last={last_text:<14} "
            f"inner=0x{inner_key:02X}"
        )
        lines.append(
            f" Key cnt  K1(0x01) n={getattr(state, 'key1_get', 0):<4} "
            f"last={k1:<6}   K2(0x02) n={getattr(state, 'key2_get', 0):<4} "
            f"last={k2}"
        )

    if following and target is not None and q_cmd is not None:
        t_deg = [math.degrees(v) for v in target]
        lines.append(
            " Target   "
            + "  ".join(f"J{i + 1}={t_deg[i]:+8.2f}" for i in range(len(t_deg)))
            + " deg"
        )
        if q is not None:
            q_deg = [math.degrees(v) for v in q]
            lines.append(
                " Arm      "
                + "  ".join(
                    f"J{i + 1}={q_deg[i]:+8.2f}" for i in range(len(q_deg))
                )
                + " deg"
            )
            err = max(abs(t_deg[i] - q_deg[i]) for i in range(len(t_deg)))
            lines.append(f" Error    max {err:7.3f} deg")
    else:
        if q is not None:
            q_deg = [math.degrees(v) for v in q]
            lines.append(
                " Arm      "
                + "  ".join(
                    f"J{i + 1}={q_deg[i]:+8.2f}" for i in range(len(q_deg))
                )
                + " deg"
            )

    if limit_flags is not None and any(limit_flags):
        lim = [f"J{i + 1}" for i, flag in enumerate(limit_flags) if flag]
        lines.append(paint(YELLOW, " LIMIT    clamped: " + ", ".join(lim), color))

    lines.append(rule)
    lines.append(
        f" signs    enc={args.enc_signs} (E1-3->J1-3)   "
        f"imu={args.imu_signs} (rpy->J4-6)"
    )
    lines.append(
        f" keys     double-click inner key 0x{inner_key:02X} = enable/disable motors"
        " (disable drops torque)    ESC = exit"
    )
    if stale and ready:
        lines.append(paint(RED, " WARNING  handle data stale — holding", color))
    if warning:
        lines.append(paint(RED, " " + warning, color))
    return "\n".join(lines)


# --------------------------------------------------------------------------- #
# self test (no hardware)
# --------------------------------------------------------------------------- #
def self_test() -> int:
    ok = True

    R = quat_to_rot(1.0, 0.0, 0.0, 0.0)
    if not np.allclose(R, np.eye(3)):
        print("FAIL identity quaternion")
        ok = False

    base = quat_to_rot(*[math.cos(0.3), math.sin(0.3), 0.0, 0.0])
    delta = rot_to_rpy(np.eye(3))
    if not np.allclose(delta, np.zeros(3)):
        print("FAIL identity rpy")
        ok = False

    # A pure yaw of +0.2 rad in the anchor frame must read back as yaw=0.2.
    yaw = 0.2
    Rz = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw), math.cos(yaw), 0.0],
        [0.0, 0.0, 1.0],
    ])
    est = rot_to_rpy(base.T @ (base @ Rz))
    if not np.allclose(est, [0.0, 0.0, yaw], atol=1e-9):
        print(f"FAIL relative yaw: {est}")
        ok = False

    f = AngleFilter(0.0, 0.0)
    f.reset([0.0, 0.0, 0.0], 0.0)
    out = None
    for k in range(1, 11):
        out = f.update([math.radians(k), 0.0, 0.0], k * 0.01)
    if not math.isclose(out[0], math.radians(10.0), abs_tol=1e-9):
        print(f"FAIL encoder delta: {out}")
        ok = False

    # Continuous unwrap across the +pi/-pi boundary.
    g = AngleFilter(0.0, 0.0)
    g.reset([math.radians(179.0)], 0.0)
    step1 = g.update([math.radians(-179.0)], 0.01)
    if not math.isclose(step1[0], math.radians(2.0), abs_tol=1e-9):
        print(f"FAIL wrap unwrap: {step1}")
        ok = False

    # World mode: J1 rotates while the IMU stays fixed. The wrist must
    # compensate so the flange orientation does not change.
    wrist = PiperWrist("piper_x")
    q0 = np.array([0.0, 0.8, -0.8, 0.0, 0.5, 0.0])
    R0 = wrist.full_rot(q0)
    q123 = [0.5, q0[1], q0[2]]
    R_wrist = wrist.wrist_base_rot(q123).T @ R0
    q456, residual = wrist.solve_wrist(R_wrist, q0[3:])
    full = wrist.full_rot(q123 + [float(v) for v in q456])
    if residual > math.radians(1.0) or np.linalg.norm(
        so3_log(R0 @ full.T)
    ) > math.radians(1.0):
        print(
            "FAIL world wrist compensation: "
            f"residual={math.degrees(residual):.3f} deg"
        )
        ok = False

    if SPEED_CAP != 20:
        print("FAIL speed cap")
        ok = False

    print("自检：", "通过" if ok else "失败")
    return 0 if ok else 1


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def parse_signs(text: str, label: str):
    try:
        values = tuple(float(v) for v in text.split(","))
    except ValueError:
        raise SystemExit(f"[!] {label} 必须是三个用逗号分隔的数字")
    if len(values) != 3 or any(v not in (-1.0, 0.0, 1.0) for v in values):
        raise SystemExit(f"[!] {label} 必须是 -1、0、1 中的三个值")
    return values


def main() -> int:
    args = parse_args()
    if args.self_test:
        return self_test()

    if args.speed > SPEED_CAP:
        print(f"[!] --speed above {SPEED_CAP}% is not allowed", file=sys.stderr)
        return 2
    speed = max(1, min(SPEED_CAP, args.speed))
    args.speed = speed
    if args.home_speed > 10:
        print("[!] --home-speed above 10% is not allowed", file=sys.stderr)
        return 2
    home_speed = max(1, min(10, args.home_speed))
    if args.home_tol <= 0:
        print("[!] --home-tol must be > 0", file=sys.stderr)
        return 2
    if args.home_timeout <= 0:
        print("[!] --home-timeout must be > 0", file=sys.stderr)
        return 2
    if args.max_step <= 0:
        print("[!] --max-step must be > 0", file=sys.stderr)
        return 2
    if not 0 <= args.trigger_open < args.trigger_close <= 100:
        print("[!] need 0 <= --trigger-open < --trigger-close <= 100",
              file=sys.stderr)
        return 2
    enc_signs = parse_signs(args.enc_signs, "--enc-signs")
    imu_signs = parse_signs(args.imu_signs, "--imu-signs")
    if args.inner_key is None:
        inner_key = INNER_KEY[args.side]
    else:
        try:
            inner_key = int(str(args.inner_key), 0)
        except ValueError:
            print("[!] --inner-key must be an integer like 0x01 or 1",
                  file=sys.stderr)
            return 2
        if not 0x00 <= inner_key <= 0xFF:
            print("[!] --inner-key must be a single byte", file=sys.stderr)
            return 2

    # ---- bus detection: never sends frames ---------------------------------
    side_handle, side_arm = CAN_PAIRS[args.side]
    handle_hint = args.handle_can or side_handle
    arm_hint = args.arm_can or side_arm
    try:
        handle_can, arm_can = ensure_can_buses(
            handle_hint,
            arm_hint,
            auto_detect=not args.no_auto_can,
        )
    except RuntimeError as exc:
        print(f"[!] {exc}", file=sys.stderr)
        return 2
    args.handle_can = handle_can
    args.arm_can = arm_can
    print(f"master handle : {handle_can}")
    print(f"slave arm     : {arm_can}  ({model_label(args.robot)})", flush=True)

    # ---- handle first: it must be alive before the arm is touched -----------
    handle_device = UmaBase.open(args.handle_can)
    state = handle_device.get_uma_state()
    deadline = time.monotonic() + 10.0
    while not handle_ready(state):
        if time.monotonic() > deadline:
            handle_device.disconnect()
            print(
                f"[!] handle not ready on {args.handle_can}: "
                f"mt_sensor_get={state.mt_sensor_get} "
                f"imu_orientation_get={state.imu_orientation_get}. "
                "Check handle power/CAN; the arm was not touched.",
                file=sys.stderr,
            )
            return 2
        time.sleep(0.05)
        state = handle_device.get_uma_state()

    # ---- arm ---------------------------------------------------------------
    try:
        robot, fw, profile = open_piper(args.arm_can, args.robot)
    except (TimeoutError, ValueError) as exc:
        handle_device.disconnect()
        print(f"[!] {exc}", file=sys.stderr)
        return 2

    effector = None
    if not args.no_gripper:
        try:
            effector = robot.init_effector(robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
        except Exception as exc:
            print(f"[!] gripper init failed; continuing without gripper: {exc}",
                  file=sys.stderr)

    if args.live:
        pos = {
            "horizontal": robot.OPTIONS.INSTALLATION_POS.HORIZONTAL,
            "left": robot.OPTIONS.INSTALLATION_POS.LEFT,
            "right": robot.OPTIONS.INSTALLATION_POS.RIGHT,
        }[args.installation_pos]
        robot.set_installation_pos(pos)
        robot.set_speed_percent(speed)

    lo, hi = joint_limits(args.robot)
    ready_q = parse_pose(args.ready_q)
    try:
        q = read_arm_q(robot)
    except TimeoutError as exc:
        robot.disconnect()
        handle_device.disconnect()
        print(f"[!] no arm joint feedback: {exc}", file=sys.stderr)
        return 2
    n = len(q)
    wrist = PiperWrist(args.robot)

    motors_on = False
    try:
        motors_on = all(robot.get_joints_enable_status_list())
    except Exception:
        pass

    print(f"firmware      : {fw.get('software_version', '?')}  profile={profile}")
    print(f"speed         : {speed}% (hard cap {SPEED_CAP}%)")
    print(f"signs         : enc={args.enc_signs}  imu={args.imu_signs}")
    print(f"inner key     : 0x{inner_key:02X}  side={args.side}")
    if not args.no_home:
        print(
            "ready pose    : "
            + "  ".join(f"J{i + 1}={math.degrees(v):+.1f}" for i, v in enumerate(ready_q))
            + " deg"
        )
        warnings = anchor_warnings(ready_q, lo, hi)
        if warnings:
            print("anchor        : [!] " + "；".join(warnings), flush=True)
    print(
        "current      : "
        + "  ".join(f"J{i + 1}={math.degrees(v):+.3f}" for i, v in enumerate(q))
        + " deg"
    )
    print(
        f"motors        : {'ON' if motors_on else 'OFF'}"
        + ("" if args.live else "   [DRY RUN: commands will not be sent]")
    )

    if args.live:
        if args.no_home:
            print(
                "[startup] --no-home: enabling motors and following from the "
                "current pose",
                flush=True,
            )
            try:
                enabled = enable_motors(robot)
            except KeyboardInterrupt:
                print("\n[!] startup interrupted; e-stop sent", file=sys.stderr)
                emergency_stop(robot)
                robot.disconnect()
                handle_device.disconnect()
                return 130
            if not enabled:
                print("[!] enable timed out", file=sys.stderr)
                robot.disconnect()
                handle_device.disconnect()
                return 2
            robot.set_speed_percent(speed)
            motors_on = True
        else:
            print(
                f"[startup] enabling motors and moving to the ready pose "
                f"J=[{','.join(f'{v:g}' for v in ready_q)}] rad at "
                f"{home_speed}% speed ...",
                flush=True,
            )
            try:
                ok, q_home, reason = run_startup_home(
                    robot, args, home_speed, target=ready_q
                )
            except KeyboardInterrupt:
                print(
                    "\n[!] startup homing interrupted; e-stop sent",
                    file=sys.stderr,
                )
                emergency_stop(robot)
                robot.disconnect()
                handle_device.disconnect()
                return 130
            if not ok:
                print(f"[!] startup homing failed: {reason}", file=sys.stderr)
                emergency_stop(robot)
                robot.disconnect()
                handle_device.disconnect()
                return 2
            motors_on = True
            q = q_home
            robot.set_speed_percent(speed)
            print("[startup] ready pose reached; following starts now", flush=True)

        try:
            q = read_arm_q(robot)
        except TimeoutError as exc:
            print(f"[!] no arm feedback after startup: {exc}", file=sys.stderr)
            emergency_stop(robot)
            robot.disconnect()
            handle_device.disconnect()
            return 2
        print(
            "current      : "
            + "  ".join(
                f"J{i + 1}={math.degrees(v):+.3f}" for i, v in enumerate(q)
            )
            + " deg"
        )
        print("motors        : ON")

    gripper = Gripper(
        effector,
        args.gripper_open,
        args.gripper_force,
        args.trigger_close,
        args.trigger_open,
    )

    key_monitor = KeyMonitor(handle_device)
    key_monitor.start()

    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)

    following = False
    q_anchor = None
    q_cmd = list(q)
    target = list(q)
    R_imu_base = None
    R_anchor = None
    enc_filter = AngleFilter(args.smooth_tau, math.radians(args.deadband))
    imu_filter = AngleFilter(args.imu_tau, math.radians(args.imu_deadband))
    d_enc = [0.0, 0.0, 0.0]
    d_rpy = [0.0, 0.0, 0.0]
    rpy = np.zeros(3)
    limit_flags = [False] * n
    warning = ""
    stale = False
    trigger = 0
    gripper_text = "--"
    start = time.monotonic()
    teleop_start = None
    last_draw = 0.0
    period = 1.0 / max(0.5, args.hz)
    last_sig = None
    last_change = time.monotonic()
    exit_note = ""
    seen_events = 0
    last_event = None
    pending_single = {}

    if args.live:
        # Startup homing already enabled the motors. Capture a fresh handle
        # sample and begin following immediately; no double-click needed.
        state = handle_device.get_uma_state()
        if not handle_ready(state):
            emergency_stop(robot)
            print(
                "[!] handle data lost after startup homing; e-stop sent",
                file=sys.stderr,
            )
            key_monitor.stop()
            robot.disconnect()
            handle_device.disconnect()
            return 2
        # Anchor at the measured pose (clamped into the preset limits) rather
        # than at hard-coded zero: after homing to READY_Q a zero anchor would
        # put J2/J3 back on their limits.
        anchor = [clamp(v, lo[i], hi[i]) for i, v in enumerate(q)]
        o = state.imu_orientation_state
        R_imu_base = quat_to_rot(o.w, o.x, o.y, o.z)
        now2 = time.monotonic()
        enc_filter.reset(handle_e(state), now2)
        imu_filter.reset([0.0, 0.0, 0.0], now2)
        q_anchor = anchor
        R_anchor = wrist.full_rot(q_anchor)
        q_cmd = list(q)
        target = list(q)
        trigger = int(clamp(float(state.handle_state.trigger), 0, 100))
        following = True
        teleop_start = now2
        try:
            gripper_text = gripper.force_sync(trigger, motors_on, False)
        except Exception as exc:
            gripper_text = "ERR"
            warning = f"gripper command failed: {exc}"

    try:
        with Screen(color=not args.no_color, interactive=True) as screen, \
                EscReader() as keys:
            while True:
                now = time.monotonic()
                state = handle_device.get_uma_state()
                ready = handle_ready(state)
                enc = handle_e(state) if handle_enc_ready(state) else None
                trigger = int(clamp(float(state.handle_state.trigger), 0, 100))

                sig = (tuple(state.mt_sensor_get[i] for i in ENC_IDX),
                       state.imu_orientation_get)
                if sig != last_sig:
                    last_sig = sig
                    last_change = now
                stale = (now - last_change) > 0.3

                q_now = read_arm_q_or_none(robot, 0.3)
                if q_now is not None:
                    q = q_now

                # ---- key gestures ------------------------------------------
                gesture = False
                while True:
                    event = key_monitor.get()
                    if event is None:
                        break
                    key_id, click_type = event
                    seen_events += 1
                    last_event = (key_id, click_type)

                    # Firmware may report a quick double click either as one
                    # click_type=2 event, or as two single events. Accept both.
                    event_t = time.monotonic()
                    is_double = click_type == DOUBLE_CLICK
                    if click_type == 1:
                        prev = pending_single.get(key_id)
                        if prev is not None and (event_t - prev) <= args.double_window:
                            is_double = True
                            pending_single.pop(key_id, None)
                        else:
                            pending_single[key_id] = event_t
                    elif click_type == DOUBLE_CLICK:
                        pending_single.pop(key_id, None)
                    if not is_double:
                        # Single/long presses are shown in the UI but do not
                        # toggle the motor state.
                        continue
                    if key_id != inner_key and not args.any_key:
                        continue

                    if not following:
                        # start: enable motors, anchor handle + arm
                        warning = ""
                        hard = precheck_state(robot, q, lo, hi)
                        if hard:
                            warning = (
                                "cannot enable: " + "; ".join(hard)
                                + " (reset/power-cycle the arm)"
                            )
                            continue
                        if not handle_ready(state):
                            warning = "cannot enable: handle data missing"
                            continue
                        if args.live:
                            if not enable_motors(robot):
                                warning = "enable timed out"
                                continue
                            motors_on = True
                            robot.set_speed_percent(speed)
                            try:
                                q = read_arm_q(robot)
                            except TimeoutError as exc:
                                warning = f"cannot enable: {exc}"
                                continue
                        else:
                            motors_on = True

                        # Enabling can take seconds; re-read the handle so the
                        # anchor is not a stale pre-enable snapshot.
                        state = handle_device.get_uma_state()
                        if not handle_ready(state):
                            warning = "handle data lost during enable"
                            if args.live:
                                disable_motors(robot)
                                motors_on = False
                            continue
                        trigger = int(
                            clamp(float(state.handle_state.trigger), 0, 100)
                        )

                        o = state.imu_orientation_state
                        R_imu_base = quat_to_rot(o.w, o.x, o.y, o.z)
                        now2 = time.monotonic()
                        enc_filter.reset(handle_e(state), now2)
                        imu_filter.reset([0.0, 0.0, 0.0], now2)
                        q_anchor = list(q)
                        R_anchor = wrist.full_rot(q_anchor)
                        q_cmd = list(q_anchor)
                        target = list(q_anchor)
                        d_enc = [0.0, 0.0, 0.0]
                        d_rpy = [0.0, 0.0, 0.0]
                        limit_flags = [False] * n
                        following = True
                        teleop_start = now2
                        gripper_text = gripper.force_sync(
                            trigger, motors_on, not args.live
                        )
                        warning = ""
                        gesture = True
                    else:
                        # stop: hold, then switch the motor body off
                        following = False
                        q_hold = q
                        try:
                            if args.live and q_hold is not None:
                                robot.move_js([float(v) for v in q_hold])
                        except Exception:
                            pass
                        if args.live:
                            if disable_motors(robot):
                                motors_on = False
                                warning = ""
                            else:
                                warning = "disable not confirmed; motors may still be on"
                        else:
                            motors_on = False
                        gesture = True

                if gesture:
                    # Enabling/disabling may have blocked for seconds; refresh
                    # the handle snapshot so the filters see a continuous
                    # stream instead of a pre-gesture sample.
                    now = time.monotonic()
                    state = handle_device.get_uma_state()
                    ready = handle_ready(state)
                    enc = handle_e(state) if handle_enc_ready(state) else None
                    trigger = int(
                        clamp(float(state.handle_state.trigger), 0, 100)
                    )
                    last_sig = (tuple(state.mt_sensor_get[i] for i in ENC_IDX),
                                state.imu_orientation_get)
                    last_change = now
                    stale = False

                if keys.pressed():
                    exit_note = "ESC pressed"
                    break

                # ---- compute mapping --------------------------------------
                if enc is not None:
                    d_enc = enc_filter.update(enc, now)
                if R_imu_base is not None and handle_imu_ready(state):
                    rpy = relative_rpy(state, R_imu_base)
                    d_rpy = imu_filter.update(rpy, now)

                if following and ready and not stale:
                    raw_target = list(q_anchor)
                    for i in range(3):
                        raw_target[i] += enc_signs[i] * d_enc[i]
                    q123 = [
                        clamp(raw_target[i], lo[i], hi[i]) for i in range(3)
                    ]

                    wrist_warning = ""
                    if args.imu_mode == "world" and R_anchor is not None:
                        signed_rpy = [
                            imu_signs[i] * d_rpy[i] for i in range(3)
                        ]
                        R_target = R_anchor @ rpy_to_rot(*signed_rpy)
                        R_wrist = wrist.wrist_base_rot(q123).T @ R_target
                        q456, residual = wrist.solve_wrist(
                            R_wrist, q_cmd[3:6]
                        )
                        raw_target[3:6] = [float(v) for v in q456]
                        if residual > math.radians(3.0):
                            wrist_warning = (
                                "wrist IK residual "
                                f"{math.degrees(residual):.1f} deg"
                            )
                    else:
                        for i in range(3):
                            raw_target[3 + i] += imu_signs[i] * d_rpy[i]

                    target = [clamp(raw_target[i], lo[i], hi[i]) for i in range(n)]
                    limit_flags = [
                        abs(raw_target[i] - target[i]) > 1e-9 for i in range(n)
                    ]
                    q_cmd = [
                        clamp(
                            q_cmd[i]
                            + clamp(target[i] - q_cmd[i],
                                    -args.max_step, args.max_step),
                            lo[i],
                            hi[i],
                        )
                        for i in range(n)
                    ]
                    if q is not None and args.max_follow > 0:
                        q_cmd = [
                            clamp(q_cmd[i], q[i] - args.max_follow,
                                  q[i] + args.max_follow)
                            for i in range(n)
                        ]
                        q_cmd = [clamp(q_cmd[i], lo[i], hi[i]) for i in range(n)]

                    if args.live:
                        if q_now is None:
                            warning = "no arm feedback — holding"
                        else:
                            try:
                                robot.move_js([float(v) for v in q_cmd])
                                warning = wrist_warning
                            except Exception as exc:
                                following = False
                                emergency_stop(robot)
                                raise SystemExit(f"[!] move_js failed: {exc}")
                    else:
                        warning = wrist_warning
                elif following and (stale or not ready):
                    warning = "handle data stale — holding"
                elif following and q_now is None:
                    warning = "no arm feedback — holding"

                try:
                    gripper_text = gripper.step(
                        trigger, motors_on and following, not args.live
                    )
                except Exception as exc:
                    # A gripper glitch must not abort arm teleoperation.
                    gripper.effector = None
                    gripper_text = "ERR"
                    warning = f"gripper command failed: {exc}"

                # ---- draw --------------------------------------------------
                cols = shutil.get_terminal_size((100, 30)).columns
                elapsed = (now - teleop_start) if teleop_start else (now - start)
                frame = render(
                    screen=screen,
                    args=args,
                    state=state,
                    enc=enc,
                    d_enc=d_enc if enc is not None else None,
                    rpy=rpy if R_imu_base is not None else None,
                    d_rpy=d_rpy if R_imu_base is not None else None,
                    trigger=trigger,
                    gripper_text=gripper_text,
                    q=q,
                    q_cmd=q_cmd,
                    target=target,
                    limit_flags=limit_flags,
                    motors_on=motors_on,
                    following=following,
                    ready=ready,
                    stale=stale,
                    warning=warning,
                    elapsed=elapsed,
                    cols=cols,
                    inner_key=inner_key,
                    seen_events=seen_events,
                    last_event=last_event,
                )
                due = (now - last_draw) >= (
                    period if sys.stdout.isatty() else 1.0
                )
                if due:
                    screen.draw(frame)
                    last_draw = now

                time.sleep(min(period, 0.05))

    except KeyboardInterrupt:
        exit_note = "Ctrl+C"
    except SystemExit as exc:
        exit_note = str(exc)
        if args.live and following and q is not None:
            emergency_stop(robot)
        following = False
    except Exception as exc:
        print(f"[!] fatal: {exc}", file=sys.stderr)
        if args.live:
            emergency_stop(robot)
        following = False
        exit_note = f"fatal: {exc}"
    finally:
        key_monitor.stop()
        # ESC / Ctrl+C must not drop the arm: command the measured pose and
        # leave the motors enabled. A deliberate double-click is the only path
        # that disables the motor body.
        if args.live and following and q is not None:
            try:
                robot.move_js([float(v) for v in q])
            except Exception:
                pass
        if robot is not None:
            robot.disconnect()
        handle_device.disconnect()

    print(
        f"exit ({exit_note or 'done'}); "
        + ("motors left ENABLED holding the last pose" if motors_on
           else "motors are OFF")
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
