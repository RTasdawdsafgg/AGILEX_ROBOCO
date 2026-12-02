#!/usr/bin/env python3
"""Handle -> Piper teleop mapping test (standalone, no ROS).

Reproduces the UMA_Control chain in one process:

    handle E1/E2/E3 + IMU
      -> handle end-effector pose (same DH as bridge_launch.py)
      -> relative pose mapped onto the Piper flange (same heading mapping
         as teleop_state.build_horizontal_target)
      -> damped-least-squares IK on the Piper MDH chain
      -> move_js() (only with --execute)

The solved follower joint angles J1..J6 (deg + rad, limits, IK residual) are
shown continuously even while teleop is OFF, mirroring the display of
UMA_mapping/uma_piperx_map.py.

Safe defaults:
  * no --arm-can  -> simulated arm, nothing is commanded
  * --arm-can     -> real arm, read-only dry run
  * --execute     -> real arm, commands are sent (explicit opt-in)
  * --execute speed is hard-capped at 10%; higher values are rejected

For the fixed Piper X runner (handle can_lh -> arm can_la, 10% speed), use
tools/teleop_piperx.py.

Run from the repository root:

    .venv/bin/python tools/teleop_piper_test.py                 # sim, piper_x
    .venv/bin/python tools/teleop_piper_test.py --robot piper   # plain Piper
    .venv/bin/python tools/teleop_piper_test.py --arm-can can_la  # dry run
    .venv/bin/python tools/teleop_piper_test.py --arm-can can_la --execute
    .venv/bin/python tools/teleop_piper_test.py --once          # one snapshot
    .venv/bin/python tools/teleop_piper_test.py --self-test

Teleop starts OFF. Double-click the inner key on the handle (right handle:
left/inner key) to enable, double-click again to disable. Press R + Enter to
re-anchor to the current handle pose and current joint solution.
"""

from __future__ import annotations

import argparse
import math
import os
import queue
import select
import shutil
import signal
import sys
import threading
import time

import numpy as np

from uma_sdk import UmaBase, UmaState
from show_handle import Screen, iface_state, paint, mmss, wrap_deg

# Piper MDH and limits come from the same tables pyAgxArm uses.
from pyAgxArm.utiles.mdh_kinematics import get_mdh, fk_from_mdh
from pyAgxArm.api.constants import ROBOT_JOINT_LIMIT_PRESET

ROBOT_MODELS = ("piper", "piper_x")
# Same non-singular anchor as UMA_mapping/uma_piperx_map.py.
PIPER_HOME_Q = np.array([0.0, 0.8, -0.8, 0.0, 0.5, 0.0], dtype=float)

# Piper safety box from uma_bringup/config/piper_profile.yaml.
BOX_MIN = np.array([-0.32194583416, -0.149946143478, -0.075695848465])
BOX_MAX = np.array([0.27805416584, 0.150053856522, 0.624304151535])
BOX_MARGIN = 0.02

RED = "\x1b[31m"
YELLOW = "\x1b[33m"
GREEN = "\x1b[32m"
DIM = "\x1b[2m"


# --------------------------------------------------------------------------- #
# small math helpers (mirror uma_ros_py_node.py / teleop_state.py)
# --------------------------------------------------------------------------- #
def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def quat_inv(q):
    n = sum(v * v for v in q)
    if n <= 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (q[0] / n, -q[1] / n, -q[2] / n, -q[3] / n)


def quat_from_rpy(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        sy * cp * sr + cy * sp * cr,
        sy * cp * cr - cy * sp * sr,
    )


def quat_to_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def quat_to_rot(q):
    w, x, y, z = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def T_xyz_rpy(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0, scale=1.0):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    T[:3, 3] = [x * scale, y * scale, z * scale]
    return T


def T_xyz_quat(x, y, z, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_rot(q)
    T[:3, 3] = [x, y, z]
    return T


def T_inv_rigid(T):
    inv = np.eye(4)
    R = T[:3, :3]
    inv[:3, :3] = R.T
    inv[:3, 3] = -R.T @ T[:3, 3]
    return inv


def pose6_to_T(p):
    return T_xyz_rpy(p[0], p[1], p[2], p[3], p[4], p[5])


def T_to_pose6(T):
    roll = math.atan2(T[2, 1], T[2, 2])
    pitch = math.asin(max(-1.0, min(1.0, -T[2, 0])))
    yaw = math.atan2(T[1, 0], T[0, 0])
    return [T[0, 3], T[1, 3], T[2, 3], roll, pitch, yaw]


def rotvec(R):
    cos_a = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    angle = math.acos(cos_a)
    if angle < 1e-9:
        return np.zeros(3)
    if abs(math.pi - angle) < 1e-5:
        vals, vecs = np.linalg.eig(R)
        axis = vecs[:, int(np.argmin(np.abs(vals - 1.0)))].real
        n = np.linalg.norm(axis)
        return axis / max(n, 1e-12) * angle
    return (
        np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
        / (2.0 * math.sin(angle))
        * angle
    )


def rot_from_rotvec(v):
    angle = float(np.linalg.norm(v))
    if angle < 1e-12:
        return np.eye(3)
    axis = v / angle
    K = np.array(
        [[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]]
    )
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * (K @ K)


# --------------------------------------------------------------------------- #
# key monitor: sample fast, queue events, never lose a double-click
# --------------------------------------------------------------------------- #
class KeyMonitor:
    """Read key events at ~200 Hz so a slow control loop cannot miss them.

    The main loop can spend tens of milliseconds in IK / move_js / feedback
    reads. Polling the UMA state only once per control frame used to drop the
    second double-click (the state keeps only the latest event), which made
    DISABLE unreliable. This thread polls independently and queues every event.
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


# --------------------------------------------------------------------------- #
# handle model: same chain as uma_ros_py_node.update_and_publish_pose()
# --------------------------------------------------------------------------- #
class HandleModel:
    """Piper handle pose from E1/E2/E3 + IMU, with the bridge's defaults."""

    # uma_bringup/uma_bringup/bridge_launch.py:_HANDLE_SEGMENTS (Piper)
    SEG0 = [0.0, 0.0, 0.0534, 0.0, 0.0, 0.0]
    SEG1 = [0.0, 0.0, 0.0, 1.5707963, 0.0, 3.1415926]
    SEG2 = [0.220, 0.0, 0.0, 0.0, 0.0, -1.5707963]
    SEG3 = [-0.04804, -0.19115, 0.05487, 1.5707963, 0.0, 0.0]

    def __init__(self, side: str = "right"):
        if side not in ("left", "right"):
            raise ValueError("side must be left or right")
        self.side = side
        self.angle_reverse = side == "right"
        self.world_to_base_y = -0.15 if side == "right" else 0.1
        self.gripper_length = 0.14
        self.angle_value = 0.35       # uma_ros_py_node.py default
        self.add_angle = True
        self.imu_reverse = True
        self.imu_zero = (1.0, 0.0, 0.0, 0.0)
        self.base_q = None
        self.imu_base = None
        self.latest = None

    def ready(self, state: UmaState) -> bool:
        return (
            state.mt_sensor_get[1] > 0
            and state.mt_sensor_get[2] > 0
            and state.mt_sensor_get[3] > 0
            and state.imu_orientation_get > 0
        )

    def reset(self, state: UmaState) -> None:
        self.base_q = [
            state.mt_sensor_states[i].angle_rad for i in (1, 2, 3)
        ]
        self.imu_base = (
            state.imu_orientation_state.w,
            state.imu_orientation_state.x,
            state.imu_orientation_state.y,
            state.imu_orientation_state.z,
        )
        self.latest = self.pose(state)

    def pose(self, state: UmaState) -> np.ndarray:
        if self.base_q is None or self.imu_base is None:
            raise RuntimeError("HandleModel.reset() must be called first")

        k = -1.0 if self.angle_reverse else 1.0
        e = [
            state.mt_sensor_states[i].angle_rad for i in (1, 2, 3)
        ]
        angle0 = -(e[0] - self.base_q[0])
        angle1 = k * (e[1] - self.base_q[1])
        angle2 = -k * (e[2] - self.base_q[2])
        if self.add_angle:
            angle2 += self.angle_value

        # IMU relative rotation, with the bridge's imu_reverse convention.
        cur_imu = (
            state.imu_orientation_state.w,
            state.imu_orientation_state.x,
            state.imu_orientation_state.y,
            state.imu_orientation_state.z,
        )
        imu_diff = quat_mul(quat_inv(self.imu_base), cur_imu)
        if self.imu_reverse:
            r, p, y = quat_to_rpy(imu_diff)
            imu_diff = quat_from_rpy(-r, -p, y)
        cur_imu_diff = quat_mul(self.imu_zero, imu_diff)

        s0, s1, s2, s3 = self.SEG0, self.SEG1, self.SEG2, self.SEG3
        T = T_xyz_rpy(0.0, self.world_to_base_y, 0.0, 0.0, 0.0, 0.0)
        T = T @ T_xyz_rpy(
            s0[0], s0[1], s0[2], s0[3], s0[4], angle0 + s0[5]
        )
        T = T @ T_xyz_rpy(
            s1[0], s1[1], s1[2], s1[3], s1[4] - angle1, s1[5]
        )
        T = T @ T_xyz_rpy(
            s2[0], s2[1], s2[2], s2[3], s2[4], angle2 + s2[5]
        )
        T = T @ T_xyz_rpy(
            s3[0], s3[1], s3[2] * k, s3[3], s3[4], s3[5]
        )

        imu_T = T_xyz_quat(T[0, 3], T[1, 3], T[2, 3], cur_imu_diff)
        imu_T = T_inv_rigid(T) @ imu_T
        T = T @ imu_T @ T_xyz_rpy(0.0, 0.0, self.gripper_length)
        self.latest = T
        return T


def heading_mapping(R: np.ndarray) -> np.ndarray:
    """teleop_state.build_heading_mapping: handle forward -> base +X, Z up."""
    forward = np.array(R[:, 0], dtype=float)
    forward[2] = 0.0
    n = np.linalg.norm(forward)
    if n <= math.sin(math.radians(15.0)):
        raise ValueError("handle is nearly vertical; level it before enabling")
    forward /= n
    up = np.array([0.0, 0.0, 1.0])
    return np.vstack((forward, np.cross(up, forward), up))


def horizontal_target(arm_start, handle_start, handle_cur, mapping):
    """teleop_state.build_horizontal_target."""
    target = arm_start.copy()
    target[:3, 3] += mapping @ (handle_cur[:3, 3] - handle_start[:3, 3])
    rotation_delta = handle_cur[:3, :3] @ handle_start[:3, :3].T
    target[:3, :3] = mapping @ rotation_delta @ mapping.T @ arm_start[:3, :3]
    return target


# --------------------------------------------------------------------------- #
# Piper FK + damped-least-squares IK (MDH, same tables as pyAgxArm)
# --------------------------------------------------------------------------- #
class PiperIK:
    def __init__(self, robot: str = "piper_x"):
        if robot not in ROBOT_MODELS:
            raise ValueError(f"unsupported robot: {robot}")
        self.robot = robot
        self.mdh = get_mdh(robot)
        self.limits = np.array(
            [ROBOT_JOINT_LIMIT_PRESET[robot][f"joint{i}"] for i in range(1, 7)],
            dtype=float,
        )

    def fk(self, q) -> np.ndarray:
        return pose6_to_T(
            fk_from_mdh(self.mdh, [float(v) for v in q])
        )

    def error(self, target: np.ndarray, q) -> np.ndarray:
        cur = self.fk(q)
        e = np.zeros(6)
        e[:3] = target[:3, 3] - cur[:3, 3]
        e[3:] = rotvec(target[:3, :3] @ cur[:3, :3].T)
        return e

    def solve(self, target, q0, iterations=30, damping=0.01, max_step=0.25):
        q = np.clip(np.array(q0, dtype=float), self.limits[:, 0], self.limits[:, 1])
        eps = 1e-5
        for _ in range(iterations):
            e = self.error(target, q)
            if np.linalg.norm(e[:3]) < 1e-4 and np.linalg.norm(e[3:]) < 1e-3:
                break
            cur = self.fk(q)
            J = np.zeros((6, 6))
            for i in range(6):
                q2 = q.copy()
                q2[i] += eps
                nxt = self.fk(q2)
                J[:3, i] = (nxt[:3, 3] - cur[:3, 3]) / eps
                J[3:, i] = rotvec(nxt[:3, :3] @ cur[:3, :3].T) / eps
            try:
                dq = J.T @ np.linalg.solve(
                    J @ J.T + damping * damping * np.eye(6), e
                )
            except np.linalg.LinAlgError:
                break
            n = float(np.linalg.norm(dq))
            if n > max_step:
                dq *= max_step / n
            q = np.clip(q + dq, self.limits[:, 0], self.limits[:, 1])
        return q, self.error(target, q)


# --------------------------------------------------------------------------- #
# optional real Piper (pyAgxArm)
# --------------------------------------------------------------------------- #
def open_piper(can_port: str, robot_model: str, timeout: float = 15.0):
    from pyAgxArm import (
        AgxArmFactory,
        create_agx_arm_config,
        resolve_firmware_profile,
    )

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
        time.sleep(0.1)
        fw = robot.get_firmware()
    profile = resolve_firmware_profile(robot_model, fw["software_version"])
    robot.disconnect()

    cfg = create_agx_arm_config(
        robot=robot_model,
        firmeware_version=profile,
        interface="socketcan",
        channel=can_port,
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    return robot, fw["software_version"], profile


def read_arm_q(robot, timeout: float = 2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ja = robot.get_joint_angles()
        if ja is not None and len(ja.msg) == 6:
            return np.array(ja.msg, dtype=float)
        time.sleep(0.02)
    raise TimeoutError("no fresh Piper joint feedback")


def read_arm_q_or_none(robot, timeout: float = 0.3):
    try:
        return read_arm_q(robot, timeout)
    except TimeoutError:
        return None


def clamp_target_position(T, stats):
    lo = BOX_MIN + BOX_MARGIN
    hi = BOX_MAX - BOX_MARGIN
    p = T[:3, 3].copy()
    clipped = np.clip(p, lo, hi)
    if not np.allclose(p, clipped):
        stats["clamped"] = True
        T[:3, 3] = clipped
    return T


def limit_target(last, target, max_dp, max_dr):
    """Rate-limit a pose target relative to the previous target."""
    out = target.copy()
    dp = out[:3, 3] - last[:3, 3]
    n = np.linalg.norm(dp)
    if n > max_dp:
        out[:3, 3] = last[:3, 3] + dp * (max_dp / n)
    dR = out[:3, :3] @ last[:3, :3].T
    v = rotvec(dR)
    n = np.linalg.norm(v)
    if n > max_dr:
        out[:3, :3] = rot_from_rotvec(v * (max_dr / n)) @ last[:3, :3]
    return out


# --------------------------------------------------------------------------- #
# display
# --------------------------------------------------------------------------- #
def fmt_pose(T):
    p = T_to_pose6(T)
    return (
        f"x {p[0]: .3f}  y {p[1]: .3f}  z {p[2]: .3f}   "
        f"r {math.degrees(p[3]): 6.1f}  p {math.degrees(p[4]): 6.1f}  "
        f"y {math.degrees(p[5]): 6.1f}"
    )


def render(
    *,
    handle_state,
    target,
    arm_pose,
    q_solved,
    q_arm,
    ik_error,
    ik_ok,
    limits,
    robot,
    teleop_on,
    mode,
    handle_can,
    arm_can,
    hz,
    speed,
    elapsed,
    status,
    warning,
    cols,
    color,
):
    rule = "─" * max(20, min(cols - 1, 110))
    lines = []
    model = "Piper X" if robot == "piper_x" else "Piper"
    title = f" {model} teleop mapping test"
    right = (
        f"handle={handle_can}  arm={arm_can or 'SIM'}  [{mode}]"
        f"  spd={speed}%  {hz:4.1f} Hz  {mmss(elapsed)}"
    )
    pad = max(1, cols - len(title) - len(right))
    lines.append(title + " " * pad + right)
    lines.append(rule)

    te = "ON " if teleop_on else "OFF"
    te_color = GREEN if teleop_on else YELLOW
    hint = "moving" if teleop_on else "double-click inner key; R re-anchors"
    lines.append(f" Teleop  {paint(te_color, te, color)}  ({hint})")

    if handle_state is None:
        lines.append(paint(DIM, " waiting for handle data ...", color))
    else:
        e = [
            wrap_deg(math.degrees(handle_state.mt_sensor_states[i].angle_deg))
            for i in (1, 2, 3)
        ]
        w = handle_state.imu_orientation_state
        r, p, y = quat_to_rpy((w.w, w.x, w.y, w.z))
        lines.append(
            f" Handle   E1 {e[0]:7.2f}  E2 {e[1]:7.2f}  E3 {e[2]:7.2f} deg"
            f"   IMU r {math.degrees(r):6.1f} p {math.degrees(p):6.1f}"
            f" y {math.degrees(y):6.1f} deg"
        )
        trig = max(0, min(100, handle_state.handle_state.trigger))
        lines.append(f" Trigger  {trig:3d}%")

    lines.append(rule)
    pos_err = np.linalg.norm(ik_error[:3]) * 1000 if ik_error is not None else 0.0
    rot_err = (
        math.degrees(np.linalg.norm(ik_error[3:])) if ik_error is not None else 0.0
    )
    solve_state = "OK" if ik_ok else "NOT CONVERGED"
    solve_color = GREEN if ik_ok else RED
    lines.append(
        f" Solved joint angles ({model})"
        f"        IK {pos_err:6.2f} mm / {rot_err:5.2f} deg  "
        + paint(solve_color, solve_state, color)
    )
    if q_solved is not None:
        for i in range(6):
            q = float(q_solved[i])
            lo, hi = float(limits[i][0]), float(limits[i][1])
            span = max(hi - lo, 1e-9)
            near = "LIMIT" if min(q - lo, hi - q) < 0.08 * span else "     "
            lines.append(
                f"  J{i + 1}  {math.degrees(q):+9.3f} deg   {q:+9.5f} rad"
                f"   range [{math.degrees(lo):+7.1f}, "
                f"{math.degrees(hi):+7.1f}]  {near}"
            )

    lines.append(rule)
    if target is not None:
        lines.append(f" Target   {fmt_pose(target)}")
    if arm_pose is not None:
        lines.append(f" Arm      {fmt_pose(arm_pose)}")
    if q_arm is not None:
        lines.append(
            " Arm q   [" + "  ".join(f"{v:+.3f}" for v in q_arm) + " ]"
        )
    lines.append(rule)
    lines.append(f" {status}")
    if warning:
        lines.append(paint(RED, " " + warning, color))
    if sys.stdout.isatty():
        lines.append(paint(DIM, " Ctrl+C to quit", color))
    return "\n".join(lines)


# --------------------------------------------------------------------------- #
# self test: mapping + IK on synthetic handle motion (no CAN)
# --------------------------------------------------------------------------- #
def self_test(robot: str) -> None:
    ik = PiperIK(robot)
    q0 = PIPER_HOME_Q.copy()
    arm_start = ik.fk(q0)
    handle_start = T_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    M = heading_mapping(handle_start[:3, :3])

    np.random.seed(7)
    worst_p = worst_r = 0.0
    for _ in range(40):
        dp = np.random.uniform(-0.05, 0.05, 3)
        dr = np.random.uniform(-0.15, 0.15, 3)
        handle_cur = handle_start.copy()
        handle_cur[:3, 3] += dp
        handle_cur[:3, :3] = rot_from_rotvec(dr) @ handle_start[:3, :3]
        target = horizontal_target(arm_start, handle_start, handle_cur, M)
        q, e = ik.solve(target, q0, iterations=40)
        worst_p = max(worst_p, np.linalg.norm(e[:3]))
        worst_r = max(worst_r, np.linalg.norm(e[3:]))

    print(f"self-test: 40 random handle deltas")
    print(f"  worst position error : {worst_p * 1000:.3f} mm")
    print(f"  worst rotation error : {math.degrees(worst_r):.4f} deg")
    if worst_p < 1e-3 and worst_r < 1e-3:
        print("  OK")
    else:
        print("  FAIL")
        raise SystemExit(1)


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--handle-can", default="can_lh")
    p.add_argument("--robot", default="piper_x", choices=ROBOT_MODELS,
                   help="follower model (default: piper_x, same as UMA_mapping)")
    p.add_argument("--arm-can", default=None,
                   help="Piper SocketCAN interface; omit for simulated arm")
    p.add_argument("--execute", action="store_true",
                   help="send move_js commands to the real Piper (requires --arm-can)")
    p.add_argument("--side", default="right", choices=["left", "right"])
    p.add_argument("--hz", type=float, default=20.0)
    p.add_argument("--speed", type=int, default=10,
                   help="speed percent in execute mode; hard-capped at 10")
    p.add_argument("--max-dp", type=float, default=0.005,
                   help="max target translation change per frame (m)")
    p.add_argument("--max-dr", type=float, default=0.03,
                   help="max target rotation change per frame (rad)")
    p.add_argument("--max-step", type=float, default=0.03,
                   help="max joint change per frame (rad)")
    p.add_argument("--auto-start", action="store_true",
                   help="enable teleop immediately instead of waiting for the key")
    p.add_argument("--once", action="store_true",
                   help="print one snapshot and exit (solved angles included)")
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--no-color", action="store_true")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    if args.self_test:
        self_test(args.robot)
        return
    if args.execute and not args.arm_can:
        raise SystemExit("[!] --execute requires --arm-can")
    if args.execute and args.auto_start:
        raise SystemExit(
            "[!] --auto-start is not allowed with --execute; "
            "double-click the handle inner key to start motion"
        )
    if args.execute and args.speed > 10:
        raise SystemExit("[!] --speed above 10% is not allowed")
    if args.hz <= 0:
        raise SystemExit("[!] --hz must be > 0")

    for iface in [args.handle_can] + ([args.arm_can] if args.arm_can else []):
        state = iface_state(iface)
        if state != "UP":
            raise SystemExit(
                f"[!] {iface} is {state}. Bring it up:\n"
                f"    sudo ip link set {iface} up type can bitrate 1000000"
            )

    ik = PiperIK(args.robot)
    handle = HandleModel(args.side)
    handle_device = UmaBase.open(args.handle_can)

    # Require live handle data BEFORE touching the arm, so a dead handle can
    # never leave the follower enabled by a failed startup.
    state = handle_device.get_uma_state()
    deadline = time.monotonic() + 10.0
    while not handle.ready(state):
        if time.monotonic() > deadline:
            handle_device.disconnect()
            raise SystemExit(
                f"[!] handle encoders/IMU not ready on {args.handle_can}: "
                f"mt_sensor_get={state.mt_sensor_get}, "
                f"imu_orientation_get={state.imu_orientation_get}. "
                "Check handle power, CAN wiring and the adapter; "
                "the arm was not enabled."
            )
        time.sleep(0.05)
        state = handle_device.get_uma_state()

    robot = None
    arm_label = "SIM"
    if args.arm_can:
        robot, fw, _profile = open_piper(args.arm_can, args.robot)
        arm_label = f"{args.arm_can}({fw})"
        if args.execute:
            robot.set_installation_pos(robot.OPTIONS.INSTALLATION_POS.HORIZONTAL)
            robot.set_speed_percent(max(1, min(10, args.speed)))
            deadline = time.monotonic() + 5.0
            while not robot.enable():
                if time.monotonic() > deadline:
                    raise SystemExit("[!] robot enable timed out")
                time.sleep(0.02)
            print(
                "Arm enabled. Motion needs a double-click of the handle "
                "inner key. Ctrl+C aborts."
            )
    else:
        print(f"Simulated {args.robot} (no arm commands).")

    q_sim = PIPER_HOME_Q.copy()

    # Re-read after the arm enable so the anchor uses a fresh handle sample.
    state = handle_device.get_uma_state()
    if not handle.ready(state):
        handle_device.disconnect()
        if robot is not None:
            robot.disconnect()
        raise SystemExit(
            "[!] handle data stopped after the arm was enabled "
            f"(mt_sensor_get={state.mt_sensor_get}, "
            f"imu_orientation_get={state.imu_orientation_get}). The arm is "
            "still enabled and holding position; power-cycle or disable it "
            "before retrying."
        )
    handle.reset(state)

    # Anchor: current arm pose + current handle pose.
    q_display = read_arm_q(robot) if robot is not None else q_sim.copy()
    arm_start = ik.fk(q_display)
    handle_start = handle.pose(state)
    try:
        mapping = heading_mapping(handle_start[:3, :3])
        mapping_error = ""
    except ValueError as exc:
        mapping = np.eye(3)
        mapping_error = str(exc)

    target = arm_start.copy()
    last_target = arm_start.copy()
    q_display, ik_err = ik.solve(target, q_display)
    ik_ok = True
    q_arm = None if robot is None else q_display.copy()

    teleop_on = bool(args.auto_start) and not mapping_error
    status = (
        "ON — tracking handle"
        if teleop_on
        else (
            f"OFF — {mapping_error}"
            if mapping_error
            else "OFF — double-click the inner key to enable"
        )
    )
    warning = ""
    start = time.monotonic()
    last_draw = 0.0
    period = 1.0 / args.hz
    plain_period = 1.0
    prev_handle_total = sum(state.mt_sensor_get)
    last_handle_change = time.monotonic()
    reanchor = False
    stdin_tty = sys.stdin is not None and sys.stdin.isatty()

    def _terminate(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _terminate)

    key_monitor = KeyMonitor(handle_device)
    key_monitor.start()

    try:
        with Screen(color=not args.no_color, interactive=not args.once) as screen:
            while True:
                now = time.monotonic()
                state = handle_device.get_uma_state()
                h_pose = handle.pose(state)
                warning = ""

                total = sum(state.mt_sensor_get)
                if total != prev_handle_total:
                    prev_handle_total = total
                    last_handle_change = now
                handle_stale = (now - last_handle_change) > 0.3

                arm_fresh = True
                if robot is not None:
                    q_read = read_arm_q_or_none(robot, 0.3)
                    if q_read is None:
                        arm_fresh = False
                    else:
                        q_arm = q_read

                # R: re-anchor to the current handle pose and current solution.
                if stdin_tty and not args.once:
                    ready, _, _ = select.select([sys.stdin], [], [], 0)
                    if ready:
                        if sys.stdin.readline().strip().lower().startswith("r"):
                            reanchor = True

                # Inner-key double-click toggles motion (right: key 0x01).
                # Drain every queued event; do not compare a single snapshot.
                while True:
                    event = key_monitor.get()
                    if event is None:
                        break
                    key_id, click_type = event
                    inner = 0x01 if args.side == "right" else 0x02
                    if key_id != inner or click_type != 0x02:
                        continue
                    if not teleop_on:
                        if robot is not None and args.execute:
                            try:
                                q_display = read_arm_q(robot)
                            except TimeoutError as exc:
                                warning = f"cannot enable: {exc}"
                            else:
                                reanchor = True
                                teleop_on = True
                        else:
                            reanchor = True
                            teleop_on = True
                    else:
                        teleop_on = False
                        status = "OFF — double-click the inner key to enable"
                        # Stop immediately: hold the current measured joint
                        # positions instead of leaving the last streamed target.
                        if (
                            robot is not None
                            and args.execute
                            and q_arm is not None
                        ):
                            try:
                                robot.move_js([float(v) for v in q_arm])
                            except Exception as exc:
                                warning = f"hold on disable failed: {exc}"

                if reanchor:
                    reanchor = False
                    if robot is not None and q_arm is not None:
                        q_display = q_arm.copy()
                    arm_start = ik.fk(q_display)
                    handle_start = h_pose.copy()
                    try:
                        mapping = heading_mapping(handle_start[:3, :3])
                        mapping_error = ""
                    except ValueError as exc:
                        mapping_error = str(exc)
                        warning = f"re-anchor failed: {exc}"
                    target = arm_start.copy()
                    last_target = arm_start.copy()
                    q_display, ik_err = ik.solve(target, q_display)
                    ik_ok = True

                if handle_stale:
                    warning = "handle data stale — holding"
                else:
                    raw_target = horizontal_target(
                        arm_start, handle_start, h_pose, mapping
                    )
                    stats = {"clamped": False}
                    raw_target = limit_target(
                        last_target, raw_target, args.max_dp, args.max_dr
                    )
                    raw_target = clamp_target_position(raw_target, stats)
                    last_target = raw_target

                    q_new, ik_err = ik.solve(raw_target, q_display)
                    dq = q_new - q_display
                    n = float(np.linalg.norm(dq))
                    if n > args.max_step:
                        q_new = q_display + dq * (args.max_step / n)
                        ik_err = ik.error(raw_target, q_new)
                    q_display = q_new
                    target = raw_target
                    ik_ok = (
                        np.linalg.norm(ik_err[:3]) < 0.02
                        and np.linalg.norm(ik_err[3:]) < 0.2
                    )
                    if stats["clamped"]:
                        warning = "target clamped to workspace box"

                if (
                    args.execute
                    and teleop_on
                    and arm_fresh
                    and not handle_stale
                    and ik_ok
                ):
                    try:
                        robot.move_js([float(v) for v in q_display])
                    except Exception as exc:
                        teleop_on = False
                        warning = f"move_js failed: {exc}"

                if robot is not None:
                    arm_pose = ik.fk(q_arm if q_arm is not None else q_display)
                else:
                    q_sim = q_display.copy()
                    arm_pose = ik.fk(q_sim)

                if teleop_on:
                    status = "ON — tracking handle"
                elif mapping_error:
                    status = f"OFF — {mapping_error}"
                else:
                    status = "OFF — double-click the inner key to enable"

                cols = shutil.get_terminal_size((100, 30)).columns
                frame = render(
                    handle_state=state,
                    target=target,
                    arm_pose=arm_pose,
                    q_solved=q_display,
                    q_arm=(q_arm if robot is not None else None),
                    ik_error=ik_err,
                    ik_ok=ik_ok,
                    limits=ik.limits,
                    robot=args.robot,
                    teleop_on=teleop_on,
                    mode=("EXEC" if args.execute else "DRY-RUN"),
                    handle_can=args.handle_can,
                    arm_can=arm_label,
                    hz=args.hz,
                    speed=args.speed,
                    elapsed=now - start,
                    status=status,
                    warning=warning,
                    cols=cols,
                    color=screen.color,
                )

                tty = sys.stdout.isatty()
                if args.once:
                    screen.draw(frame)
                    return
                due = (now - last_draw) >= (period if tty else plain_period)
                if due:
                    screen.draw(frame)
                    last_draw = now

                time.sleep(min(period, 0.05))
    except KeyboardInterrupt:
        pass
    finally:
        key_monitor.stop()
        handle_device.disconnect()
        if robot is not None:
            robot.disconnect()


if __name__ == "__main__":
    main()
