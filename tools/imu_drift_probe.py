#!/usr/bin/env python3
"""IMU 零点漂移探针（只读）。

用途：区分两种完全不同的“漂移”：

1. 传感器/固件漂移：手柄静止时，IMU 自己输出的四元数还在变。
2. 数学漂移：手柄四元数没问题，但遥操作代码把每帧的旋转向量直接相加，
   SO(3) 不可交换，绕一圈回到同一姿态后 Σlog 不为 0，J4-J6 就会残留一个
   很大的零点偏移。剧烈运动后尤其明显。

`--simulate` 不需要硬件，直接演示第 2 种情况。
`--static` 把手柄放稳，测第 1 种情况（陀螺零偏 + 姿态漂移率）。
`--live` 边摇边看 `rel`（锚点法）和 `inc`（旧 teleop 的累加法）的差别：
摇几下再回到起始姿态，`rel` 回到 0，而 `inc` 会留下几十度。

本脚本只读 UMA 示教器，不连接、不使能、不发送任何机械臂指令。

    uv run python tools/imu_drift_probe.py --simulate
    uv run python tools/imu_drift_probe.py --static --can can_lh --seconds 60
    uv run python tools/imu_drift_probe.py --live --can can_lh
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
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from uma_sdk import UmaBase  # noqa: E402

from show_handle import ensure_can_up, handle_ready  # noqa: E402


# --------------------------------------------------------------------------- #
# 数学
# --------------------------------------------------------------------------- #
def quat_to_mat(w, x, y, z):
    if w * w + x * x + y * y + z * z < 1e-18:
        return Rotation.identity().as_matrix()
    return Rotation.from_quat((x, y, z, w)).as_matrix()


def so3_log(rot):
    return Rotation.from_matrix(rot).as_rotvec()


def hat(w):
    return np.array([
        [0.0, -w[2], w[1]],
        [w[2], 0.0, -w[0]],
        [-w[1], w[0], 0.0],
    ])


def so3_exp(w):
    theta = float(np.linalg.norm(w))
    if theta < 1e-12:
        return np.eye(3)
    k = hat(np.asarray(w, dtype=float) / theta)
    return np.eye(3) + math.sin(theta) * k + (1.0 - math.cos(theta)) * (k @ k)


def quat_of(state):
    o = state.imu_orientation_state
    return float(o.w), float(o.x), float(o.y), float(o.z)


def rot_of(state):
    return quat_to_mat(*quat_of(state))


def deg3(v):
    return " ".join(f"{math.degrees(float(x)):+7.2f}" for x in v)


def norm3(v):
    return math.degrees(float(np.linalg.norm(v)))


# --------------------------------------------------------------------------- #
# 仿真：证明累加旋转向量是路径相关的
# --------------------------------------------------------------------------- #
def closed_loop(amplitude, samples=100, seconds=2.0):
    """一条起点=终点=单位姿态的光滑闭合路径。

    用指数坐标 r(t) = (A sin 2πt, B sin 2πt, C sin 4πt)，t∈[0,1]。
    这是真实可执行的手柄轨迹：先绕 x/y 摇，再绕 z 摆回来。
    """
    ax, ay, az = amplitude
    path = []
    for k in range(samples + 1):
        t = k / samples
        r = np.array([
            ax * math.sin(2.0 * math.pi * t),
            ay * math.sin(2.0 * math.pi * t),
            az * math.sin(4.0 * math.pi * t),
        ])
        path.append(so3_exp(r))
    return path, seconds


def simulate():
    print("闭合姿态路径：起点和终点都是同一姿态，理论上相对旋转 = 0")
    print("每行对比两种算法（采样 50 Hz，2 秒）：")
    print("  inc  = Σ so3_log(R[k-1]^T R[k])      旧 teleop 的累加法（对照）")
    print("  rel  = so3_log(R[0]^T R[N])          锚点法（一次性求相对旋转）")
    print()
    cases = [
        ((math.radians(30), math.radians(30), math.radians(15)), "小幅快摇"),
        ((math.radians(60), math.radians(60), math.radians(30)), "中幅摇动"),
        ((math.radians(90), math.radians(45), math.radians(45)), "大幅摇动"),
        ((math.radians(120), math.radians(90), math.radians(60)), "剧烈摇动"),
    ]
    for amp, label in cases:
        path, seconds = closed_loop(amp)
        inc = np.zeros(3)
        max_step = 0.0
        for k in range(len(path) - 1):
            step = so3_log(path[k].T @ path[k + 1])
            max_step = max(max_step, float(np.linalg.norm(step)))
            inc += step
        rel = so3_log(path[0].T @ path[-1])
        print(
            f"{label:6s} 幅度={tuple(round(math.degrees(a)) for a in amp)}°  "
            f"单帧最大={math.degrees(max_step):5.2f}°"
        )
        print(f"  inc = [{deg3(inc)}]°  |inc|={norm3(inc):6.2f}°")
        print(f"  rel = [{deg3(rel)}]°  |rel|={norm3(rel):6.2f}°")
        print()

    # 对照：原路返回时累加法应该精确抵消（只说明误差不是数值噪声）
    rng = np.random.default_rng(0)
    fwd = []
    R = np.eye(3)
    for _ in range(40):
        w = rng.normal(0.0, math.radians(6.0), 3)
        fwd.append((R, so3_exp(w)))
        R = fwd[-1][1]
    inc = np.zeros(3)
    for R0, R1 in fwd:
        inc += so3_log(R0.T @ R1)
    for R0, R1 in reversed(fwd):
        inc += so3_log(R1.T @ R0)
    print("对照：随机 40 步再原路返回（理论上应精确回到 0）")
    print(f"  inc = [{deg3(inc)}]°  |inc|={norm3(inc):.6f}°")
    print()
    print("结论：误差不是数值噪声，而是把不同坐标系下的旋转向量直接相加造成的")
    print("      路径相关项。摇得越猛、路径越不接近原路返回，残留越大。")
    print("      锚点法 rel 恒为 0，不受路径影响。")


# --------------------------------------------------------------------------- #
# 实测
# --------------------------------------------------------------------------- #
def wait_ready(device, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        state = device.get_uma_state()
        if handle_ready(state):
            return state
        time.sleep(0.05)
    raise TimeoutError("示教器未就绪（检查供电/CAN/波特率）")


def open_handle(channel):
    ensure_can_up(channel, 1_000_000)
    device = UmaBase.open(channel)
    wait_ready(device)
    return device


def static_mode(args):
    device = open_handle(args.can)
    try:
        print(f"等待 {args.settle:.0f} s 让手柄内部融合收敛 ...", flush=True)
        time.sleep(args.settle)
        state = device.get_uma_state()
        R0 = rot_of(state)
        t0 = time.monotonic()
        cnt_prev = state.imu_orientation_get
        cnt_t = t0
        hz = 0.0
        samples = []
        print(f"静止测量 {args.seconds:.0f} s：手柄保持不动 ...", flush=True)
        next_print = t0 + 5.0
        while True:
            now = time.monotonic()
            if now - t0 >= args.seconds:
                break
            state = device.get_uma_state()
            if not handle_ready(state):
                time.sleep(0.02)
                continue
            cnt = state.imu_orientation_get
            if now - cnt_t >= 0.5:
                hz = ((cnt - cnt_prev) % state.loop_len) / (now - cnt_t)
                cnt_prev, cnt_t = cnt, now
            R = rot_of(state)
            rel = so3_log(R0.T @ R)
            o = state.imu_angular_velocity_state
            g = np.array([o.x, o.y, o.z])
            la = state.imu_linear_acceleration_state
            a = np.array([la.x, la.y, la.z])
            samples.append((now - t0, rel.copy(), g.copy(), a.copy()))
            if now >= next_print:
                print(f"  {now - t0:5.1f}s  rel=[{deg3(rel)}]°  "
                      f"gyro=[{deg3(g)}]°/s  imu={hz:4.1f}Hz", flush=True)
                next_print += 5.0
            time.sleep(0.01)
    finally:
        device.disconnect()

    if len(samples) < 10:
        print("采样太少，无法统计")
        return 2
    t = np.array([s[0] for s in samples])
    rel = np.array([s[1] for s in samples])
    gyro = np.array([s[2] for s in samples])
    acc = np.array([s[3] for s in samples])

    print()
    print(f"样本 {len(samples)}，时长 {t[-1]:.1f} s，IMU 姿态帧率约 {hz:.1f} Hz")
    if hz < 1.0:
        print("警告：没有收到新的 IMU 姿态帧，下面的漂移数据不可信")
    print("陀螺零偏（静止时应接近 0）：")
    for i, name in enumerate("xyz"):
        print(f"  {name}: 均值 {math.degrees(gyro[:, i].mean()):+8.3f} °/s  "
              f"标准差 {math.degrees(gyro[:, i].std()):7.3f} °/s  "
              f"峰峰 {math.degrees(np.ptp(gyro[:, i])):7.3f} °/s")
    print(f"  合矢量均值 {math.degrees(np.linalg.norm(gyro.mean(axis=0))):.3f} °/s")
    print("姿态漂移（锚点法，静止时应该不变）：")
    for i, name in enumerate("xyz"):
        slope = np.polyfit(t, rel[:, i], 1)[0]
        print(f"  {name}: 起止 {math.degrees(rel[0, i]):+7.2f} -> "
              f"{math.degrees(rel[-1, i]):+7.2f} °  "
              f"斜率 {math.degrees(slope) * 60.0:+8.2f} °/min  "
              f"标准差 {math.degrees(rel[:, i].std()):6.2f} °")
    print(f"  合矢量最大偏移 {max(norm3(v) for v in rel):.2f}°")
    print(f"加速度模长均值 {np.linalg.norm(acc, axis=1).mean():.3f} m/s²"
          f"（静止应为 9.8 左右）")
    print()
    print("判读：若陀螺均值/姿态斜率明显非零，是手柄内部融合/零偏问题；")
    print("      若静止时 rel 很稳，但摇动回位后 J4-J6 有残留，则是累加算法的")
    print("      路径相关问题（--simulate 已演示）。")


def read_key(fd):
    if fd is None:
        return None
    ready, _, _ = select.select([fd], [], [], 0)
    if not ready:
        return None
    return os.read(fd, 1)


def live_mode(args):
    device = open_handle(args.can)
    fd = sys.stdin.fileno() if sys.stdin.isatty() else None
    saved = None
    logf = None
    try:
        if fd is not None:
            saved = termios.tcgetattr(fd)
            tty.setcbreak(fd)
        if args.log:
            logf = open(args.log, "w", encoding="utf-8", buffering=1)
            logf.write("t,rel_x,rel_y,rel_z,inc_x,inc_y,inc_z,"
                       "gx,gy,gz,ax,ay,az\n")

        state = wait_ready(device)
        R0 = rot_of(state)
        R_prev = R0
        inc = np.zeros(3)
        t0 = time.monotonic()
        last_draw = 0.0
        cnt_prev = state.imu_orientation_get
        cnt_t = t0
        hz = 0.0
        print("摇动手柄再回到起始姿态；r=重新锚点，q/ESC=退出", flush=True)
        while True:
            key = read_key(fd)
            if key in (b"q", b"\x1b"):
                break
            now = time.monotonic()
            state = device.get_uma_state()
            if not handle_ready(state):
                if now - last_draw > 0.2:
                    print("等待示教器数据 ...", flush=True)
                    last_draw = now
                time.sleep(0.02)
                continue
            R = rot_of(state)
            rel = so3_log(R0.T @ R)
            inc += so3_log(R_prev.T @ R)   # 旧 teleop 的累加（只用于对照）
            R_prev = R
            if key == b"r":
                R0 = R
                inc = np.zeros(3)
                print("已重新锚点", flush=True)

            cnt = state.imu_orientation_get
            if now - cnt_t >= 0.5:
                hz = ((cnt - cnt_prev) % state.loop_len) / (now - cnt_t)
                cnt_prev, cnt_t = cnt, now
            o = state.imu_angular_velocity_state
            g = np.array([o.x, o.y, o.z])
            la = state.imu_linear_acceleration_state
            a = np.array([la.x, la.y, la.z])
            t = now - t0
            if logf is not None:
                logf.write(",".join(f"{v:.6f}" for v in
                                    [t, *rel, *inc, *g, *a]) + "\n")
            if now - last_draw >= 0.1:
                print(
                    f"\r t={t:6.1f}s  rel=[{deg3(rel)}]°  "
                    f"inc=[{deg3(inc)}]°  差 {norm3(rel - inc):6.2f}°  "
                    f"gyro={math.degrees(np.linalg.norm(g)):6.1f}°/s  "
                    f"imu={hz:4.1f}Hz",
                    end="", flush=True,
                )
                last_draw = now
            time.sleep(0.01)
    finally:
        if logf is not None:
            logf.close()
        if fd is not None and saved is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        device.disconnect()
    print()


def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--simulate", action="store_true",
                      help="无硬件，演示累加旋转向量的路径相关性")
    mode.add_argument("--static", action="store_true",
                      help="静止测量陀螺零偏和姿态漂移率")
    mode.add_argument("--live", action="store_true",
                      help="实时对比锚点法与累加法")
    p.add_argument("--can", default="can_lh",
                   help="示教器 CAN 接口，默认 can_lh")
    p.add_argument("--seconds", type=float, default=60.0,
                   help="--static 的测量时长，默认 60 s")
    p.add_argument("--settle", type=float, default=2.0,
                   help="--static 开始记录前等待融合收敛的秒数，默认 2 s")
    p.add_argument("--log", default="",
                   help="--live 时把数据写入 CSV")
    return p.parse_args()


def main():
    args = parse_args()
    if args.simulate:
        simulate()
        return 0
    if args.static:
        return static_mode(args) or 0
    return live_mode(args) or 0


if __name__ == "__main__":
    raise SystemExit(main())
