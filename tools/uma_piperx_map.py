#!/usr/bin/env python3
"""
UMA 示教器 (3 编码器 + IMU) -> Piper X 六轴关节角 映射测试

映射链路与 UMA_Control 一致：
  1. Encoder2/3/4 经三连杆 DH 链 (handle_seg0..3) 得到手柄末端位置
  2. IMU 相对四元数直接作为手柄末端姿态
  3. 组合成完整 6-DoF 手柄位姿
  4. 以启动瞬间为锚点，计算目标法兰位姿
     p_target = p_a0 + (p_h - p_h0)
     R_target = R_h · R_a0
  5. 阻尼最小二乘 IK 求 piper_x 六轴关节角 (MDH 与 pyAgxArm 一致)

仅读取主臂，不连接、不控制从臂。输出固定行数原地刷新，不刷屏。

用法（WSL）：
    python3 uma_piperx_map.py                # 交互显示，Ctrl-C 退出
    python3 uma_piperx_map.py --once         # 打印一次快照后退出
    python3 uma_piperx_map.py --selftest     # 离线验证 IK，不访问 CAN
    python3 uma_piperx_map.py --reverse      # 反转 J2/J3 编码器方向
"""

from __future__ import annotations

import argparse
import math
import os
import select
import sys
import time

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_REPO_ROOT = os.path.dirname(_HERE)
# 优先使用仓库内 submodule；若未初始化则回退到 venv 里 editable 安装的包。
SDK_PATH = os.path.join(_REPO_ROOT, "3rdparty", "UMA_SDK", "python")

# ---------------------------------------------------------------- piper_x 模型
# 与 pyAgxArm/api/constants.py 的 ROBOT_MDH_PRESET["piper_x"] 一致 (d, a, alpha, theta_offset)
PIPER_X_MDH = (
    (0.123, 0.0, 0.0, math.pi),
    (0.0, 0.0, math.pi / 2, 0.13578661580515886),
    (0.0, 0.28503, 0.0, 2.8380798966679794),
    (0.0, 0.27364, 0.0, 0.08063421144213803),
    (0.0, 0.07466, -math.pi / 2, math.pi / 2),
    (0.03526, 0.0, math.pi / 2, 0.0),
)

# pyAgxArm/api/constants.py ROBOT_JOINT_LIMIT_PRESET_RAD["piper_x"]
JOINT_LIMITS = (
    (-2.617994, 2.617994),
    (0.0, 3.141593),
    (-2.967060, 0.0),
    (-1.553344, 1.553344),
    (-1.553344, 1.553344),
    (-2.967060, 2.967060),
)

# UMA_Control/uma_bringup/uma_bringup/bridge_launch.py 默认手柄几何 (x, y, z, roll, pitch, yaw)
HANDLE_SEG = (
    (0.0, 0.0, 0.0534, 0.0, 0.0, 0.0),
    (0.0, 0.0, 0.0, 1.5707963, 0.0, 3.1415926),
    (0.220, 0.0, 0.0, 0.0, 0.0, -1.5707963),
    (-0.04804, -0.19115, 0.05487, 1.5707963, 0.0, 0.0),
)

# 编码器索引：uma_sdk 的 mt_sensor_states[1..3] = Encoder2/3/4
ENC_IDX = (1, 2, 3)

# 默认锚点姿态（rad）。全零位时 J2/J3/J4 三轴平行接近奇异，小幅平移也难解，
# 因此默认从一个"预备位"起步。真实系统在使能瞬间取从臂实时反馈作锚点，
# 可用 --home 传入实际起始角度覆盖。
DEFAULT_ANCHOR_Q = (0.0, 0.8, -0.8, 0.0, 0.5, 0.0)


# ------------------------------------------------------------------ 旋转工具
def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_rot(roll, pitch, yaw):
    """与 UMA_Control ToTransform 一致：Rz(yaw)·Ry(pitch)·Rx(roll)"""
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def rot_to_rpy(R):
    pitch = math.asin(max(-1.0, min(1.0, -R[2, 0])))
    roll = math.atan2(R[2, 1], R[2, 2])
    yaw = math.atan2(R[1, 0], R[0, 0])
    return roll, pitch, yaw


def quat_to_rot(w, x, y, z):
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
    """旋转矩阵 -> 旋转向量"""
    cos_t = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    theta = math.acos(cos_t)
    if theta < 1e-8:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * 0.5
    if abs(theta - math.pi) < 1e-4:
        # 接近 180°，用轴角形式退化处理
        A = (R + np.eye(3)) / 2.0
        axis = np.sqrt(np.maximum(np.diag(A), 0.0))
        return axis * theta
    k = theta / (2.0 * math.sin(theta))
    return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) * k


def transform(xyz, rpy):
    T = np.eye(4)
    T[:3, :3] = rpy_to_rot(*rpy)
    T[:3, 3] = xyz
    return T


# ------------------------------------------------------------------- 正运动学
def fk(q):
    """piper_x 法兰位姿 (R, p)，MDH 约定 ^{i-1}T_i = Rx(alpha)·Tx(a)·Rz(theta)·Tz(d)"""
    T = np.eye(4)
    for i, (d, a, alpha, off) in enumerate(PIPER_X_MDH):
        theta = q[i] + off
        ca, sa = math.cos(alpha), math.sin(alpha)
        ct, st = math.cos(theta), math.sin(theta)
        link = np.array([
            [ct, -st, 0.0, a],
            [st * ca, ct * ca, -sa, -d * sa],
            [st * sa, ct * sa, ca, d * ca],
            [0.0, 0.0, 0.0, 1.0],
        ])
        T = T @ link
    return T[:3, :3].copy(), T[:3, 3].copy()


def handle_position(enc_deg, base_deg, reverse_k):
    """三连杆手柄 DH 链 -> 手柄末端位置（UMA_Control UmaRosMessenger::UpdateAndPublishPose）

    C++ 里 angle_list 已是弧度，此处输入为度，先换算再进 DH。
    """
    a = [math.radians(float(enc_deg[i]) - float(base_deg[i])) for i in range(3)]
    angle0 = -a[0]
    angle1 = reverse_k * a[1]
    angle2 = -reverse_k * a[2]

    s0, s1, s2, s3 = HANDLE_SEG
    T = transform((s0[0], s0[1], s0[2]), (s0[3], s0[4], angle0 + s0[5]))
    T = T @ transform((s1[0], s1[1], s1[2]), (s1[3], s1[4] - angle1, s1[5]))
    T = T @ transform((s2[0], s2[1], s2[2]), (s2[3], s2[4], angle2 + s2[5]))
    T = T @ transform((s3[0], s3[1], s3[2] * reverse_k), (s3[3], s3[4], s3[5]))
    return T[:3, 3].copy()


# --------------------------------------------------------------------- IK
def pose_error(R, p, R_t, p_t, rot_weight=0.5):
    dp = p_t - p
    dw = so3_log(R_t @ R.T)
    return np.concatenate([dp, rot_weight * dw])


Q_LO = np.array([l for l, _ in JOINT_LIMITS])
Q_HI = np.array([h for _, h in JOINT_LIMITS])


def solve_ik(q0, R_t, p_t, tol_pos=1e-4, tol_rot=1e-3, max_iter=80, damping=0.05):
    """Levenberg-Marquardt 风格自适应阻尼 IK。

    返回 (q, 位置残差, 姿态残差, 是否收敛)。q0 作为初值，保证关节角连续。
    """
    q = np.clip(np.array(q0, dtype=float), Q_LO, Q_HI)
    eps = 1e-5
    lam = damping
    R, p = fk(q)
    err = pose_error(R, p, R_t, p_t)
    cost = float(err @ err)

    for _ in range(max_iter):
        if np.linalg.norm(err[:3]) < tol_pos and np.linalg.norm(err[3:]) < tol_rot:
            return q, float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:])), True

        # 数值雅可比（6x6）
        J = np.zeros((6, 6))
        for i in range(6):
            dq = q.copy()
            dq[i] += eps
            R2, p2 = fk(dq)
            J[:3, i] = (p2 - p) / eps
            J[3:, i] = so3_log(R2 @ np.asarray(R).T) / eps

        # 在限位上且方向朝外的关节锁住，避免死推
        at_lo = (q <= Q_LO + 1e-9) & (err @ J < 0)
        at_hi = (q >= Q_HI - 1e-9) & (err @ J > 0)
        free = ~(at_lo | at_hi)
        Jf = J[:, free]
        if not free.any():
            break

        dq_f = Jf.T @ np.linalg.solve(Jf @ Jf.T + lam * lam * np.eye(6), err)
        n = float(np.linalg.norm(dq_f))
        if n > 0.3:
            dq_f *= 0.3 / n
        dq = np.zeros(6)
        dq[free] = dq_f

        q_new = np.clip(q + dq, Q_LO, Q_HI)
        R_new, p_new = fk(q_new)
        err_new = pose_error(R_new, p_new, R_t, p_t)
        cost_new = float(err_new @ err_new)

        if cost_new < cost:
            q, R, p, err, cost = q_new, R_new, p_new, err_new, cost_new
            lam = max(0.01, lam * 0.7)
        else:
            lam = min(1.0, lam * 2.5)
            if lam >= 1.0 and cost_new >= cost:
                break

    return q, float(np.linalg.norm(err[:3])), float(np.linalg.norm(err[3:])), False


# ------------------------------------------------------------------- 自检
def selftest(seed=0):
    """两种场景，都对应真实用法：
    1) 局部跟踪：以上一帧解为初值，目标只做小幅变化
    2) 锚点跟随：从 home 出发，目标 = home 位姿叠加手柄量级的小位移
    """
    rng = np.random.default_rng(seed)
    trials = 300

    # 场景 1：局部跟踪
    worst_p1 = worst_r1 = 0.0
    fail1 = 0
    for _ in range(trials):
        q_true = rng.uniform(Q_LO + 0.2, Q_HI - 0.2)
        R_t, p_t = fk(q_true)
        q_seed = np.clip(q_true + rng.normal(0, 0.15, 6), Q_LO, Q_HI)
        q_sol, ep, er, ok = solve_ik(q_seed, R_t, p_t)
        fail1 += 0 if ok else 1
        worst_p1 = max(worst_p1, ep)
        worst_r1 = max(worst_r1, er)

    # 场景 2：从默认锚点出发，小位移跟随（手柄 1:1 映射的实际量级）
    worst_p2 = worst_r2 = 0.0
    fail2 = 0
    q_anchor = np.array(DEFAULT_ANCHOR_Q)
    R_a0, p_a0 = fk(q_anchor)
    for _ in range(trials):
        dp = rng.uniform(-0.06, 0.06, 3)
        dr = rng.uniform(-0.25, 0.25, 3)
        R_t = rpy_to_rot(*dr) @ R_a0
        p_t = p_a0 + dp
        q_sol, ep, er, ok = solve_ik(q_anchor.copy(), R_t, p_t)
        fail2 += 0 if ok else 1
        worst_p2 = max(worst_p2, ep)
        worst_r2 = max(worst_r2, er)

    # 对照：从全零折叠位起步（J2/J3/J4 平行，接近奇异），仅作参考
    worst_p3 = 0.0
    fail3 = 0
    R_z0, p_z0 = fk(np.zeros(6))
    for _ in range(trials):
        dp = rng.uniform(-0.06, 0.06, 3)
        dr = rng.uniform(-0.25, 0.25, 3)
        q_sol, ep, er, ok = solve_ik(np.zeros(6), rpy_to_rot(*dr) @ R_z0, p_z0 + dp)
        fail3 += 0 if ok else 1
        worst_p3 = max(worst_p3, ep)

    print(f"场景1 局部跟踪    : 未收敛 {fail1}/{trials}  最大位置残差 "
          f"{worst_p1 * 1000:.4f} mm  最大姿态残差 {worst_r1 * 180 / math.pi:.4f} deg")
    print(f"场景2 锚点跟随    : 未收敛 {fail2}/{trials}  最大位置残差 "
          f"{worst_p2 * 1000:.4f} mm  最大姿态残差 {worst_r2 * 180 / math.pi:.4f} deg")
    print(f"参考 全零折叠位起步: 未收敛 {fail3}/{trials}  最大位置残差 "
          f"{worst_p3 * 1000:.2f} mm  （奇异位形，仅说明为何不建议作锚点）")

    # 手柄运动学尺度检查：每 1° 应产生毫米级位移，而非厘米级或微米级
    base = np.array([0.0, 0.0, 0.0])
    p0 = handle_position(base, base, 1.0)
    scale_ok = True
    for i in range(3):
        d = base.copy()
        d[i] += 1.0
        mm = float(np.linalg.norm(handle_position(d, base, 1.0) - p0) * 1000)
        flag = "OK" if 0.5 <= mm <= 20.0 else "异常"
        if not (0.5 <= mm <= 20.0):
            scale_ok = False
        print(f"手柄运动学 Enc{i + 2} 1° -> {mm:5.2f} mm  {flag}")
    return fail1 == 0 and fail2 == 0 and scale_ok


# ------------------------------------------------------------------- 显示
RESET = "\033[H"
CLEAR = "\033[2J\033[H"


def fmt_deg(v):
    return f"{v * 180.0 / math.pi:+8.2f}"


def render(snapshot):
    s = snapshot
    L = []
    L.append("┌─ UMA 3+3 → Piper X 关节角映射测试 ───────────────────────────┐")
    L.append("│ 主臂输入                                                     │")
    L.append(f"│   Enc2/J1 源 {s['enc'][0]:+9.3f}°   Enc3 {s['enc'][1]:+9.3f}°   "
             f"Enc4 {s['enc'][2]:+9.3f}°        │")
    L.append(f"│   IMU 四元数 w={s['quat'][0]:+.4f} x={s['quat'][1]:+.4f} "
             f"y={s['quat'][2]:+.4f} z={s['quat'][3]:+.4f} │")
    L.append("│ 手柄末端位姿 (相对启动锚点)                                  │")
    L.append(f"│   Δ位置  x={s['dp'][0]:+.4f}  y={s['dp'][1]:+.4f}  z={s['dp'][2]:+.4f} m"
             f"                     │")
    L.append(f"│   姿态增量 roll={s['drpy'][0]:+7.2f}° pitch={s['drpy'][1]:+7.2f}° "
             f"yaw={s['drpy'][2]:+7.2f}°  │")
    L.append("├─ Piper X 关节目标 ───────────────────────────────────────────┤")
    for i in range(6):
        q = s["q"][i]
        lo, hi = JOINT_LIMITS[i]
        frac = (q - lo) / (hi - lo) if hi > lo else 0.0
        near = "●限位" if min(frac, 1 - frac) < 0.08 else "     "
        L.append(f"│   J{i + 1}  {fmt_deg(q)}°  ({q:+7.4f} rad)  {near} "
                 f"范围[{lo * 57.2958:+7.1f}, {hi * 57.2958:+7.1f}]°   │")
    L.append("├─ IK 状态 ────────────────────────────────────────────────────┤")
    status = "收敛" if s["ok"] else "未收敛"
    L.append(f"│   位置残差 {s['ep'] * 1000:7.3f} mm    姿态残差 "
             f"{s['er'] * 180 / math.pi:7.3f}°    {status}          │")
    L.append(f"│   主臂数据 {s['hz']:5.1f} Hz   运行 {s['uptime']:6.1f} s"
             f"    Ctrl-C 退出   R 重设锚点 │")
    L.append("└──────────────────────────────────────────────────────────────┘")
    return "\n".join(L)


# ------------------------------------------------------------------- 主程序
def main():
    ap = argparse.ArgumentParser(description="UMA 3+3 -> Piper X 关节角映射测试")
    ap.add_argument("channel", nargs="?", default="can_lh", help="CAN 接口，默认 can_lh")
    ap.add_argument("--reverse", action="store_true", help="反转 J2/J3 编码器方向（UMA_Control 右路默认值）")
    ap.add_argument("--rate", type=float, default=2.0, help="显示刷新率 Hz，默认 2")
    ap.add_argument("--home", type=str, default=None,
                    help="锚点关节角，度，逗号分隔 6 个；默认 0,45.8,-45.8,0,28.6,0")
    ap.add_argument("--once", action="store_true", help="打印一次快照后退出")
    ap.add_argument("--selftest", action="store_true", help="离线验证 IK，不访问 CAN")
    args = ap.parse_args()

    if args.selftest:
        sys.exit(0 if selftest() else 1)

    if os.path.isdir(SDK_PATH) and SDK_PATH not in sys.path:
        sys.path.insert(0, SDK_PATH)
    from uma_sdk import UmaBase

    reverse_k = -1.0 if args.reverse else 1.0

    device = UmaBase.open(args.channel)
    t_start = time.monotonic()
    try:
        # 预热：等待三个编码器和 IMU 都有数据
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            st = device.get_uma_state()
            ready = all(st.mt_sensor_get[i] > 0 for i in ENC_IDX) and st.imu_orientation_get > 0
            if ready:
                break
            time.sleep(0.02)
        else:
            print(f"主臂无数据：请检查 {args.channel} 与示教器连接。")
            return

        # 锚点：编码器基准 + IMU 基准
        enc_base = np.array([st.mt_sensor_states[i].angle_deg for i in ENC_IDX])
        o = st.imu_orientation_state
        R_imu_base = quat_to_rot(o.w, o.x, o.y, o.z)
        p_h0 = handle_position(enc_base, enc_base, reverse_k)

        # 从臂锚点位姿
        if args.home:
            vals = [float(v) for v in args.home.split(",")]
            if len(vals) != 6:
                print("--home 需要 6 个角度（度）")
                return
            q = np.array([math.radians(v) for v in vals])
        else:
            q = np.array(DEFAULT_ANCHOR_Q, dtype=float)
        q = np.clip(q, Q_LO, Q_HI)
        R_a0, p_a0 = fk(q)

        hz_display = 0.0
        if args.once:
            # 先测一次接收频率，否则单次快照里的 Hz 还没机会统计
            c0 = st.mt_sensor_get[ENC_IDX[0]]
            t0 = time.monotonic()
            time.sleep(0.6)
            hz_display = ((device.get_uma_state().mt_sensor_get[ENC_IDX[0]] - c0) % 10000) / (
                time.monotonic() - t0
            )
        else:
            print(CLEAR, end="", flush=True)

        period = 1.0 / max(0.2, args.rate)
        last_print = 0.0
        last_count = st.mt_sensor_get[ENC_IDX[0]]
        last_time = time.monotonic()
        reanchor = False
        stdin_tty = sys.stdin is not None and sys.stdin.isatty()

        while True:
            # R 键重设锚点：把当前手柄姿态与当前关节解作为新起点
            if stdin_tty and not args.once:
                r, _, _ = select.select([sys.stdin], [], [], 0)
                if r:
                    if sys.stdin.readline().strip().lower().startswith("r"):
                        reanchor = True

            st = device.get_uma_state()
            enc = np.array([st.mt_sensor_states[i].angle_deg for i in ENC_IDX])
            o = st.imu_orientation_state
            R_imu = quat_to_rot(o.w, o.x, o.y, o.z)

            if reanchor:
                reanchor = False
                enc_base = enc.copy()
                R_imu_base = R_imu.copy()
                p_h0 = handle_position(enc_base, enc_base, reverse_k)
                R_a0, p_a0 = fk(q)

            p_h = handle_position(enc, enc_base, reverse_k)
            R_h = R_imu_base.T @ R_imu

            p_t = p_a0 + (p_h - p_h0)
            R_t = R_h @ R_a0

            q, ep, er, ok = solve_ik(q, R_t, p_t)

            now = time.monotonic()
            cnt = st.mt_sensor_get[ENC_IDX[0]]
            dt = now - last_time
            if dt > 0.2:
                hz_display = ((cnt - last_count) % 10000) / dt
                last_count, last_time = cnt, now

            if args.once or now - last_print >= period:
                last_print = now
                snapshot = {
                    "enc": enc,
                    "quat": (o.w, o.x, o.y, o.z),
                    "dp": p_h - p_h0,
                    "drpy": rot_to_rpy(R_h),
                    "q": q,
                    "ep": ep,
                    "er": er,
                    "ok": ok,
                    "hz": hz_display,
                    "uptime": now - t_start,
                }
                text = render(snapshot)
                print(RESET + text, flush=True)
                if args.once:
                    break
            time.sleep(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        print("\n已断开。")


if __name__ == "__main__":
    main()
