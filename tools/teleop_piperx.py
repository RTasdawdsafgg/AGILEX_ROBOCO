#!/usr/bin/env python3
"""
UMA 示教器 → Piper X 遥操作（会驱动真机）

流程：
  1. 设置速度百分比（默认 10%，严格限速）
  2. 使能从臂
  3. 软件插值，缓慢把从臂送回零位
  4. 以零位为锚点，把主臂动作同步到从臂
  5. Ctrl-C 退出时只停止发送，**不使能撤销**

安全设计：
  - 速度双保险：set_speed_percent(10) + 软件逐周期限幅（对 js 模式，后者才是真实保证）
  - 主臂数据超时 → 保持当前指令不动
  - 目标超出关节限位 → 夹紧；超出工作空间 → 保持当前指令
  - 启动前必须手动确认（--yes 可跳过）

用法（WSL）：
    python3 teleop_piperx.py --master can0 --slave can1 --dry-run   # 先空跑
    python3 teleop_piperx.py --master can0 --slave can1             # 真机运行
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import subprocess
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

# 官方包：优先用 3rdparty submodule 内的源码；未初始化时回退到 venv 安装。
AGX_PATH = os.path.join(REPO_ROOT, "3rdparty", "pyAgxArm")
UMA_PATH = os.path.join(REPO_ROOT, "3rdparty", "UMA_SDK", "python")

from uma_piperx_map import (  # noqa: E402
    ENC_IDX,
    WS_MAX,
    WS_MIN,
    DEFAULT_ANCHOR_Q,
    Q_HI,
    Q_LO,
    fk,
    handle_position,
    quat_to_rot,
    rot_to_rpy,
    direct_joints,
    solve_ik,
    track_encoders,
    unwrap_step,
    wrist_rotation_anchor,
)

RESET = "\033[H"
CLEAR = "\033[2J\033[H"


def fmt_q(q):
    return " ".join(f"{math.degrees(v):+7.2f}" for v in q)


def flat_err(err):
    """把多行的 err_status 压成单行：只保留为 True 的故障项。"""
    if err is None:
        return ""
    text = str(err)
    bad = []
    for line in text.splitlines():
        line = line.strip()
        if line.endswith("True"):
            bad.append(line.split(":")[0].strip())
    return "|".join(bad) if bad else "none"


def can_stats(iface):
    """读取 CAN 接口统计与控制器状态，用于定位卡死/bus-off。"""
    st = {}
    base = f"/sys/class/net/{iface}/statistics"
    for k in ("rx_packets", "tx_packets", "rx_errors", "tx_errors",
              "rx_dropped", "tx_dropped"):
        try:
            with open(f"{base}/{k}") as f:
                st[k] = int(f.read().strip())
        except (OSError, ValueError):
            st[k] = -1
    st["state"] = "?"
    try:
        with open(f"/sys/class/net/{iface}/operstate") as f:
            st["state"] = f.read().strip().upper()
    except OSError:
        pass
    st["can"] = "?"
    try:
        out = subprocess.run(["ip", "-details", "link", "show", iface],
                             capture_output=True, text=True, timeout=2).stdout
        for token in ("BUS-OFF", "ERROR-PASSIVE", "ERROR-WARNING", "ERROR-ACTIVE"):
            if token in out:
                st["can"] = token
                break
    except Exception:
        pass
    return st


def _join_negative_values(argv):
    """把 `--signs -1,1,-1` 改成 `--signs=-1,1,-1`，否则 argparse 会当成选项。"""
    out = []
    i = 0
    while i < len(argv):
        if argv[i] in ("--signs", "--home-pose") and i + 1 < len(argv) \
                and argv[i + 1].startswith("-"):
            out.append(f"{argv[i]}={argv[i + 1]}")
            i += 2
        else:
            out.append(argv[i])
            i += 1
    return out


def render(s):
    L = []
    tag = {"HOMING": "回零中", "TELEOP": "跟随中", "DRY": "空跑（不发指令）",
           "WAIT": "等待", "HOLD": "保持"}.get(s["phase"], s["phase"])
    L.append(f"┌─ UMA → Piper X 遥操作   状态: {tag} ─────────────────────────┐")
    L.append(f"│ 限速 {s['speed']}%  软件限幅 {s['max_vel']:.2f} rad/s  "
             f"指令频率 {s['rate']:.0f} Hz            │")
    L.append("├─ 从臂 ───────────────────────────────────────────────────────┤")
    L.append(f"│   反馈 J1..J6 {fmt_q(s['actual'])} (deg) │")
    L.append(f"│   指令 J1..J6 {fmt_q(s['cmd'])} (deg) │")
    if s.get("direct"):
        tail = "J4..J6←IMU" if s.get("direct_wrist") else "J4..J6 保持"
        L.append(f"│   直接映射 J1←ΔEnc2 J2←ΔEnc3 J3←ΔEnc4 {tail:<14}│")
    else:
        L.append(f"│   IK 残差 {s['ep'] * 1000:6.2f} mm / {s['er'] * 180 / math.pi:6.2f}°  "
                 f"反馈 {s['slave_hz']:5.1f} Hz                        │")
    L.append(f"│   实际控制频率 {s['ctrl_hz']:5.1f} Hz（目标 {s['rate']:.0f} Hz）"
             + " " * 18 + "│")
    L.append("├─ 主臂 ───────────────────────────────────────────────────────┤")
    if s.get("raw") is not None:
        r = s["raw"]
        n = s.get("counts") or [0, 0, 0]
        L.append(f"│   原始 Enc2 {r[0]:8.2f}°(n={n[0]}) Enc3 {r[1]:7.2f}°(n={n[1]}) "
                 f"Enc4 {r[2]:7.2f}°(n={n[2]}) │")
    L.append(f"│   编码器增量 ΔEnc2 {s['enc'][0]:+8.2f}° ΔEnc3 {s['enc'][1]:+8.2f}° "
             f"ΔEnc4 {s['enc'][2]:+8.2f}° │")
    L.append(f"│   位移 |Δp| {s['dpmag'] * 1000:6.1f} mm   姿态差 {s['drot']:6.1f}°  "
             f"数据 {s['master_hz']:5.1f} Hz                     │")
    flags = []
    if s.get("slave_dead"):
        flags.append("★从臂无反馈→停止发送")
    if not s["in_ws"]:
        flags.append("超工作空间→保持")
    if s["stale"]:
        flags.append("主臂数据超时→保持")
    if not s["ik_ok"]:
        flags.append("IK 未收敛")
    L.append(f"│   {'  '.join(flags) if flags else '正常'}".ljust(63) + "│")
    L.append("├──────────────────────────────────────────────────────────────┤")
    L.append(f"│ 运行 {s['uptime']:6.1f} s      Ctrl-C 停止（不失能）                       │")
    L.append("└──────────────────────────────────────────────────────────────┘")
    return "\n".join(L)


class Slave:
    def __init__(self, channel, firmware, speed):
        if os.path.isdir(AGX_PATH) and AGX_PATH not in sys.path:
            sys.path.insert(0, AGX_PATH)
        from pyAgxArm import create_agx_arm_config, AgxArmFactory, ArmModel

        cfg = create_agx_arm_config(
            robot=ArmModel.PIPER_X,
            firmeware_version=firmware,
            interface="socketcan",
            channel=channel,
            log_level="WARNING",
        )
        self.robot = AgxArmFactory.create_arm(cfg)
        self.robot.connect()
        self.speed = speed

    def wait_joints(self, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            ja = self.robot.get_joint_angles()
            if ja is not None:
                return np.array(ja.msg, dtype=float)
            time.sleep(0.02)
        return None

    def set_speed(self):
        self.robot.set_speed_percent(int(self.speed))

    def enable_wait(self, timeout=8.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                if self.robot.enable():
                    return True
            except Exception:
                pass
            time.sleep(0.05)
        return False

    def disable_wait(self, timeout=5.0):
        """撤销使能并确认全部关节已失能。"""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                self.robot.disable()
                lst = self.robot.get_joints_enable_status_list()
                if lst is not None and not any(lst):
                    return True, list(lst)
            except Exception:
                pass
            time.sleep(0.1)
        try:
            lst = self.robot.get_joints_enable_status_list()
        except Exception:
            lst = None
        return False, list(lst) if lst is not None else None

    def enable_status(self):
        try:
            lst = self.robot.get_joints_enable_status_list()
            return list(lst) if lst is not None else None
        except Exception:
            return None

    def send(self, q):
        self.robot.move_js([float(v) for v in q])

    def actual(self):
        """返回 (关节角数组, 关节反馈频率)。频率取消息自带 hz，不用总帧率。"""
        ja = self.robot.get_joint_angles()
        if ja is None:
            return None, 0.0
        hz = getattr(ja, "hz", 0.0)
        try:
            hz = float(hz)
        except (TypeError, ValueError):
            hz = 0.0
        return np.array(ja.msg, dtype=float), hz

    def motion_done(self):
        st = self.robot.get_arm_status()
        return st is not None and getattr(st.msg, "motion_status", 1) == 0

    def fps(self):
        try:
            v = self.robot.get_fps()
            return float(v)
        except Exception:
            return 0.0


def main():
    ap = argparse.ArgumentParser(description="UMA → Piper X 遥操作（驱动真机）")
    ap.add_argument("--master", default="can0", help="示教器 CAN，默认 can0")
    ap.add_argument("--slave", default="can1", help="从臂 CAN，默认 can1")
    ap.add_argument("--firmware", default="default", help="piper_x 固件 profile")
    ap.add_argument("--speed", type=int, default=10, help="速度百分比，默认 10，上限 100")
    ap.add_argument("--rate", type=float, default=50.0, help="指令频率 Hz，默认 50")
    ap.add_argument("--max-vel", type=float, default=0.5, help="软件限幅 rad/s，默认 0.5")
    ap.add_argument("--ik-iters", type=int, default=12,
                    help="每周期 IK 迭代上限，默认 12（实时性优先）")
    ap.add_argument("--home-vel", type=float, default=0.2, help="回零速度 rad/s，默认 0.2")
    ap.add_argument("--home-tol-deg", type=float, default=0.5, help="回零到位阈值，度")
    ap.add_argument("--home-pose", default=None,
                    help="回零目标关节角（度，6 个逗号分隔）。默认全零；"
                         "全零是折叠奇异位形，跟随时部分方向会受限")
    ap.add_argument("--direct", action="store_true",
                    help="直接映射：J1←Enc2、J2←Enc3、J3←Enc4（J4..J6 保持不动）")
    ap.add_argument("--direct-wrist", action="store_true",
                    help="直接映射时额外用 IMU 姿态驱动 J4..J6")
    ap.add_argument("--signs", default="1,1,1",
                    help="直接映射三个编码器符号，默认 1,1,1")
    ap.add_argument("--wrist-invert", action="store_true",
                    help="IMU 安装方向相反时，反转 J4..J6 的旋转增量")
    ap.add_argument("--log", default=None,
                    help="每个控制周期写 CSV 日志的路径，用于事后分析")
    ap.add_argument("--fixed-mode", action="store_true",
                    help="只设置一次 js 运动模式（默认每帧都设，与 SDK 行为一致）")
    ap.add_argument("--dry-run", action="store_true", help="只计算不发送指令")
    ap.add_argument("--no-home", action="store_true", help="跳过回零，直接跟随")
    ap.add_argument("--yes", action="store_true", help="跳过启动确认")
    ap.add_argument("--disable-on-exit", action="store_true",
                    help="遥操作退出时撤销使能（默认不撤销）")
    ap.add_argument("--disable-only", action="store_true",
                    help="只撤销使能后退出，不连接示教器、不运动")
    args = ap.parse_args(_join_negative_values(sys.argv[1:]))

    if not 0 <= args.speed <= 100:
        print("--speed 必须在 0..100")
        return 1
    try:
        signs = tuple(float(v) for v in args.signs.split(","))
        if len(signs) != 3:
            raise ValueError
    except ValueError:
        print("--signs 需要 3 个逗号分隔的数，如 1,1,1 或 -1,1,-1")
        return 1
    if args.speed > 20:
        print(f"警告：--speed {args.speed}% 超过建议值，继续请自行评估风险。")

    log_f = None
    log_w = None

    # ------------------------------------------------ 连接
    print("连接从臂 ...")
    try:
        slave = Slave(args.slave, args.firmware, args.speed)
    except Exception as exc:
        print(f"从臂连接失败 ({args.slave}): {exc}")
        return 1

    # ------------------------------------------------ 只失能模式
    if args.disable_only:
        before = slave.enable_status()
        print(f"当前使能状态: {before}")
        print("警告：失能后电机失去保持力矩，机械臂可能因重力下沉。")
        if not args.yes:
            try:
                if input("  输入 disable 确认：").strip().lower() != "disable":
                    print("已取消。")
                    slave.robot.disconnect()
                    return 0
            except EOFError:
                print("无交互输入，已取消。加 --yes 可跳过确认。")
                slave.robot.disconnect()
                return 0
        ok, status = slave.disable_wait()
        print(f"失能结果: {'成功' if ok else '未确认'}")
        print(f"关节使能状态: {status}（False/False... 表示已失能）")
        slave.robot.disconnect()
        return 0 if ok else 1

    print("连接示教器 ...")
    if os.path.isdir(UMA_PATH) and UMA_PATH not in sys.path:
        sys.path.insert(0, UMA_PATH)
    try:
        from uma_sdk import UmaBase

        uma = UmaBase.open(args.master)
    except Exception as exc:
        print(f"示教器连接失败 ({args.master}): {exc}")
        slave.robot.disconnect()
        return 1

    try:
        q_now = slave.wait_joints(3.0)
        if q_now is None:
            print(f"从臂无关节反馈，检查 {args.slave} 与从臂连接。")
            return 1

        st = uma.get_uma_state()
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            st = uma.get_uma_state()
            if all(st.mt_sensor_get[i] > 0 for i in ENC_IDX) and st.imu_orientation_get > 0:
                break
            time.sleep(0.02)
        else:
            print(f"示教器无数据，检查 {args.master}。")
            return 1

        # -------------------------------------------- 启动检查清单
        print("\n─── 启动检查 ───")
        print(f"  从臂当前角度: {fmt_q(q_now)} (deg)")
        print(f"  速度上限    : {args.speed}%")
        print(f"  软件限幅    : {args.max_vel:.2f} rad/s（指令频率 {args.rate:.0f} Hz）")
        print(f"  回零速度    : {args.home_vel:.2f} rad/s"
              + ("（跳过回零）" if args.no_home else ""))
        print(f"  模式        : {'空跑，不发指令' if args.dry_run else '真机运行'}")
        print(f"  退出行为    : {'撤销使能' if args.disable_on_exit else '保持使能'}")
        print("  确认工作空间内无人，急停可用。")
        if not args.yes:
            try:
                if input("  输入 go 开始：").strip().lower() != "go":
                    print("已取消。")
                    return 0
            except EOFError:
                print("无交互输入，已取消。加 --yes 可跳过确认。")
                return 0

        # -------------------------------------------- 限速 + 使能
        if not args.dry_run:
            slave.set_speed()
            if args.fixed_mode:
                try:
                    slave.robot.set_auto_set_motion_mode_enabled(False)
                    print("已关闭每帧自动设置模式（--fixed-mode）")
                except Exception as exc:
                    print(f"关闭自动模式失败（继续）：{exc}")
            print("使能中 ...")
            if not slave.enable_wait():
                print("使能失败，退出（未做任何运动）。")
                return 1
            st_en = slave.enable_status()
            print(f"使能状态: {st_en}")
            if st_en is not None and not all(st_en):
                print("警告：并非所有关节都已使能，机械臂可能不响应指令。")
            if args.fixed_mode:
                try:
                    slave.robot.set_motion_mode("js")
                    print("运动模式设为 js（使能后设置）")
                except Exception as exc:
                    print(f"设置运动模式失败：{exc}")
        else:
            print("空跑模式：不配置速度、不使能、不发送。")

        stop = {"flag": False}

        def on_signal(signum, frame):
            stop["flag"] = True

        signal.signal(signal.SIGTERM, on_signal)
        signal.signal(signal.SIGINT, on_signal)

        rate = max(5.0, args.rate)
        dt = 1.0 / rate
        dq_max = args.max_vel * dt
        dq_max_hard = min(dq_max, 0.02)

        # -------------------------------------------- 回零
        q_cmd = q_now.copy()
        phase = "HOMING"
        home_target = np.zeros(6)
        if args.home_pose:
            vals = [float(v) for v in args.home_pose.split(",")]
            if len(vals) != 6:
                print("--home-pose 需要 6 个角度（度）")
                return 1
            home_target = np.radians(vals)
        home_target = np.clip(home_target, Q_LO, Q_HI)
        if not np.any(home_target) and not args.direct:
            print("提示：回零目标是全零折叠位形（J2/J3/J4 平行，接近奇异），"
                  "IK 模式下从该位形起步时部分方向跟随会受限。")

        if not args.no_home:
            print("缓慢回零 ...")
            home = home_target
            t_home_end = time.monotonic() + 120.0
            while not stop["flag"] and time.monotonic() < t_home_end:
                delta = home - q_cmd
                if np.max(np.abs(delta)) < math.radians(args.home_tol_deg):
                    break
                step = args.home_vel * dt
                q_cmd = q_cmd + np.clip(delta, -step, step)
                q_cmd = np.clip(q_cmd, Q_LO, Q_HI)
                if not args.dry_run:
                    slave.send(q_cmd)
                time.sleep(dt)
            else:
                if not stop["flag"]:
                    print("回零超时，保持当前姿态。")
            if stop["flag"]:
                print(f"回零中断，当前指令: {fmt_q(q_cmd)} (deg)")
            else:
                print(f"回零完成，当前指令: {fmt_q(q_cmd)} (deg)")

        if stop["flag"]:
            print("\n收到停止信号，未进入跟随。")
            return 0

        # -------------------------------------------- 锚点
        enc_base = np.array([st.mt_sensor_states[i].angle_deg for i in ENC_IDX])
        o = st.imu_orientation_state
        R_imu_base = quat_to_rot(o.w, o.x, o.y, o.z)
        p_h0 = handle_position(enc_base, enc_base, 1.0)
        enc_prev = enc_base.copy()
        enc_acc = np.zeros(3)
        R_a0, p_a0 = fk(q_cmd)
        q_anchor = q_cmd.copy()
        R36_0 = wrist_rotation_anchor(q_anchor)

        phase = "DRY" if args.dry_run else "TELEOP"
        if not args.dry_run:
            print("进入跟随。Ctrl-C 停止，机械臂将保持使能。")

        # -------------------------------------------- 跟随
        print(CLEAR, end="", flush=True)
        t0 = time.monotonic()
        last_print = 0.0
        cnt_prev = st.mt_sensor_get[ENC_IDX[0]]
        hz_cnt_prev = cnt_prev
        hz_t = time.monotonic()
        master_hz = slave_hz = ctrl_hz = 0.0
        cycle = 0
        ik_iters = args.ik_iters
        last_fresh = time.monotonic()
        hold = False

        # 日志：每个控制周期一行，用于定位跟随异常与从臂卡死
        log_f = log_w = None
        if args.log:
            log_f = open(args.log, "w", newline="", encoding="utf-8")
            log_w = csv.writer(log_f)
            log_w.writerow([
                "t", "enc2", "enc3", "enc4", "n2", "n3", "n4",
                "d2", "d3", "d4", "rej2", "rej3", "rej4",
                "acc2", "acc3", "acc4",
                "q1", "q2", "q3", "q4", "q5", "q6",
                "a1", "a2", "a3", "a4", "a5", "a6",
                "slave_ok", "slave_hz", "sent", "send_err",
                "can_state", "can_ctrl", "rx_pkt", "tx_pkt", "rx_err", "tx_err",
                "arm_status", "err_status", "motion_status", "comm_err",
                "enabled_n",
            ])
            print(f"日志写入 {args.log}")

        slave_dead_since = None
        cs_t = 0.0
        cs = {}
        log_t = 0.0
        send_err = ""
        comm_err = ""
        alarm_shown = False
        bus_dead = False
        enabled_n = -1
        try:
            st_en0 = slave.enable_status()
            enabled_n = sum(1 for v in st_en0 if v) if st_en0 else 0
        except Exception:
            pass

        while not stop["flag"]:
            loop_t = time.monotonic()

            st = uma.get_uma_state()
            raw = np.array([st.mt_sensor_states[i].angle_deg for i in ENC_IDX])
            counts = [st.mt_sensor_get[i] for i in ENC_IDX]
            o = st.imu_orientation_state
            R_imu = quat_to_rot(o.w, o.x, o.y, o.z)

            cnt = st.mt_sensor_get[ENC_IDX[0]]
            if cnt != cnt_prev:
                last_fresh = loop_t
                cnt_prev = cnt

            stale = (loop_t - last_fresh) > 0.3
            if stale:
                hold = True

            # 从臂反馈看门狗：连续 0.5 s 无数据就停止发送
            try:
                slave_ok = bool(slave.robot.is_ok())
            except Exception:
                slave_ok = False
            if slave_ok:
                slave_dead_since = None
            elif slave_dead_since is None:
                slave_dead_since = loop_t
            slave_dead = (slave_dead_since is not None
                          and (loop_t - slave_dead_since) > 0.5)
            if slave_dead:
                hold = True

            try:
                comm_err = str(slave.robot.get_comm_error()) \
                    if slave.robot.has_comm_error() else ""
            except Exception as exc:
                comm_err = f"err:{exc}"

            d_enc, enc_prev, rej = track_encoders(enc_prev, raw)
            enc_acc += d_enc
            p_h = handle_position(enc_base + enc_acc, enc_base, 1.0)
            R_h = R_imu_base.T @ R_imu

            p_t = p_a0 + (p_h - p_h0)
            R_t = R_h @ R_a0
            in_ws = bool(np.all(p_t >= WS_MIN) and np.all(p_t <= WS_MAX))

            if args.direct:
                R_d = R_h.T if args.wrist_invert else R_h
                q_target = direct_joints(np.radians(enc_acc), R36_0 @ R_d,
                                         q_anchor, signs,
                                         use_wrist=args.direct_wrist)
                ep = er = 0.0
                ik_ok = True
                in_ws = True
            else:
                q_target, ep, er, ik_ok = solve_ik(q_cmd, R_t, p_t, max_iter=ik_iters)
            cycle += 1

            sent = False
            if not hold and in_ws:
                q_cmd = q_cmd + np.clip(q_target - q_cmd, -dq_max_hard, dq_max_hard)
                q_cmd = np.clip(q_cmd, Q_LO, Q_HI)
                if not args.dry_run:
                    try:
                        slave.send(q_cmd)
                        sent = True
                        send_err = ""
                    except Exception as exc:
                        send_err = f"{type(exc).__name__}:{exc}"
                        slave_dead_since = slave_dead_since or loop_t

            now = time.monotonic()

            # CAN 链路统计（1 秒一次），用于判断是否 bus-off / 误码
            if now - cs_t > 1.0:
                cs = can_stats(args.slave)
                cs_t = now

            # 日志采样（20 Hz）
            if log_w is not None and now - log_t >= 0.05:
                log_t = now
                act, _hz = slave.actual()
                a = list(act) if act is not None else [float("nan")] * 6
                try:
                    ast = slave.robot.get_arm_status()
                    if ast is not None:
                        arm_st = str(getattr(ast.msg, "arm_status", ""))
                        err_st = flat_err(getattr(ast.msg, "err_status", None))
                        mot_st = str(getattr(ast.msg, "motion_status", ""))
                    else:
                        arm_st = err_st = mot_st = ""
                except Exception:
                    arm_st = err_st = mot_st = "ERR"
                log_w.writerow([
                    f"{now - t0:.3f}",
                    f"{raw[0]:.3f}", f"{raw[1]:.3f}", f"{raw[2]:.3f}",
                    counts[0], counts[1], counts[2],
                    f"{d_enc[0]:.4f}", f"{d_enc[1]:.4f}", f"{d_enc[2]:.4f}",
                    int(rej[0]), int(rej[1]), int(rej[2]),
                    f"{enc_acc[0]:.4f}", f"{enc_acc[1]:.4f}", f"{enc_acc[2]:.4f}",
                    *[f"{v:.5f}" for v in q_cmd],
                    *[f"{v:.5f}" if v == v else "" for v in a],
                    int(slave_ok), f"{slave_hz:.1f}", int(sent), send_err,
                    cs.get("state", ""), cs.get("can", ""),
                    cs.get("rx_packets", -1), cs.get("tx_packets", -1),
                    cs.get("rx_errors", -1), cs.get("tx_errors", -1),
                    arm_st, err_st, mot_st, comm_err, enabled_n,
                ])
                log_f.flush()

            # TX 缓冲区耗尽 = 适配器/USB 链路卡死，继续发只会堆积
            if "No buffer space" in comm_err and not bus_dead:
                bus_dead = True
                hold = True
                print("\n★ CAN 发送缓冲区溢出（ENOBUFS），适配器可能已卡死，停止发送。")
                print(f"   tx_pkt={cs.get('tx_packets', -1)} rx_pkt={cs.get('rx_packets', -1)} "
                      f"can={cs.get('can', '?')}")
                print("   处理：拔插 USB-CAN 适配器，然后重跑 can_identify.py 确认接口恢复。")

            if slave_dead and not alarm_shown:
                alarm_shown = True
                print(f"\n★ 从臂失联，已停止发送指令（约 {loop_t - slave_dead_since:.1f} s 无数据）")
                print(f"   can 状态 : {cs.get('state', '?')} / {cs.get('can', '?')}")
                print(f"   rx={cs.get('rx_packets', -1)} tx={cs.get('tx_packets', -1)} "
                      f"rx_err={cs.get('rx_errors', -1)} tx_err={cs.get('tx_errors', -1)}")
                print(f"   SDK      : is_ok={slave_ok} comm_error={comm_err!r}")
                print("   建议：运行 python3 can_identify.py 看 can1 是否还有报文；"
                      "若 rx 不再增长，说明从臂侧已停发。")
            if now - hz_t > 0.5:
                master_hz = ((cnt - hz_cnt_prev) % 10000) / (now - hz_t)
                hz_cnt_prev = cnt
                ctrl_hz = cycle / (now - hz_t)
                cycle = 0
                hz_t = now

            actual = None
            if now - last_print >= 0.5:
                last_print = now
                actual, slave_hz = slave.actual()
                if actual is None:
                    actual = q_cmd
                    slave_hz = 0.0
                d_rpy = rot_to_rpy(R_h)
                print(RESET + render({
                    "phase": "HOLD" if hold else phase,
                    "speed": args.speed,
                    "max_vel": args.max_vel,
                    "rate": rate,
                    "actual": actual,
                    "cmd": q_cmd,
                    "ep": ep,
                    "er": er,
                    "slave_hz": slave_hz,
                    "ctrl_hz": ctrl_hz,
                    "enc": enc_acc,
                    "raw": raw.copy(),
                    "counts": counts,
                    "dpmag": float(np.linalg.norm(p_h - p_h0)),
                    "drot": float(math.degrees(np.linalg.norm(d_rpy))),
                    "master_hz": master_hz,
                    "in_ws": in_ws,
                    "stale": stale,
                    "ik_ok": ik_ok,
                    "slave_dead": slave_dead,
                    "direct": args.direct,
                    "direct_wrist": args.direct_wrist,
                    "uptime": now - t0,
                }), flush=True)

            sleep = dt - (time.monotonic() - loop_t)
            if sleep > 0:
                time.sleep(sleep)

    finally:
        try:
            if log_f is not None:
                log_f.close()
                print(f"\n日志已保存: {args.log}")
        except Exception:
            pass
        print("\n\n已停止发送指令。")
        if args.disable_on_exit:
            ok, status = slave.disable_wait()
            print(f"失能结果: {'成功' if ok else '未确认'}  关节状态: {status}")
        elif args.dry_run:
            print("空跑模式：未使能、未发送任何指令，机械臂状态未改变。")
        else:
            print("机械臂保持使能并停在最后指令位置。")
            print("释放使能: python3 teleop_piperx.py --disable-only")
        try:
            uma.disconnect()
        except Exception:
            pass
        try:
            slave.robot.disconnect()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
