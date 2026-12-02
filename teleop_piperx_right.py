#!/usr/bin/env python3
"""
UMA 示教器 → Piper X 遥操作（会驱动真机）

流程：
  1. 设置速度百分比（默认 10%，严格限速）
  2. 使能从臂
  3. 软件插值，缓慢把从臂送回零位
  4. 以零位为锚点，把主臂动作同步到从臂
     --direct 时 J1..J3 跟随编码器；再加 --direct-wrist 让 J4..J6 跟随 IMU 姿态
  5. Ctrl-C 退出时只停止发送，**不使能撤销**

安全设计：
  - 速度双保险：set_speed_percent(10) + 软件逐周期限幅（对 js 模式，后者才是真实保证）
  - 主臂数据超时 → 保持当前指令不动
  - 目标超出关节限位 → 夹紧；超出工作空间 → 保持当前指令
  - 启动前必须手动确认（--yes 可跳过）

运行环境：Ubuntu 24.04 + 原生 SocketCAN（不再使用 WSL / usbipd）

启动前检查（原生 CAN 环境）：
  - 接口没 UP、波特率不是 1 Mbit/s → 直接拒绝启动，并打印修复命令
  - can_lh/can_la 由 udev 规则按 USB 序列号固定，插拔顺序不影响；
    脚本监听报文 ID 判定主臂/从臂，接反时自动对调（--no-autodetect 可关闭）

用法（Ubuntu 24.04 原生）：
    source .venv/bin/activate                                       # 系统 Python 受 PEP 668 管理
    python3 teleop_piperx.py --master can_lh --slave can_la --dry-run   # 先空跑
    python3 teleop_piperx.py --master can_lh --slave can_la             # 真机运行

  接口每次开机/拔插后都要重新配置（未做系统级持久化时）：
    sudo ip link set can_lh down && sudo ip link set can_lh type can bitrate 1000000 && sudo ip link set can_lh up

  SDK 默认按项目相对位置定位（<根>/SDK），也可用环境变量覆盖：
    PIAGXARM_PATH=... UMA_SDK_PY_PATH=... python3 teleop_piperx.py ...
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

CAN_BITRATE = 1_000_000


def _reexec_in_venv():
    """Ubuntu 24.04 的系统 Python 受 PEP 668 保护，numpy / python-can 通常只在项目 .venv 里。

    当前解释器缺少运行依赖、而项目内 .venv 有时，自动用 .venv 重新执行，
    省得忘记 activate 就直接跑。TELEOP_NO_REEXEC=1 可禁用。
    """
    if os.environ.get("TELEOP_NO_REEXEC") == "1":
        return
    import importlib.util
    if all(importlib.util.find_spec(mod) is not None for mod in ("numpy", "can")):
        return
    venv_py = os.path.join(HERE, ".venv", "bin", "python")
    if not os.access(venv_py, os.X_OK):
        return
    try:
        if os.path.samefile(venv_py, sys.executable):
            return
    except OSError:
        pass
    print(f"当前解释器 {sys.executable} 缺少 numpy / python-can，改用 {venv_py} 重新执行 ...")
    sys.stdout.flush()
    os.environ["TELEOP_NO_REEXEC"] = "1"
    os.execv(venv_py, [venv_py, os.path.abspath(__file__), *sys.argv[1:]])


_reexec_in_venv()

try:
    import numpy as np
except ModuleNotFoundError as _exc:
    print(f"缺少依赖：{_exc.name}")
    print(f"本机 Python 受 PEP 668 管理，请用项目虚拟环境：")
    print(f"  {sys.executable} -m venv {os.path.join(HERE, '.venv')}")
    print(f"  {os.path.join(HERE, '.venv', 'bin', 'pip')} install numpy python-can")
    sys.exit(1)

# Ubuntu 24.04 原生路径。项目位于 <根>/Test/UMA_mapping，SDK 在 <根>/SDK 下；
# 旧版的 "/mnt/d/Project/..." 是 WSL 的 Windows 盘符挂载，原生系统上不存在。
SDK_ROOT_GUESSES = (
    os.path.normpath(os.path.join(HERE, "..", "..", "SDK")),
    os.path.normpath(os.path.join(HERE, "..", "SDK")),
    os.path.expanduser("~/桌面/AgilexRobotics/SDK"),
    os.path.expanduser("~/AgilexRobotics/SDK"),
)

AGX_PATH = None
UMA_PATH = None


def _resolve_sdk(rel, env_var, marker):
    """按环境变量 → 项目相对位置 → 常见目录的顺序定位 SDK。"""
    cands = []
    env = os.environ.get(env_var)
    if env:
        cands.append(os.path.expanduser(env))
    cands.extend(os.path.join(root, rel) for root in SDK_ROOT_GUESSES)
    for path in cands:
        if os.path.exists(os.path.join(path, marker)):
            return path
    print(f"找不到 SDK 目录：{rel}（标记 {marker}）")
    print("已尝试：")
    for path in cands:
        print(f"  {path}")
    print(f"请设置环境变量 {env_var}=<SDK 路径> 后重试，例如：")
    print(f"  {env_var}='/path/to/SDK/{rel}' python3 {os.path.basename(__file__)} ...")
    return None


def _ensure_sdk_paths():
    """连接前解析 SDK 路径；放在 main() 里调用，--help 不依赖 SDK。"""
    global AGX_PATH, UMA_PATH
    if AGX_PATH is None:
        AGX_PATH = _resolve_sdk("pyAgxArm", "PIAGXARM_PATH", "pyAgxArm/__init__.py")
    if UMA_PATH is None:
        UMA_PATH = _resolve_sdk("UMA_SDK/python", "UMA_SDK_PY_PATH", "uma_sdk.py")
    return AGX_PATH is not None and UMA_PATH is not None
from uma_piperx_map import (  # noqa: E402
    ENC_IDX,
    WS_MAX,
    WS_MIN,
    DEFAULT_ANCHOR_Q,
    Q_HI,
    Q_LO,
    fk,
    fk_frame,
    handle_position,
    mount_conjugate,
    quat_to_rot,
    rot_to_rpy,
    direct_joints,
    solve_ik,
    track_encoders,
    unwrap_step,
    wrist_decompose,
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


def can_ifaces():
    """列出内核当前的 can* 接口。"""
    try:
        return sorted((n for n in os.listdir("/sys/class/net") if n.startswith("can")),
                      key=lambda s: (len(s), s))
    except OSError:
        return []


def can_bitrate(iface):
    """读取 SocketCAN 接口的仲裁波特率；未配置返回 0，读不到返回 None。

    新版内核（如 6.x/7.x）不再暴露 /sys/class/net/<if>/can_bittiming/，
    所以优先用 ip -j -details，失败再退回 sysfs。
    """
    try:
        out = subprocess.run(["ip", "-j", "-details", "link", "show", iface],
                             capture_output=True, text=True, timeout=2).stdout
        data = json.loads(out)
        bt = (data[0].get("linkinfo") or {}).get("info_data", {}).get("bittiming") or {}
        if bt.get("bitrate") is not None:
            return int(bt["bitrate"])
    except Exception:
        pass
    try:
        with open(f"/sys/class/net/{iface}/can_bittiming/bitrate") as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


def can_link_state(iface):
    try:
        with open(f"/sys/class/net/{iface}/operstate") as f:
            return f.read().strip().upper()
    except OSError:
        return "?"


def can_fix_hint(iface, bitrate=CAN_BITRATE):
    return (f"sudo ip link set dev {iface} down && "
            f"sudo ip link set dev {iface} type can bitrate {bitrate} && "
            f"sudo ip link set dev {iface} up")


# 示教器与 Piper X 的特征报文 ID，用于判定 can_lh/can_la 各自接的是谁
UMA_IDS = (frozenset({0x188, 0x20A, 0x21A, 0x23A, 0x288, 0x488})
           | frozenset(range(0x110, 0x117)) | frozenset(range(0x200, 0x207)))
PIPER_IDS = frozenset({0x2A5, 0x2A6, 0x2A7})
ROLE_LABEL = {
    "uma": "主臂 示教器(UMA)",
    "piper": "从臂 Piper X",
    "both": "冲突：示教器与机械臂报文出现在同一总线",
    "unknown": "无已知报文",
}


def probe_role(iface, seconds):
    """监听报文 ID 判定角色：'uma' / 'piper' / 'both' / 'unknown' / 'error: ...'。"""
    try:
        import can
    except ImportError:
        return "error: 缺少 python-can"
    try:
        bus = can.Bus(channel=iface, interface="socketcan")
    except Exception as exc:
        return f"error: {exc}"
    hits = {"uma": 0, "piper": 0}
    end = time.monotonic() + seconds
    try:
        while time.monotonic() < end:
            msg = bus.recv(timeout=0.05)
            if msg is None or msg.is_error_frame:
                continue
            if msg.arbitration_id in UMA_IDS:
                hits["uma"] += 1
            elif msg.arbitration_id in PIPER_IDS:
                hits["piper"] += 1
    except Exception as exc:
        return f"error: {exc}"
    finally:
        try:
            bus.shutdown()
        except Exception:
            pass
    if hits["uma"] and hits["piper"]:
        return "both"
    if hits["uma"]:
        return "uma"
    if hits["piper"]:
        return "piper"
    return "unknown"


def can_preflight(args):
    """原生 SocketCAN 启动检查：接口存在 / 已 UP / 波特率正确，并核对主从角色。

    返回 True 表示可以继续；必要时就地对调 args.master / args.slave。
    """
    ifaces = can_ifaces()
    print("\n─── CAN 环境 ───")
    if not ifaces:
        print("  没有找到 can* 接口。检查：")
        print("    1. USB-CAN 适配器是否插好：lsusb | grep -i 1d50")
        print("    2. 驱动是否加载：sudo modprobe gs_usb")
        print("    3. 换 USB 口/线后再看内核日志：sudo dmesg | tail -20")
        return False

    ok = True
    for iface in (args.master, args.slave):
        if iface not in ifaces:
            print(f"  {iface}: 不存在（当前接口 {', '.join(ifaces)}）")
            ok = False
            continue
        state = can_link_state(iface)
        bitrate = can_bitrate(iface)
        need = state not in ("UP", "UNKNOWN") or bitrate != args.bitrate
        br_txt = "?" if bitrate is None else str(bitrate)
        print(f"  {iface}: {state:<7} {br_txt:>8} bps" + ("   ← 未配置" if need else ""))
        if need:
            ok = False
            print(f"        修复：{can_fix_hint(iface, args.bitrate)}")
    if not ok:
        print("  CAN 接口未就绪，已停止（未使能、未发送任何指令）。")
        return False

    if args.no_autodetect:
        return True

    print(f"  核对接口角色（监听 {args.probe:.1f} s，只收不发）...")
    role_m = probe_role(args.master, args.probe)
    role_s = probe_role(args.slave, args.probe)
    for iface, role in ((args.master, role_m), (args.slave, role_s)):
        print(f"  {iface}: {ROLE_LABEL.get(role, role)}")
    if "both" in (role_m, role_s):
        print("  → 同一条总线上同时出现示教器和机械臂报文，接线/终端电阻异常，已停止。")
        print("     先用 python3 can_identify.py 确认两条总线没有被短接。")
        return False
    if role_m == "piper" and role_s == "uma":
        print(f"  → 两个适配器接反，按实际角色对调：主臂 {args.slave} / 从臂 {args.master}")
        args.master, args.slave = args.slave, args.master
    elif role_m == "uma" and role_s == "piper":
        pass
    elif role_m.startswith("error") or role_s.startswith("error"):
        print("  → 监听失败（接口权限/状态异常），继续使用给定接口，请自行确认。")
    else:
        print("  → 角色未确认（设备可能未上电或未发数据），继续使用给定接口。")
        print("     可用 python3 can_identify.py 核对后再启动。")
    return True


def _join_negative_values(argv):
    """把 `--signs -1,1,-1` 改成 `--signs=-1,1,-1`，否则 argparse 会当成选项。"""
    out = []
    i = 0
    while i < len(argv):
        if argv[i] in ("--signs", "--home-pose", "--wrist-signs") and i + 1 < len(argv) \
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
        if s.get("direct_wrist"):
            ir = s["wrist_rpy"] if s.get("wrist_rpy") is not None else (0.0, 0.0, 0.0)
            wm = "局部" if s.get("wrist_local") else "绝对"
            L.append(f"│   IMU ΔR {wm} roll {ir[0]:+7.2f}° pitch {ir[1]:+7.2f}° "
                     f"yaw {ir[2]:+7.2f}° │")
    else:
        L.append(f"│   IK 残差 {s['ep'] * 1000:6.2f} mm / {s['er'] * 180 / math.pi:6.2f}°  "
                 f"反馈 {s['slave_hz']:5.1f} Hz                        │")
    L.append(f"│   实际控制频率 {s['ctrl_hz']:5.1f} Hz（目标 {s['rate']:.0f} Hz）"
             + " " * 18 + "│")
    if s.get("gripper"):
        ga = s.get("grip_act")
        gtxt = f"{ga * 1000:5.1f} mm" if ga is not None else "  ?  mm"
        L.append(f"│   夹爪 扳机 {s['trigger']:3d}% → 目标 {s['grip_cmd'] * 1000:5.1f} mm  "
                 f"实际 {gtxt}  力 {s['grip_force']:4.2f} N │")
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
    if s.get("imu_stale"):
        flags.append("★IMU 数据超时→腕部保持")
    if s.get("wrist_limited"):
        flags.append("腕部顶到限位→朝向跟不上")
    if s.get("gripper") and s.get("handle_stale"):
        flags.append("扳机数据超时→夹爪保持")
    if not s["ik_ok"]:
        flags.append("IK 未收敛")
    L.append(f"│   {'  '.join(flags) if flags else '正常'}".ljust(63) + "│")
    L.append("├──────────────────────────────────────────────────────────────┤")
    L.append(f"│ 运行 {s['uptime']:6.1f} s      Ctrl-C 停止（不失能）                       │")
    L.append("└──────────────────────────────────────────────────────────────┘")
    return "\n".join(L)


class Slave:
    def __init__(self, channel, firmware, speed):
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
        self.effector = None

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

    def init_gripper(self):
        """初始化 AGX 夹爪驱动；必须在 connect() 之后调用一次。"""
        self.effector = self.robot.init_effector(
            self.robot.OPTIONS.EFFECTOR.AGX_GRIPPER)
        return self.effector is not None

    def move_gripper(self, width, force):
        self.effector.move_gripper_m(value=float(width), force=float(force))

    def gripper_state(self):
        """返回 (宽度 m, 力 N, 驱动使能)；无反馈时返回 None。"""
        if self.effector is None:
            return None
        gs = self.effector.get_gripper_status()
        if gs is None:
            return None
        try:
            return (float(gs.msg.value), float(gs.msg.force),
                    bool(gs.msg.foc_status.driver_enable_status))
        except Exception:
            return None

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
    ap.add_argument("--master", default="can_lh",
                    help="示教器 CAN，默认 can_lh（由 udev 按 USB 序列号固定）")
    ap.add_argument("--slave", default="can_la",
                    help="从臂 CAN，默认 can_la（由 udev 按 USB 序列号固定）")
    ap.add_argument("--firmware", default="default", help="piper_x 固件 profile")
    ap.add_argument("--bitrate", type=int, default=CAN_BITRATE,
                    help="CAN 波特率，默认 1000000")
    ap.add_argument("--probe", type=float, default=0.6,
                    help="核对接口角色的监听时长 s，默认 0.6")
    ap.add_argument("--no-autodetect", action="store_true",
                    help="不按报文核对角色，严格使用 --master/--slave")
    ap.add_argument("--skip-can-check", action="store_true",
                    help="跳过 CAN 接口状态与角色检查（接口已确认可用时）")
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
                    help="直接映射时额外用 IMU 驱动 J4..J6（默认绝对朝向，补偿 J1..J3）")
    ap.add_argument("--wrist-local", action="store_true",
                    help="J4..J6 只在 J3 坐标系内叠加 IMU，不补偿 J1..J3（默认会补偿）")
    ap.add_argument("--wrist-mount", default="90,0,90",
                    help="IMU 安装旋转 R,P,Y（度），把手柄轴对齐到工具轴；"
                         "本机实测为 90,0,90（IMU pitch→J4、yaw→J5、roll→J6 的循环置换）")
    ap.add_argument("--wrist-signs", default="1,1,1",
                    help="J4,J5,J6 逐轴取反标定，取 1 或 -1，默认 1,1,1")
    ap.add_argument("--gripper", action="store_true",
                    help="启用夹爪：示教器扳机比例控制开合（松开全开、按下闭合）")
    ap.add_argument("--gripper-max", type=float, default=0.1,
                    help="扳机松开时的开口宽度 m，默认 0.1")
    ap.add_argument("--gripper-min", type=float, default=0.0,
                    help="扳机按到底时的开口宽度 m，默认 0")
    ap.add_argument("--gripper-force", type=float, default=1.0,
                    help="夹持力 N，默认 1.0（范围 0..3）")
    ap.add_argument("--gripper-speed", type=float, default=0.5,
                    help="夹爪软件限速 m/s，默认 0.5")
    ap.add_argument("--gripper-invert", action="store_true",
                    help="反转扳机方向（按下=张开）")
    ap.add_argument("--signs", default="-1,-1,1",
                    help="直接映射三个编码器符号，默认 -1,-1,1（已实测标定）")
    ap.add_argument("--wrist-invert", action="store_true",
                    help="J4..J6 整体反向（三个方向一起反，用于 IMU 安装朝向相反时）")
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
    try:
        wrist_mount = tuple(float(v) for v in args.wrist_mount.split(","))
        if len(wrist_mount) != 3:
            raise ValueError
    except ValueError:
        print("--wrist-mount 需要 3 个逗号分隔的角度（度），如 0,0,180")
        return 1
    try:
        wrist_signs = tuple(float(v) for v in args.wrist_signs.split(","))
        if len(wrist_signs) != 3 or not all(v in (-1.0, 1.0) for v in wrist_signs):
            raise ValueError
    except ValueError:
        print("--wrist-signs 需要 3 个 1 或 -1，如 1,-1,1")
        return 1
    if args.wrist_local and not args.direct_wrist:
        print("--wrist-local 只在 --direct-wrist 下有效。")
        return 1
    if args.direct_wrist and not args.direct:
        print("--direct-wrist 只在 --direct 直接映射下有效。")
        return 1
    if args.gripper:
        if not 0.0 <= args.gripper_min <= args.gripper_max <= 0.1:
            print("夹爪宽度需要 0 <= --gripper-min <= --gripper-max <= 0.1 (m)")
            return 1
        if not 0.0 <= args.gripper_force <= 3.0:
            print("--gripper-force 需要在 0..3 (N)")
            return 1
        if args.gripper_speed <= 0.0:
            print("--gripper-speed 需要大于 0")
            return 1

    if args.speed > 20:
        print(f"警告：--speed {args.speed}% 超过建议值，继续请自行评估风险。")

    if not _ensure_sdk_paths():
        return 1
    if not args.skip_can_check and not can_preflight(args):
        return 1

    log_f = None
    log_w = None

    # ------------------------------------------------ 连接
    print("连接从臂 ...")
    try:
        slave = Slave(args.slave, args.firmware, args.speed)
    except Exception as exc:
        print(f"从臂连接失败 ({args.slave}): {exc}")
        return 1

    if args.gripper and not args.disable_only:
        try:
            slave.init_gripper()
            print("夹爪驱动已初始化")
        except Exception as exc:
            print(f"夹爪初始化失败，本次不驱动夹爪：{exc}")
            args.gripper = False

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
        print(f"  CAN 接口    : 主臂 {args.master}  从臂 {args.slave}  {args.bitrate} bps")
        if args.gripper:
            print(f"  夹爪        : 扳机比例控制，{args.gripper_max * 1000:.0f} → "
                  f"{args.gripper_min * 1000:.0f} mm，力 {args.gripper_force:.1f} N"
                  "（松开全开、按到底闭合）")
        if args.direct_wrist:
            wm = ("工具系局部（不补偿 J1..J3）" if args.wrist_local
                  else "绝对朝向（补偿 J1..J3）")
            print(f"  腕部 J4..J6 : IMU 驱动（{wm}，安装旋转 RPY={args.wrist_mount}°，"
                  f"符号 {args.wrist_signs}"
                  f"{'，整体反向' if args.wrist_invert else ''}）")
            if args.no_home and float(np.max(np.abs(q_now[3:]))) > math.radians(10):
                print(f"  警告        : 未回零，腕部锚点 J4..J6 = {fmt_q(q_now[3:])} (deg)；"
                      "IMU→关节的对应会随起始姿态变化，标定默认按零位锚点。")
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

        # -------------------------------------------- 夹爪初值
        grip_cmd = None
        grip_sent = None
        grip_send_t = 0.0
        grip_err = ""
        trigger = 0
        handle_stale = False
        if args.gripper:
            gs0 = slave.gripper_state()
            g0 = gs0[0] if gs0 is not None else args.gripper_min
            grip_cmd = float(np.clip(g0, args.gripper_min, args.gripper_max))
            print(f"夹爪当前开口 {grip_cmd * 1000:.1f} mm")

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
                "enabled_n", "imu_r", "imu_p", "imu_y",
                "trigger", "grip_cmd", "grip_err",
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
        imu_cnt_prev = st.imu_orientation_get
        imu_fresh_t = time.monotonic()
        handle_cnt_prev = st.handle_status_get
        handle_fresh_t = time.monotonic()

        while not stop["flag"]:
            loop_t = time.monotonic()

            st = uma.get_uma_state()
            raw = np.array([st.mt_sensor_states[i].angle_deg for i in ENC_IDX])
            counts = [st.mt_sensor_get[i] for i in ENC_IDX]
            o = st.imu_orientation_state
            R_imu = quat_to_rot(o.w, o.x, o.y, o.z)
            imu_cnt = st.imu_orientation_get
            if imu_cnt != imu_cnt_prev:
                imu_cnt_prev = imu_cnt
                imu_fresh_t = loop_t
            # IMU 看门狗：计数器停摆或四元数退化成 0 时，腕部保持不动
            imu_stale = ((loop_t - imu_fresh_t) > 0.5
                         or math.sqrt(o.w * o.w + o.x * o.x
                                      + o.y * o.y + o.z * o.z) < 0.5)
            if st.handle_status_get != handle_cnt_prev:
                handle_cnt_prev = st.handle_status_get
                handle_fresh_t = loop_t
            handle_stale = (loop_t - handle_fresh_t) > 0.5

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
            d_rpy = rot_to_rpy(R_h)
            # 腕部增量：手柄体坐标下的相对旋转（右乘）
            R_w = R_h
            if args.wrist_invert:
                R_w = R_w.T  # 整体反向：J4..J6 三个方向一起反
            R_w = mount_conjugate(R_w, wrist_mount)
            w_rpy = rot_to_rpy(R_w)

            p_t = p_a0 + (p_h - p_h0)
            R_t = R_h @ R_a0
            in_ws = bool(np.all(p_t >= WS_MIN) and np.all(p_t <= WS_MAX))

            wrist_limited = False
            if args.direct:
                if args.direct_wrist and not args.wrist_local:
                    # 绝对朝向：R06 = R_a0·R_w。腕部要按限幅后的 J1..J3 反解，
                    # 所以这里只算 J1..J3，腕部留到下发段再算
                    q_target = direct_joints(np.radians(enc_acc), None, q_anchor,
                                             signs, use_wrist=False)
                else:
                    q_target = direct_joints(np.radians(enc_acc), R36_0 @ R_w,
                                             q_anchor, signs,
                                             use_wrist=args.direct_wrist,
                                             wrist_signs=wrist_signs)
                if args.direct_wrist and imu_stale:
                    q_target[3:] = q_cmd[3:]  # IMU 不可用：腕部保持当前指令
                if args.direct_wrist and (args.wrist_local or imu_stale):
                    wrist_limited = bool(
                        np.any(np.isclose(q_target[3:], Q_LO[3:], atol=1e-4))
                        or np.any(np.isclose(q_target[3:], Q_HI[3:], atol=1e-4)))
                ep = er = 0.0
                ik_ok = True
                in_ws = True
            else:
                q_target, ep, er, ik_ok = solve_ik(q_cmd, R_t, p_t, max_iter=ik_iters)
            cycle += 1

            sent = False
            if not hold and in_ws:
                if (args.direct and args.direct_wrist and not args.wrist_local
                        and not imu_stale):
                    # 先推进 J1..J3，再按推进后的实际姿态反解腕部，
                    # 这样即使大臂被限速拖住，末端朝向仍然对得上手柄
                    q_cmd[:3] = np.clip(
                        q_cmd[:3] + np.clip(q_target[:3] - q_cmd[:3],
                                            -dq_max_hard, dq_max_hard),
                        Q_LO[:3], Q_HI[:3])
                    R03, _ = fk_frame(q_cmd[:3], 3)
                    q_w = np.array(wrist_decompose(R03.T @ (R_a0 @ R_w)))
                    q_w = np.clip(q_w * np.array(wrist_signs), Q_LO[3:], Q_HI[3:])
                    q_target = np.concatenate([q_cmd[:3], q_w])
                    wrist_limited = bool(
                        np.any(np.isclose(q_w, Q_LO[3:], atol=1e-4))
                        or np.any(np.isclose(q_w, Q_HI[3:], atol=1e-4)))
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

            # 夹爪：扳机比例控制。宽度 = min + span·(1 - 扳机%)（--gripper-invert 反过来）
            if args.gripper:
                trigger = int(st.handle_state.trigger)
                trigger = 0 if trigger < 0 else (100 if trigger > 100 else trigger)
                ratio = trigger / 100.0
                span = args.gripper_max - args.gripper_min
                g_target = args.gripper_min + span * (
                    ratio if args.gripper_invert else 1.0 - ratio)
                step = args.gripper_speed * dt
                grip_cmd += float(np.clip(g_target - grip_cmd, -step, step))
                if (not args.dry_run and not slave_dead and not handle_stale
                        and now - grip_send_t >= 0.05):
                    if grip_sent is None or abs(grip_cmd - grip_sent) >= 0.002:
                        try:
                            slave.move_gripper(grip_cmd, args.gripper_force)
                            grip_sent = grip_cmd
                            grip_send_t = now
                            grip_err = ""
                        except Exception as exc:
                            grip_err = f"{type(exc).__name__}:{exc}"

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
                    f"{math.degrees(w_rpy[0]):.2f}", f"{math.degrees(w_rpy[1]):.2f}",
                    f"{math.degrees(w_rpy[2]):.2f}",
                    trigger if args.gripper else "",
                    f"{grip_cmd:.4f}" if args.gripper else "",
                    grip_err,
                ])
                log_f.flush()

            # TX 缓冲区耗尽 = 适配器/USB 链路卡死，继续发只会堆积
            if "No buffer space" in comm_err and not bus_dead:
                bus_dead = True
                hold = True
                print("\n★ CAN 发送缓冲区溢出（ENOBUFS），适配器可能已卡死，停止发送。")
                print(f"   tx_pkt={cs.get('tx_packets', -1)} rx_pkt={cs.get('rx_packets', -1)} "
                      f"can={cs.get('can', '?')}")
                print("   处理：拔插 USB-CAN 适配器（必要时 sudo modprobe -r gs_usb && sudo modprobe gs_usb），")
                print("         接口名可能变化，重跑 python3 can_identify.py 确认后再启动。")

            if slave_dead and not alarm_shown:
                alarm_shown = True
                print(f"\n★ 从臂失联，已停止发送指令（约 {loop_t - slave_dead_since:.1f} s 无数据）")
                print(f"   can 状态 : {cs.get('state', '?')} / {cs.get('can', '?')}")
                print(f"   rx={cs.get('rx_packets', -1)} tx={cs.get('tx_packets', -1)} "
                      f"rx_err={cs.get('rx_errors', -1)} tx_err={cs.get('tx_errors', -1)}")
                print(f"   SDK      : is_ok={slave_ok} comm_error={comm_err!r}")
                print("   建议：运行 python3 can_identify.py 看 can_la 是否还有报文；"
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
                grip_act = None
                grip_force = 0.0
                if args.gripper:
                    gs = slave.gripper_state()
                    if gs is not None:
                        grip_act, grip_force, _grip_en = gs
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
                    "wrist_local": args.wrist_local,
                    "imu": np.degrees(d_rpy),
                    "wrist_rpy": np.degrees(w_rpy),
                    "imu_stale": imu_stale,
                    "wrist_limited": wrist_limited,
                    "gripper": args.gripper,
                    "trigger": trigger,
                    "grip_cmd": grip_cmd if grip_cmd is not None else 0.0,
                    "grip_act": grip_act,
                    "grip_force": grip_force,
                    "handle_stale": handle_stale,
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
