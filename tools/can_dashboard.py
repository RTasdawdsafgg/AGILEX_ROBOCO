#!/usr/bin/env python3
"""Read-only visual dashboard for the left UMA handle + Piper X arm.

Shows the udev-stable CAN mapping, live bus state, handle encoders/IMU/keys,
and arm joint/status feedback. It never enables the motors, sends motion
commands, or claims the CAN buses exclusively.

Run from the repository root:

    uv run python tools/can_dashboard.py
    uv run python tools/can_dashboard.py --handle-can can_lh --arm-can can_la
"""

from __future__ import annotations

import argparse
import glob
import math
import os
import queue
import re
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import can

from piper_common import ARM_IDS, UMA_IDS, open_piper
from show_handle import iface_state, quat_to_euler_deg
from uma_sdk import UmaBase

HERE = os.path.dirname(os.path.abspath(__file__))
RULE_SRC = os.path.join(HERE, "udev", "80-agilex-can.rules")
RULE_INSTALLED = "/etc/udev/rules.d/80-agilex-can.rules"

ROLE_TEXT = {"handle": "左示教", "arm": "左臂", "unknown": "未识别"}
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
# system / CAN discovery (read-only)
# --------------------------------------------------------------------------- #
def _run(cmd, timeout=2.0):
    try:
        return subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout
        ).stdout
    except Exception:
        return ""


def iface_bitrate(iface: str):
    match = re.search(r"bitrate\s+(\d+)", _run(["ip", "-details", "link", "show", iface]))
    return int(match.group(1)) if match else None


def udev_props(iface: str):
    path = f"/sys/class/net/{iface}"
    out = _run(["udevadm", "info", "--query=property", "--path", path])
    props = {}
    for line in out.splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            props[key] = value
    return props


def sniff_ids(iface: str, seconds: float = 0.4):
    """Read frame IDs without sending anything. Returns an empty set on error."""
    ids = set()
    bus = None
    try:
        bus = can.Bus(
            interface="socketcan", channel=iface, receive_own_messages=False
        )
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            msg = bus.recv(timeout=0.05)
            if msg is not None:
                ids.add(msg.arbitration_id)
    except Exception:
        pass
    finally:
        if bus is not None:
            try:
                bus.shutdown()
            except Exception:
                pass
    return ids


def role_from_ids(ids):
    if ids & UMA_IDS:
        return "handle"
    if ids & ARM_IDS:
        return "arm"
    return "unknown"


def discover_buses(seconds: float = 0.4):
    rows = []
    for path in sorted(glob.glob("/sys/class/net/can*")):
        iface = os.path.basename(path)
        state = iface_state(iface)
        props = udev_props(iface)
        ids = sniff_ids(iface, seconds) if state != "MISSING" else set()
        rows.append(
            {
                "iface": iface,
                "state": state,
                "bitrate": iface_bitrate(iface),
                "serial": props.get("ID_SERIAL_SHORT", ""),
                "path": props.get("ID_PATH", ""),
                "ids": ids,
                "role": role_from_ids(ids),
            }
        )
    return rows


def load_expected_mapping():
    """Parse can_lh/can_la -> USB serial from the repository's udev rule."""
    try:
        text = open(RULE_SRC, encoding="utf-8").read()
    except OSError:
        return {}
    text = re.sub(r"\\\s*\n", " ", text)
    mapping = {}
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        serial = re.search(r'ATTRS\{serial\}=="([^"]+)"', line)
        name = re.search(r'NAME="([^"]+)"', line)
        if serial and name:
            mapping[name.group(1)] = serial.group(1)
    return mapping


def rule_status():
    if not os.path.exists(RULE_INSTALLED):
        return "未安装"
    try:
        same = open(RULE_INSTALLED, encoding="utf-8").read() == open(
            RULE_SRC, encoding="utf-8"
        ).read()
    except OSError:
        same = False
    return "已安装" if same else "已安装（内容不同）"


# --------------------------------------------------------------------------- #
# device readers
# --------------------------------------------------------------------------- #
def read_handle(device):
    if device is None:
        return None
    state = device.get_uma_state()
    enc = [
        float(state.mt_sensor_states[i].angle_deg) for i in range(7)
    ]
    o = state.imu_orientation_state
    imu = quat_to_euler_deg(o.w, o.x, o.y, o.z)
    return {
        "e": enc[1:4],
        "all_e": enc,
        "trigger": int(getattr(state.handle_state, "trigger", 0)),
        "key1": int(getattr(state, "key1_get", 0)),
        "key2": int(getattr(state, "key2_get", 0)),
        "key_event": int(getattr(state, "key_event_get", 0)),
        "imu": [float(v) for v in imu],
        "enc_ok": all(state.mt_sensor_get[i] > 0 for i in (1, 2, 3)),
        "imu_ok": state.imu_orientation_get > 0,
    }


def read_arm(robot):
    if robot is None:
        return None
    ja = robot.get_joint_angles()
    q = [math.degrees(float(v)) for v in ja.msg] if ja is not None else []
    status = None
    try:
        st = robot.get_arm_status()
        status = st.msg if st is not None else None
    except Exception:
        pass
    try:
        enables = robot.get_joints_enable_status_list()
    except Exception:
        enables = None
    return {
        "q": q,
        "hz": float(getattr(ja, "hz", 0.0)) if ja is not None else 0.0,
        "arm_status": int(getattr(status, "arm_status", -1)) if status else -1,
        "motion": int(getattr(status, "motion_status", -1)) if status else -1,
        "err": int(getattr(status, "err_code", 0) or 0) if status else 0,
        "motors": enables,
    }


# --------------------------------------------------------------------------- #
# background worker
# --------------------------------------------------------------------------- #
class Worker(threading.Thread):
    def __init__(self, args, out_queue):
        super().__init__(name="can-dashboard", daemon=True)
        self.args = args
        self.out = out_queue
        self.stop_event = threading.Event()
        self.rescan_event = threading.Event()

    def stop(self):
        self.stop_event.set()
        self.rescan_event.set()

    def rescan(self):
        self.rescan_event.set()

    def _emit(self, **kwargs):
        self.out.put(kwargs)

    def _pick(self, rows):
        handle = next((r for r in rows if r["role"] == "handle"), None)
        arm = next((r for r in rows if r["role"] == "arm"), None)
        if handle is None:
            handle = next(
                (r for r in rows if r["iface"] == self.args.handle_can), None
            )
        if arm is None:
            arm = next((r for r in rows if r["iface"] == self.args.arm_can), None)
        if handle is not None and arm is not None and handle["iface"] == arm["iface"]:
            arm = None
        return handle, arm

    def run(self):
        while not self.stop_event.is_set():
            self.rescan_event.clear()
            rows = discover_buses(self.args.sniff_seconds)
            expected = load_expected_mapping()
            handle_row, arm_row = self._pick(rows)
            base = {
                "buses": rows,
                "expected": expected,
                "rule_status": rule_status(),
                "handle_iface": handle_row["iface"] if handle_row else None,
                "arm_iface": arm_row["iface"] if arm_row else None,
            }

            if not rows:
                self._emit(phase="scan", message="未发现 can* 接口", **base)
                time.sleep(1.0)
                continue

            self._emit(phase="connect", message="正在连接（只读）...", **base)
            handle_dev = None
            robot = None
            fw = {}
            errors = []
            if handle_row is not None and not self.args.no_handle:
                try:
                    handle_dev = UmaBase.open(handle_row["iface"])
                except Exception as exc:
                    errors.append(f"示教器 {handle_row['iface']}: {exc}")
            if arm_row is not None and not self.args.no_arm:
                try:
                    robot, fw_raw, profile = open_piper(
                        arm_row["iface"], self.args.robot
                    )
                    fw = dict(fw_raw)
                    fw["profile"] = profile
                except Exception as exc:
                    errors.append(f"机械臂 {arm_row['iface']}: {exc}")

            if errors:
                self._emit(
                    phase="error", message="；".join(errors), fw=fw, **base
                )
                if handle_dev is not None:
                    try:
                        handle_dev.disconnect()
                    except Exception:
                        pass
                if robot is not None:
                    try:
                        robot.disconnect()
                    except Exception:
                        pass
                time.sleep(1.2)
                continue

            self._emit(phase="live", message="只读监视中", fw=fw, **base)

            try:
                period = 1.0 / max(1.0, self.args.hz)
                while (
                    not self.stop_event.is_set()
                    and not self.rescan_event.is_set()
                ):
                    handle = read_handle(handle_dev)
                    arm = read_arm(robot)
                    self._emit(
                        phase="live",
                        message="只读监视中",
                        buses=rows,
                        expected=expected,
                        rule_status=rule_status(),
                        handle_iface=handle_row["iface"] if handle_row else None,
                        arm_iface=arm_row["iface"] if arm_row else None,
                        handle=handle,
                        arm=arm,
                        fw=fw,
                        error="",
                    )
                    time.sleep(period)
            except Exception as exc:
                self._emit(
                    phase="error",
                    message=f"读取失败，准备重连: {exc}",
                    buses=rows,
                    expected=expected,
                    rule_status=rule_status(),
                    handle_iface=handle_row["iface"] if handle_row else None,
                    arm_iface=arm_row["iface"] if arm_row else None,
                    fw=fw,
                )
                time.sleep(0.5)
            finally:
                if handle_dev is not None:
                    try:
                        handle_dev.disconnect()
                    except Exception:
                        pass
                if robot is not None:
                    try:
                        robot.disconnect()
                    except Exception:
                        pass

            if not self.stop_event.is_set():
                time.sleep(0.5)


# --------------------------------------------------------------------------- #
# Tk UI
# --------------------------------------------------------------------------- #
class Dashboard:
    def __init__(self, root, args):
        self.root = root
        self.args = args
        self.q = queue.Queue()
        self.worker = Worker(args, self.q)
        self._bus_sig = None
        self._build()
        self.worker.start()
        self.root.protocol("WM_DELETE_WINDOW", self._close)
        self.root.after(50, self._poll)

    def _build(self):
        self.root.title("AgileX 左臂 · CAN / 示教器监视")
        self.root.geometry("980x620")
        self.root.minsize(860, 560)

        style = ttk.Style(self.root)
        if "clam" in style.theme_names():
            style.theme_use("clam")

        header = tk.Frame(self.root, padx=12, pady=8)
        header.grid(row=0, column=0, sticky="ew")
        self.root.columnconfigure(0, weight=1)
        tk.Label(
            header,
            text="AgileX 左臂遥操作 · 只读监视",
            font=("TkDefaultFont", 15, "bold"),
            anchor="w",
        ).pack(side="left")
        self.link_var = tk.StringVar(value="正在扫描 CAN ...")
        tk.Label(
            header,
            textvariable=self.link_var,
            font=("TkDefaultFont", 10),
            anchor="e",
        ).pack(side="right")

        self.udev_var = tk.StringVar(value="udev: 检查中")
        tk.Label(
            self.root,
            textvariable=self.udev_var,
            anchor="w",
            padx=12,
            fg="#555",
        ).grid(row=1, column=0, sticky="ew")

        bus_frame = ttk.LabelFrame(self.root, text="CAN 总线", padding=6)
        bus_frame.grid(row=2, column=0, sticky="ew", padx=12, pady=(4, 8))
        bus_frame.columnconfigure(0, weight=1)

        columns = ("role", "iface", "state", "bitrate", "serial", "ids")
        self.tree = ttk.Treeview(
            bus_frame, columns=columns, show="headings", height=3
        )
        headings = {
            "role": "角色",
            "iface": "接口",
            "state": "状态",
            "bitrate": "波特率",
            "serial": "USB 序列号",
            "ids": "帧 ID",
        }
        widths = {
            "role": 90,
            "iface": 80,
            "state": 70,
            "bitrate": 90,
            "serial": 250,
            "ids": 260,
        }
        for key in columns:
            self.tree.heading(key, text=headings[key])
            self.tree.column(key, width=widths[key], anchor="w")
        self.tree.grid(row=0, column=0, sticky="ew")
        self.tree.tag_configure("handle", foreground="#0a7a2f")
        self.tree.tag_configure("arm", foreground="#154fa8")
        self.tree.tag_configure("unknown", foreground="#777")

        body = tk.Frame(self.root, padx=12, pady=0)
        body.grid(row=3, column=0, sticky="nsew")
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=1)
        self.root.rowconfigure(3, weight=1)

        self._build_handle(body)
        self._build_arm(body)

        footer = tk.Frame(self.root, padx=12, pady=10)
        footer.grid(row=4, column=0, sticky="ew")
        footer.columnconfigure(0, weight=1)
        self.status_var = tk.StringVar(value="启动中 ...")
        tk.Label(
            footer, textvariable=self.status_var, anchor="w", fg="#444"
        ).grid(row=0, column=0, sticky="ew")
        ttk.Button(footer, text="重新扫描", command=self.worker.rescan).grid(
            row=0, column=1, padx=(8, 0)
        )
        ttk.Button(footer, text="退出", command=self._close).grid(
            row=0, column=2, padx=(8, 0)
        )

    def _build_handle(self, parent):
        frame = ttk.LabelFrame(parent, text="左示教器（只读）", padding=10)
        frame.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        for col in range(3):
            frame.columnconfigure(col, weight=1)

        self.e_vars = [tk.StringVar(value="--") for _ in range(3)]
        for i, var in enumerate(self.e_vars):
            tk.Label(frame, text=f"E{i + 1}", fg="#555").grid(
                row=0, column=i, sticky="w"
            )
            tk.Label(
                frame, textvariable=var, font=("TkFixedFont", 18, "bold")
            ).grid(row=1, column=i, sticky="w", pady=(0, 8))

        tk.Label(frame, text="扳机", fg="#555").grid(
            row=2, column=0, sticky="w"
        )
        self.trigger_var = tk.DoubleVar(value=0.0)
        self.trigger_bar = ttk.Progressbar(
            frame, orient="horizontal", length=220, maximum=100,
            variable=self.trigger_var,
        )
        self.trigger_bar.grid(row=2, column=1, columnspan=2, sticky="ew")
        self.trigger_text = tk.StringVar(value="0%")
        tk.Label(frame, textvariable=self.trigger_text).grid(
            row=3, column=1, columnspan=2, sticky="e"
        )

        self.keys_var = tk.StringVar(value="K1 --   K2 --   last --")
        tk.Label(frame, textvariable=self.keys_var, fg="#555").grid(
            row=4, column=0, columnspan=3, sticky="w", pady=(8, 0)
        )
        self.imu_var = tk.StringVar(value="roll --  pitch --  yaw --")
        tk.Label(frame, textvariable=self.imu_var, fg="#555").grid(
            row=5, column=0, columnspan=3, sticky="w"
        )
        self.handle_state_var = tk.StringVar(value="等待数据 ...")
        self.handle_state_label = tk.Label(
            frame, textvariable=self.handle_state_var, fg="#a15c00"
        )
        self.handle_state_label.grid(
            row=6, column=0, columnspan=3, sticky="w", pady=(8, 0)
        )

    def _build_arm(self, parent):
        frame = ttk.LabelFrame(parent, text="左机械臂（只读）", padding=10)
        frame.grid(row=0, column=1, sticky="nsew", padx=(6, 0))
        for col in range(3):
            frame.columnconfigure(col, weight=1)

        self.j_vars = [tk.StringVar(value="--") for _ in range(6)]
        for i, var in enumerate(self.j_vars):
            row = (i // 3) * 2
            col = i % 3
            tk.Label(frame, text=f"J{i + 1}", fg="#555").grid(
                row=row, column=col, sticky="w"
            )
            tk.Label(
                frame, textvariable=var, font=("TkFixedFont", 15, "bold")
            ).grid(row=row + 1, column=col, sticky="w", pady=(0, 8))

        self.arm_info_var = tk.StringVar(
            value="电机 --   arm --   motion --   err --"
        )
        tk.Label(frame, textvariable=self.arm_info_var, fg="#555").grid(
            row=4, column=0, columnspan=3, sticky="w"
        )
        self.arm_state_var = tk.StringVar(value="等待反馈 ...")
        self.arm_state_label = tk.Label(
            frame, textvariable=self.arm_state_var, fg="#a15c00"
        )
        self.arm_state_label.grid(
            row=5, column=0, columnspan=3, sticky="w", pady=(8, 0)
        )
        self.fw_var = tk.StringVar(value="firmware --")
        tk.Label(frame, textvariable=self.fw_var, fg="#777").grid(
            row=6, column=0, columnspan=3, sticky="w"
        )

    def _poll(self):
        latest = None
        while True:
            try:
                latest = self.q.get_nowait()
            except queue.Empty:
                break
        if latest is not None:
            self._apply(latest)
        self.root.after(50, self._poll)

    def _apply(self, snap):
        buses = snap.get("buses") or []
        expected = snap.get("expected") or {}
        self.udev_var.set(
            "udev 规则: "
            + str(snap.get("rule_status", "?"))
            + (
                "   "
                + "  ".join(f"{k} <- {v[-8:]}" for k, v in expected.items())
                if expected
                else ""
            )
        )

        sig = tuple(
            (
                r["iface"], r["state"], r["role"], r["bitrate"],
                r["serial"], tuple(sorted(r["ids"])),
            )
            for r in buses
        )
        if sig != self._bus_sig:
            self._bus_sig = sig
            for item in self.tree.get_children():
                self.tree.delete(item)
            for r in buses:
                ids = sorted(r["ids"])
                id_text = (
                    "—"
                    if not ids
                    else ", ".join(f"0x{i:03X}" for i in ids[:6])
                    + ("..." if len(ids) > 6 else "")
                )
                bitrate = f"{r['bitrate'] // 1000} kbps" if r["bitrate"] else "—"
                self.tree.insert(
                    "",
                    "end",
                    values=(
                        ROLE_TEXT.get(r["role"], r["role"]),
                        r["iface"],
                        r["state"],
                        bitrate,
                        r["serial"] or "—",
                        id_text,
                    ),
                    tags=(r["role"],),
                )

        handle_iface = snap.get("handle_iface")
        arm_iface = snap.get("arm_iface")
        self.link_var.set(
            f"示教: {handle_iface or '未识别'}    "
            f"机械臂: {arm_iface or '未识别'}"
        )

        handle = snap.get("handle")
        if handle is None:
            self.handle_state_var.set("未连接或等待数据")
            self.handle_state_label.configure(fg="#a15c00")
        else:
            for i, var in enumerate(self.e_vars):
                var.set(f"{handle['e'][i]:+8.2f}°")
            trig = max(0, min(100, handle["trigger"]))
            self.trigger_var.set(trig)
            self.trigger_text.set(f"{trig}%")
            self.keys_var.set(
                f"K1 {handle['key1']}   K2 {handle['key2']}   "
                f"event {handle['key_event']}"
            )
            self.imu_var.set(
                "roll {:+.2f}°  pitch {:+.2f}°  yaw {:+.2f}°".format(
                    *handle["imu"]
                )
            )
            ok = handle["enc_ok"] and handle["imu_ok"]
            self.handle_state_var.set(
                "数据正常" if ok else "数据不完整：检查示教器供电/CAN"
            )
            self.handle_state_label.configure(fg="#0a7a2f" if ok else "#b00020")

        arm = snap.get("arm")
        if arm is None:
            self.arm_state_var.set("未连接或等待反馈")
            self.arm_state_label.configure(fg="#a15c00")
        else:
            for i, var in enumerate(self.j_vars):
                value = arm["q"][i] if i < len(arm["q"]) else float("nan")
                var.set(f"{value:+8.2f}°")
            motors = arm["motors"]
            motor_text = "ON" if motors and all(motors) else "OFF"
            # motion_status is latched/ambiguous on this firmware; show it
            # raw and let arm_status/err_code decide the health colour.
            motion_text = (
                "—" if motor_text == "OFF"
                else ("OK" if arm["motion"] == 0 else str(arm["motion"]))
            )
            self.arm_info_var.set(
                f"电机 {motor_text}   "
                f"arm {ARM_STATUS.get(arm['arm_status'], arm['arm_status'])}   "
                f"motion {motion_text}   "
                f"err 0x{arm['err']:04X}"
            )
            normal = arm["arm_status"] == 0
            self.arm_state_var.set(
                f"反馈 {arm['hz']:.1f} Hz" if normal else "机械臂状态异常"
            )
            self.arm_state_label.configure(fg="#0a7a2f" if normal else "#b00020")
            fw = snap.get("fw") or {}
            self.fw_var.set(
                "firmware "
                + str(fw.get("software_version", "—"))
                + "   profile "
                + str(fw.get("profile", "—"))
            )

        message = snap.get("message", "")
        if snap.get("error"):
            message = snap["error"]
        self.status_var.set(f"{snap.get('phase', '')}: {message}")

    def _close(self):
        self.worker.stop()
        self.root.destroy()


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--handle-can", default="can_lh",
                   help="left handle CAN interface (default can_lh)")
    p.add_argument("--arm-can", default="can_la",
                   help="left arm CAN interface (default can_la)")
    p.add_argument("--robot", default="piper_x", choices=("piper_x", "piper"))
    p.add_argument("--hz", type=float, default=10.0,
                   help="display refresh rate (default 10)")
    p.add_argument("--sniff-seconds", type=float, default=0.4,
                   help="CAN frame-ID sniff duration per bus (default 0.4)")
    p.add_argument("--no-handle", action="store_true",
                   help="scan buses but do not open the handle")
    p.add_argument("--no-arm", action="store_true",
                   help="scan buses but do not open the arm")
    p.add_argument("--smoke-test", action="store_true",
                   help="open the window briefly and exit (no device connect)")
    return p.parse_args()


def main():
    args = parse_args()
    if args.smoke_test:
        args.no_handle = True
        args.no_arm = True
    try:
        root = tk.Tk()
    except Exception as exc:
        print(f"[!] cannot open Tk display: {exc}", file=sys.stderr)
        return 2
    app = Dashboard(root, args)
    if args.smoke_test:
        root.after(1200, app._close)
    root.mainloop()
    if args.smoke_test:
        print("smoke-test: OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
