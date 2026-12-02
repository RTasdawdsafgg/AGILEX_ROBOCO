#!/usr/bin/env python3
"""Read live joint data from an AgileX (松灵) arm over SocketCAN.

Read-only: it never enables or moves the arm.

Usage (run from the repository root):
    .venv/bin/python tools/read_arm_joints.py --robot piper --can can_la
    .venv/bin/python tools/read_arm_joints.py --robot nero  --can can_la --hz 20 --motor

Firmware profile is auto-detected from the arm (same flow as the official
pyAgxArm demo), so it works across Piper/Nero firmware revisions.
"""

import argparse
import math
import os
import sys
import time

from pyAgxArm import (
    AgxArmFactory,
    ArmModel,
    create_agx_arm_config,
    resolve_firmware_profile,
)

ROBOTS = [
    ArmModel.PIPER,
    ArmModel.PIPER_X,
    ArmModel.PIPER_L,
    ArmModel.PIPER_H,
    ArmModel.NERO,
]


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--robot", default="piper", choices=ROBOTS,
                   help="arm model (default: piper)")
    p.add_argument("--can", default="can_la",
                   help="SocketCAN interface name (default: can_la)")
    p.add_argument("--hz", type=float, default=10.0,
                   help="print rate in Hz (default: 10)")
    p.add_argument("--motor", action="store_true",
                   help="also print velocity / current / torque per joint")
    p.add_argument("--timeout", type=float, default=15.0,
                   help="seconds to wait for the first firmware frame (default: 15)")
    return p.parse_args()


def check_interface(iface: str) -> None:
    path = f"/sys/class/net/{iface}"
    if not os.path.exists(path):
        sys.exit(f"[!] CAN interface '{iface}' does not exist. "
                 f"Plug the USB-CAN adapter and bring it up first "
                 f"(see README: sudo ip link set {iface} up type can bitrate 1000000).")
    flags = open(f"{path}/flags").read().strip()
    if not int(flags, 16) & 0x1:
        sys.exit(f"[!] CAN interface '{iface}' is down. "
                 f"Run: sudo ip link set {iface} up type can bitrate 1000000")


def connect_with_autodetect(robot_model: str, iface: str, timeout: float):
    # 1) Connect with the default profile just to read the firmware string.
    cfg = create_agx_arm_config(robot=robot_model, interface="socketcan", channel=iface)
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()

    deadline = time.monotonic() + timeout
    fw = robot.get_firmware()
    while fw is None:
        if time.monotonic() > deadline:
            robot.disconnect()
            sys.exit(f"[!] No firmware frame on {iface} within {timeout:.0f}s. "
                     "Check wiring, arm power, 1 Mbps bitrate and that no other "
                     "process is using the bus.")
        time.sleep(0.1)
        fw = robot.get_firmware()

    version = fw["software_version"]
    profile = resolve_firmware_profile(robot_model, version)
    robot.disconnect()

    # 2) Reconnect with the matching protocol profile.
    cfg = create_agx_arm_config(
        robot=robot_model,
        firmeware_version=profile,
        interface="socketcan",
        channel=iface,
    )
    robot = AgxArmFactory.create_arm(cfg)
    robot.connect()
    return robot, version, profile


def fmt(values, width=9):
    return " ".join(f"{v:>{width}.4f}" for v in values)


def main():
    args = parse_args()
    check_interface(args.can)

    robot, version, profile = connect_with_autodetect(args.robot, args.can, args.timeout)
    n = robot.joint_nums
    print(f"connected: {args.robot}  firmware={version}  profile={profile}  "
          f"joints={n}  can={args.can}")
    if args.motor:
        print("columns: position(rad) | velocity(rad/s) | current(A) | torque(N.m)")
    print("Ctrl+C to stop.\n")

    names = " ".join(f"{'J'+str(i+1):>9}" for i in range(n))
    period = 1.0 / max(args.hz, 0.5)
    try:
        while True:
            ja = robot.get_joint_angles()
            if ja is None:
                time.sleep(0.01)
                continue

            print(f"[{time.strftime('%H:%M:%S')}] {ja.hz:5.1f} Hz")
            print(f"  {'rad ':>4}: {names}")
            print(f"  {'':>4}  {fmt(ja.msg)}")
            print(f"  {'deg ':>4}: {fmt([math.degrees(v) for v in ja.msg])}")

            if args.motor:
                ms = [robot.get_motor_states(i) for i in range(1, n + 1)]
                if all(m is not None for m in ms):
                    for field, label in (
                        ("velocity", "vel"), ("current", "cur"), ("torque", "trq"),
                    ):
                        vals = [getattr(m.msg, field) for m in ms]
                        print(f"  {label:>4}: {fmt(vals)}")
            print()
            time.sleep(period)
    except KeyboardInterrupt:
        print("\nstopped.")
    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
