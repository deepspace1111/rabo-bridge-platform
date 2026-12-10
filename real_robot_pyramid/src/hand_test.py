from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, append_log, check_hand_values, show_pose

DEFAULT_SPEED = [60, 60, 60, 60, 60, 60]
DEFAULT_EFFORT = [60, 60, 60, 60, 60, 60]


def parse_six(text: str, name: str) -> list[int]:
    values = [item for item in text.replace(" ", "").split(",") if item != ""]
    if len(values) != 6:
        raise ValueError(f"{name} 需要 6 个逗号分隔的整数")
    return list(check_hand_values([int(item) for item in values]))


def snapshot(arm: Arm, label: str) -> None:
    joints, temperatures = arm.arm_state()
    position, euler = arm.pose()
    print(
        f"[{label}] 温度 {max(temperatures):.1f}°C  {show_pose(position, euler)}"
    )
    append_log(
        "g1_hand_probe.jsonl",
        {
            "arm": arm.side,
            "label": label,
            "at": time.time(),
            "max_temperature_c": max(temperatures),
            "joints_rad": joints,
            "position_m": position,
            "euler_rad": euler,
        },
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="G1：O6 手夹持 8cm 方块的参数试验")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--controller-ip", default="192.168.10.21")
    parser.add_argument("--stage", choices=("status", "open", "close", "hold"), default="status")
    parser.add_argument("--position", help="6 个 0..255，直接下发")
    parser.add_argument("--sweep", help="逗号分隔的多个闭合度，逐个下发并停顿")
    parser.add_argument("--speed", default=",".join(str(v) for v in DEFAULT_SPEED))
    parser.add_argument("--effort", default=",".join(str(v) for v in DEFAULT_EFFORT))
    parser.add_argument("--settle", type=float, default=1.5)
    parser.add_argument("--hold", type=float, default=5.0)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    speed = parse_six(args.speed, "speed")
    effort = parse_six(args.effort, "effort")

    try:
        with Arm(args.arm, args.controller_ip) as arm:
            snapshot(arm, "enter")
            if args.stage == "status":
                print("只读检查完成，未下发任何手指指令")
                return 0

            if args.sweep:
                targets = [parse_six(item, "sweep") for item in args.sweep.split(";")]
            elif args.position:
                targets = [parse_six(args.position, "position")]
            elif args.stage == "open":
                targets = [list(arm.hand_config["presets"]["open"])]
            elif args.stage == "close":
                targets = [list(arm.hand_config["presets"]["fist"])]
            else:
                targets = [list(arm.hand_config["presets"]["fist"])]

            arm.hand_set("speed", speed, execute=args.execute)
            arm.hand_set("effort", effort, execute=args.execute)
            for index, target in enumerate(targets, start=1):
                print(f"--- 第 {index}/{len(targets)} 步 闭合度 {target} ---")
                arm.hand_set("position", target, execute=args.execute)
                if args.execute:
                    time.sleep(args.settle)
                    snapshot(arm, f"step{index}")
            if args.execute and args.stage == "hold":
                print(f"保持 {args.hold:.1f} s，观察是否夹住并保持姿态")
                time.sleep(args.hold)
                snapshot(arm, "hold-end")
            if not args.execute:
                print("dry-run：手指未动作（加 --execute 才下发）")
            return 0
    except (RuntimeError, ValueError, KeyError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
