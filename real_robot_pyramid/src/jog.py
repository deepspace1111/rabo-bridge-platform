from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, show_pose


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="相对当前位姿的小步笛卡尔 jog")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--controller-ip", default="192.168.10.21")
    parser.add_argument("--dx", type=float, default=0.0)
    parser.add_argument("--dy", type=float, default=0.0)
    parser.add_argument("--dz", type=float, default=0.0)
    parser.add_argument("--droll", type=float, default=0.0)
    parser.add_argument("--dpitch", type=float, default=0.0)
    parser.add_argument("--dyaw", type=float, default=0.0)
    parser.add_argument("--speed", type=float, default=0.02)
    parser.add_argument("--accel", type=float, default=0.02)
    parser.add_argument("--max-step", type=float, default=0.02)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    delta = [args.dx, args.dy, args.dz]
    step = max(abs(value) for value in delta)
    if args.max_step > 0 and step > args.max_step:
        print(
            f"拒绝：单次位移 {step * 100:.1f} cm 超过 --max-step "
            f"{args.max_step * 100:.1f} cm",
            file=sys.stderr,
        )
        return 1

    try:
        with Arm(args.arm, args.controller_ip) as arm:
            position, euler = arm.pose()
            target_position = [a + b for a, b in zip(position, delta)]
            target_euler = [
                euler[0] + args.droll,
                euler[1] + args.dpitch,
                euler[2] + args.dyaw,
            ]
            print(f"当前 {show_pose(position, euler)}")
            arm.move_pose(
                target_position,
                target_euler,
                speed=args.speed,
                accel=args.accel,
                linear=True,
                execute=args.execute,
            )
            if args.execute:
                position, euler = arm.pose()
                print(f"到位 {show_pose(position, euler)}")
            return 0
    except (RuntimeError, ValueError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
