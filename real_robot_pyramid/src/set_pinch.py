from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm


def main() -> int:
    parser = argparse.ArgumentParser(description="只动灵巧手，不动机械臂")
    parser.add_argument("values", nargs=6, type=int, help="拇指偏摆 拇指俯仰 食指 中指 无名指 小指")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--speed", type=int, default=60)
    parser.add_argument("--effort", type=int, default=70)
    args = parser.parse_args()
    values = [max(0, min(250, v)) for v in args.values]
    arm = Arm(args.arm)
    with arm:
        arm.hand_set("speed", [args.speed] * 6, execute=True)
        arm.hand_set("effort", [args.effort] * 6, execute=True)
        arm.hand_set("position", values, execute=True)
    print("[hand] 目标 " + " ".join(str(v) for v in values))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
