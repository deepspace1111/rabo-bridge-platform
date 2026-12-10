from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, show_pose


def frange(start: float, stop: float, step: float) -> list[float]:
    values: list[float] = []
    value = start
    step = abs(step)
    while value <= stop + 1e-9:
        values.append(round(value, 6))
        value += step
    return values


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="G2：在给定位姿网格上批量求逆解，验证可达性")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--controller-ip", default="192.168.10.21")
    parser.add_argument("--x", default="-0.30,0.30")
    parser.add_argument("--y", default="-0.45,0.00")
    parser.add_argument("--z", default="-0.62,-0.30")
    parser.add_argument("--step", type=float, default=0.10)
    parser.add_argument("--euler", default="0,0,0")
    args = parser.parse_args(argv)

    x_range = [float(item) for item in args.x.split(",")]
    y_range = [float(item) for item in args.y.split(",")]
    z_range = [float(item) for item in args.z.split(",")]
    euler = [float(item) for item in args.euler.split(",")]

    try:
        with Arm(args.arm, args.controller_ip) as arm:
            lower, upper = arm.joint_limits()
            for z in frange(z_range[0], z_range[1], args.step):
                total = 0
                ok = 0
                span: list[str] = []
                for x in frange(x_range[0], x_range[1], args.step):
                    row = ""
                    for y in frange(y_range[0], y_range[1], args.step):
                        total += 1
                        try:
                            solution = arm.ik([x, y, z], euler)
                            feasible = all(
                                lower[i] <= solution[i] <= upper[i] for i in range(7)
                            )
                        except RuntimeError:
                            feasible = False
                        if feasible:
                            ok += 1
                            row += "#"
                        else:
                            row += "."
                    span.append(f"x={x:+.2f} {row}")
                print(f"z={z:+.3f}  可达 {ok}/{total}")
                for line in span:
                    print("   " + line)
                print("   y 轴：" + " ".join(f"{y:+.2f}" for y in frange(y_range[0], y_range[1], args.step)))
            print("说明：# 表示 IK 有解且 7 关节均在限位内，. 表示不可达")
            print("当前位姿：" + show_pose(*arm.pose()))
        return 0
    except (RuntimeError, ValueError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
