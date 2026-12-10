from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, dump_json, load_json


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--path", default=str(HERE / "config" / "safe_lift_v2.json"))
    parser.add_argument("--output", default=str(HERE / "config" / "safe_lift_v2_ik.json"))
    parser.add_argument("--max-step", type=float, default=0.12, help="相邻路点关节增量上限")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    data = load_json(Path(args.path))
    waypoints = data["waypoints"]
    arm = Arm("right")
    with arm:
        seed = arm.joints()
        lower, upper = arm.joint_limits()
        print("[ik] 起点关节 " + " ".join(f"{v:+.3f}" for v in seed))
        solutions = []
        previous = seed
        failures = 0
        biggest = 0.0
        for index, waypoint in enumerate(waypoints, start=1):
            position = arm._position(*[float(v) for v in waypoint["position"]])
            euler = arm._euler(*[float(v) for v in waypoint["euler"]])
            solved = arm.robot.compute_inverse_kinematics(arm._enum, position, euler, list(previous))
            if solved is None:
                failures += 1
                print(f"[ik] {index:03d} 逆解失败 {waypoint['position']}")
                continue
            values = [float(v) for v in solved]
            step = max(abs(a - b) for a, b in zip(values, previous))
            biggest = max(biggest, step)
            over = [
                f"J{i + 1}={values[i]:+.3f}∉[{lower[i]:+.3f},{upper[i]:+.3f}]"
                for i in range(7)
                if values[i] < lower[i] or values[i] > upper[i]
            ]
            if step > args.max_step or over:
                print(
                    f"[ik] {index:03d} 步长 {step:.3f} " + ("越限 " + "、".join(over) if over else "")
                )
            solutions.append({"t": waypoint["t"], "joints": [round(v, 6) for v in values]})
            previous = values
        print(f"[ik] 共 {len(waypoints)} 点，失败 {failures}，最大步长 {biggest:.3f} rad")
        if failures == 0 and solutions:
            total = sum(
                max(abs(a - b) for a, b in zip(one["joints"], two["joints"]))
                for one, two in zip(solutions, solutions[1:])
            )
            print(f"[ik] 关节空间总行程 {total:.2f} rad（每点均位移和）")
            paths = {"name": "safe_lift_v2_ik", "arm": "right", "waypoints": solutions}
            dump_json(Path(args.output), paths)
            print(f"[ik] 已写入 {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
