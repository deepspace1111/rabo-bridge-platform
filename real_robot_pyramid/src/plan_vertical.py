from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, dump_json


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--top", type=float, default=-0.30, help="目标高度（工具坐标系 z）")
    parser.add_argument("--step", type=float, default=0.01, help="每步上升高度")
    parser.add_argument("--output", default=str(HERE / "config" / "safe_lift_v3.json"))
    args = parser.parse_args()

    arm = Arm("right")
    with arm:
        position, euler = arm.pose()
        seed = arm.joints()
        lower, upper = arm.joint_limits()
        print("[v3] 起点 " + " ".join(f"{v:+.3f}" for v in position) + "  z=" + f"{position[2]:+.4f}")
        print("[v3] 欧拉 " + " ".join(f"{v:+.3f}" for v in euler))
        print("[v3] 关节 " + " ".join(f"{v:+.3f}" for v in seed))
        heights = []
        z = position[2]
        while z < args.top:
            z = min(z + args.step, args.top)
            heights.append(z)
        waypoints = []
        previous = seed
        biggest = 0.0
        bad = 0
        for index, target_z in enumerate(heights, start=1):
            solved = arm.robot.compute_inverse_kinematics(
                arm._enum,
                arm._position(position[0], position[1], target_z),
                arm._euler(*euler),
                list(previous),
            )
            if solved is None:
                bad += 1
                print(f"[v3] {index:02d} z={target_z:+.3f} 逆解失败")
                continue
            values = [float(v) for v in solved]
            step = max(abs(a - b) for a, b in zip(values, previous))
            biggest = max(biggest, step)
            over = [
                f"J{i + 1}={values[i]:+.3f}∉[{lower[i]:+.3f},{upper[i]:+.3f}]"
                for i in range(7)
                if values[i] < lower[i] - 1e-3 or values[i] > upper[i] + 1e-3
            ]
            if over:
                print(f"[v3] {index:02d} z={target_z:+.3f} 越限 " + "、".join(over))
            waypoints.append({"position": [position[0], position[1], round(target_z, 5)],
                              "euler": euler, "joints": [round(v, 6) for v in values]})
            previous = values
        print(f"[v3] {len(waypoints)} 点，失败 {bad}，最大单步 {biggest:.3f} rad")
        if not bad and waypoints:
            total = sum(max(abs(a - b) for a, b in zip(one["joints"], two["joints"]))
                        for one, two in zip([{"joints": seed}] + waypoints, waypoints))
            print(f"[v3] 关节行程合计 {total:.2f} rad，按 0.35 rad/s ≈ {total / 0.35:.1f} s")
            dump_json(Path(args.output), {"name": "safe_lift_v3", "arm": "right",
                                          "note": "从当前位姿垂直抬升到桌面上方，欧拉保持不变",
                                          "waypoints": waypoints})
            print(f"[v3] 已写入 {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
