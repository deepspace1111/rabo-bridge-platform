from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm


def try_ik(arm, xy, z, euler, seeds, lower, upper):
    for seed in seeds:
        solved = arm.robot.compute_inverse_kinematics(
            arm._enum, arm._position(xy[0], xy[1], z),
            arm._euler(*[float(v) for v in euler]), list(seed))
        if solved is None:
            continue
        values = [float(v) for v in solved]
        if all(lower[i] - 1e-3 <= values[i] <= upper[i] + 1e-3 for i in range(7)):
            return values
    return None


marks = json.loads((HERE / "logs" / "marks.json").read_text(encoding="utf-8"))
arm = Arm("right")
with arm:
    lower, upper = arm.joint_limits()
    current = arm.joints()
    print(" idx     x       y     最低可达z   (竖直姿态, 桌面约 -0.61)")
    for item in marks:
        x, y = item["position"][0], item["position"][1]
        seeds = [list(current), list(item.get("euler") and [0] * 7)]
        seeds.append([0.0, -0.2, 0.6, -1.0, -1.2, 0.0, 0.0])
        best = None
        z = -0.30
        while z >= -0.62:
            found = try_ik(arm, (x, y), z, [0.0, 0.0, 0.0], seeds, lower, upper)
            if found is not None:
                best = z
                seeds = [found] + seeds
            z -= 0.01
        text = f"{best:+.3f}" if best is not None else "不可达"
        print(f"{item['index']:02d}  {x:+.3f}  {y:+.3f}   {text}")
