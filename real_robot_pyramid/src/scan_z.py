from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

height = float(sys.argv[1])
arm = Arm("right")
with arm:
    lower, upper = arm.joint_limits()
    seeds = [arm.joints(), [0.0, -0.2, 0.6, -1.0, -1.2, 0.0, 0.0]]

    def ok(x, y):
        for seed in seeds[:1]:
            solved = arm.robot.compute_inverse_kinematics(
                arm._enum, arm._position(x, y, height), arm._euler(0.0, 0.0, 0.0), list(seed))
            if solved is None:
                continue
            values = [float(v) for v in solved]
            if all(lower[i] - 1e-3 <= values[i] <= upper[i] + 1e-3 for i in range(7)):
                seeds.insert(0, values)
                del seeds[3:]
                return True
        return False

    xs = [round(-0.30 + 0.04 * i, 3) for i in range(16)]
    print("z=" + f"{height:+.3f}    " + " ".join(f"{x:+.2f}" for x in xs))
    for y in [round(-0.10 - 0.04 * j, 3) for j in range(14)]:
        row = "".join("#" if ok(x, y) else "." for x in xs)
        print(f"y={y:+.2f}  {row}")
