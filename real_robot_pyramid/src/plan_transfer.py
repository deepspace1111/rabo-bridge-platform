from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

candidates = [
    (0.00, -0.30, -0.40), (0.00, -0.30, -0.50), (0.10, -0.30, -0.40),
    (0.00, -0.40, -0.40), (0.00, -0.40, -0.50), (0.10, -0.40, -0.45),
    (-0.10, -0.40, -0.45), (0.10, -0.50, -0.45), (0.00, -0.50, -0.45),
    (0.10, -0.35, -0.35), (0.00, -0.35, -0.45), (0.20, -0.35, -0.45),
]

arm = Arm("right")
with arm:
    arm.robot.enable_arm(arm._enum, True)
    seed = arm.joints()
    print("home " + " ".join(f"{v:+.3f}" for v in seed))
    for x, y, z in candidates:
        solved = arm.robot.compute_inverse_kinematics(
            arm._enum, arm._position(x, y, z), arm._euler(0.0, 0.0, 0.0), list(seed))
        if solved is None:
            print(f"({x:+.2f},{y:+.2f},{z:+.2f}) 逆解失败")
            continue
        values = [float(v) for v in solved]
        jump = max(abs(a - b) for a, b in zip(values, seed))
        print(f"({x:+.2f},{y:+.2f},{z:+.2f}) 可 最大关节变化 {jump:.3f}")
