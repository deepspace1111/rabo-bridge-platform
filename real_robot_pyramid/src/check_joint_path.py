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
    start = arm.joints()
    for x, y, z in candidates:
        solved = arm.robot.compute_inverse_kinematics(
            arm._enum, arm._position(x, y, z), arm._euler(0.0, 0.0, 0.0), list(start))
        if solved is None:
            print(f"({x:+.2f},{y:+.2f},{z:+.2f}) 逆解失败")
            continue
        values = [float(v) for v in solved]
        lowest = 9.9
        lowest_at = 0
        for step in range(1, 41):
            ratio = step / 40
            frame = [a + (b - a) * ratio for a, b in zip(start, values)]
            result = arm.robot.compute_forward_kinematics(arm._enum, frame)
            if result is None:
                continue
            position, _ = result
            if position.z < lowest:
                lowest = position.z
                lowest_at = ratio
        print(f"({x:+.2f},{y:+.2f},{z:+.2f}) 路径最低点 z={lowest:+.3f}（进度 {lowest_at:.2f}）")
