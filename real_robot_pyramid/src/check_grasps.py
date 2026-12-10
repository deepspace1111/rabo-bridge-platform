from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

marks = json.loads((HERE / "logs" / "marks.json").read_text(encoding="utf-8"))
TOP_HOVER, TOP_GRASP = -0.44, -0.555

arm = Arm("right")
with arm:
    lower, upper = arm.joint_limits()
    current = arm.joints()
    for item in marks:
        x, y, _ = item["position"]
        seed = list(current)
        row = [f"{item['index']:02d} ({x:+.3f},{y:+.3f})"]
        for label, euler in (("竖直", [0.0, 0.0, 0.0]), ("带教", item["euler"])):
            for tag, z in (("悬停", TOP_HOVER), ("抓取", TOP_GRASP)):
                try:
                    solved = arm.robot.compute_inverse_kinematics(
                        arm._enum, arm._position(x, y, z),
                        arm._euler(*[float(v) for v in euler]), list(seed))
                except Exception as exc:
                    row.append(f"{label}{tag}=异常")
                    continue
                if solved is None:
                    row.append(f"{label}{tag}=不可达")
                    continue
                values = [float(v) for v in solved]
                over = [i + 1 for i in range(7)
                        if values[i] < lower[i] - 1e-3 or values[i] > upper[i] + 1e-3]
                row.append(f"{label}{tag}=" + ("越限" + str(over) if over else "可"))
                if not over:
                    seed = values
        print("  ".join(row))
