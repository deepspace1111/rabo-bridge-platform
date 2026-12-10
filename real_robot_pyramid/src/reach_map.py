from __future__ import annotations

import json
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

Z_GRASP = -0.555
arm = Arm("right")
with arm:
    lower, upper = arm.joint_limits()
    seeds = [arm.joints(), [0.0, -0.2, 0.6, -1.0, -1.2, 0.0, 0.0]]

    def ok(x, y):
        for seed in seeds[:1]:
            solved = arm.robot.compute_inverse_kinematics(
                arm._enum, arm._position(x, y, Z_GRASP),
                arm._euler(0.0, 0.0, 0.0), list(seed))
            if solved is None:
                continue
            values = [float(v) for v in solved]
            if all(lower[i] - 1e-3 <= values[i] <= upper[i] + 1e-3 for i in range(7)):
                seeds.insert(0, values)
                del seeds[3:]
                return True
        return False

    xs = [round(-0.36 + 0.04 * i, 3) for i in range(19)]
    ys = [round(-0.10 - 0.04 * j, 3) for j in range(15)]
    grid = []
    for y in ys:
        row = []
        for x in xs:
            row.append(1 if ok(x, y) else 0)
        grid.append(row)
        print(f"y={y:+.2f} " + "".join("#" if v else "." for v in row))
    print("       " + "".join(f"{x:+.2f}"[1] for x in xs))
    (HERE / "logs" / "reach_grid.json").write_text(
        json.dumps({"z": Z_GRASP, "xs": xs, "ys": ys, "grid": grid}), encoding="utf-8")

SIZE = 620
canvas = np.full((SIZE, SIZE, 3), 20, dtype=np.uint8)
ox, oy = 0.10, -0.45
scale = 900


def px(x, y):
    return int(SIZE / 2 + (x - ox) * scale), int(SIZE / 2 - (y - oy) * scale)


for j, y in enumerate(ys):
    for i, x in enumerate(xs):
        if grid[j][i]:
            cv2.rectangle(canvas, px(x - 0.02, y + 0.02), px(x + 0.02, y - 0.02), (60, 150, 60), -1)
for step in range(-40, 41, 10):
    cv2.line(canvas, px(ox + step / 100, oy - 0.4), px(ox + step / 100, oy + 0.4), (55, 55, 55), 1)
    cv2.line(canvas, px(ox - 0.4, oy + step / 100), px(ox + 0.4, oy + step / 100), (55, 55, 55), 1)
cv2.drawMarker(canvas, px(0, 0), (0, 220, 255), cv2.MARKER_CROSS, 26, 4)
cv2.putText(canvas, f"green = graspable at z={Z_GRASP:.3f} (vertical tool)", (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
cv2.putText(canvas, "yellow cross = arm base (0,0), grid 10 cm", (10, 46),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (220, 220, 220), 1)
cv2.imwrite(str(HERE / "logs" / "reach_map.png"), canvas)
print("已保存 logs/reach_map.png")
