from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

with Arm("right") as arm:
    lower, upper = arm.joint_limits()
    joints = arm.joints()
    print("关节     下界      上界      当前      余量(到下界/到上界)")
    for index, value in enumerate(joints):
        print(
            f"J{index + 1}  {lower[index]:+8.4f}  {upper[index]:+8.4f}  {value:+8.4f}  "
            f"{(value - lower[index]):+8.4f} / {(upper[index] - value):+8.4f}"
        )
