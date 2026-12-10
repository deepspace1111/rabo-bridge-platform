from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

STEP = 0.10


def main() -> int:
    with Arm("left") as arm:
        joints = arm.joints()
        base_position, base_euler = arm.pose()
        print("当前关节 " + " ".join(f"J{i + 1}={v:+.3f}" for i, v in enumerate(joints)))
        print(f"当前位姿 pos=({base_position[0]:+.3f},{base_position[1]:+.3f},{base_position[2]:+.3f}) "
              f"euler=({base_euler[0]:+.3f},{base_euler[1]:+.3f},{base_euler[2]:+.3f})")
        print(f"{'关节':<4}{'Δx(cm)':>8}{'Δy(cm)':>8}{'Δz(cm)':>8}{'Δroll':>8}{'Δpitch':>8}{'Δyaw':>8}  (每 +{STEP:.2f} rad)")
        for index in range(7):
            target = list(joints)
            target[index] += STEP
            try:
                position, euler = arm.fk(target)
            except RuntimeError as exc:
                print(f"J{index + 1:<3} 正解失败：{exc}")
                continue
            deltas = [(b - a) * 100 for a, b in zip(base_position, position)]
            rotations = [b - a for a, b in zip(base_euler, euler)]
            print(
                f"J{index + 1:<3}{deltas[0]:+8.2f}{deltas[1]:+8.2f}{deltas[2]:+8.2f}"
                f"{rotations[0]:+8.3f}{rotations[1]:+8.3f}{rotations[2]:+8.3f}"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
