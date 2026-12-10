from __future__ import annotations

import sys
import time

sys.path.insert(0, ".")
from motion import Arm

arm = Arm("right")
with arm:
    arm.robot.enable_arm(arm._enum, True)
    time.sleep(0.8)
    start = arm.joints()
    print("[follow] 起点 " + " ".join(f"{v:+.3f}" for v in start))
    target = list(start)
    target[0] += 0.05
    frames = 50
    for index in range(frames + 1):
        ratio = index / frames
        frame = [a + (b - a) * ratio for a, b in zip(start, target)]
        ok = arm.robot.joint_follow(arm._enum, frame)
        if index % 10 == 0:
            actual = arm.joints()
            print(f"[follow] 帧 {index:02d} ok={ok} 实际J1={actual[0]:+.4f} 目标J1={frame[0]:+.4f}")
        time.sleep(0.02)
    time.sleep(1.0)
    after = arm.joints()
    print("[follow] 停止后 " + " ".join(f"{v:+.4f}" for v in after))
    position, euler = arm.pose()
    print(f"[follow] 最终 z={position[2]:+.4f}")
