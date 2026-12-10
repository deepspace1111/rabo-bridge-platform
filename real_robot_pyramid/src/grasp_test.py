from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm


def blend(arm: Arm, target: list[float], seconds: float) -> None:
    start = arm.joints()
    frames = max(int(seconds / 0.02), 1)
    for index in range(frames):
        ratio = (index + 1) / frames
        arm.robot.joint_follow(arm._enum, [a + (b - a) * ratio for a, b in zip(start, target)])
        time.sleep(0.02)


def ik(arm: Arm, x: float, y: float, z: float, seed: list[float]) -> list[float] | None:
    solved = arm.robot.compute_inverse_kinematics(
        arm._enum, arm._position(x, y, z), arm._euler(0.0, 0.0, 0.0), list(seed))
    return None if solved is None else [float(v) for v in solved]


def main() -> int:
    parser = argparse.ArgumentParser(description="单块抓取测试")
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--top", type=float, default=-0.42)
    parser.add_argument("--depth", type=float, default=0.045)
    parser.add_argument("--lift", type=float, default=0.09)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    arm = Arm("right")
    with arm:
        arm.robot.enable_arm(arm._enum, True)
        time.sleep(0.8)
        hover_z = args.top + 0.05
        target_z = args.top - args.depth
        seed = arm.joints()
        path = []
        z = hover_z
        while z >= target_z - 1e-9:
            solved = ik(arm, args.x, args.y, z, seed)
            if solved is None:
                print(f"[grasp] z={z:+.3f} 逆解失败")
                return 1
            path.append((z, solved))
            seed = solved
            z -= 0.002
        print(f"[grasp] 悬停 {hover_z:+.3f} 下探到 {target_z:+.3f}，{len(path)} 步")
        if not args.execute:
            print("[grasp] dry-run")
            return 0

        arm.hand_preset("open", execute=True)
        time.sleep(0.8)
        blend(arm, path[0][1], 2.5)
        time.sleep(0.3)
        print("[grasp] 已到悬停位 " + " ".join(f"{v:+.3f}" for v in arm.pose()[0]))

        stopped = None
        for index, (z, joints) in enumerate(path):
            arm.robot.joint_follow(arm._enum, joints)
            time.sleep(0.10)
            lag = max(abs(a - b) for a, b in zip(arm.joints(), joints))
            if index % 5 == 0:
                print(f"[grasp] z={z:+.3f} 跟随误差 {lag:.3f}", flush=True)
            if lag > 0.06:
                stopped = z
                print(f"[grasp] z={z:+.3f} 遇到阻力，停止下探", flush=True)
                break
        if stopped is None:
            print("[grasp] 已到下探终点")

        arm.hand_preset("grasp", execute=True)
        time.sleep(1.0)
        lift_z = args.top + args.lift
        lifted = ik(arm, args.x, args.y, lift_z, arm.joints())
        if lifted is not None:
            blend(arm, lifted, 2.5)
            time.sleep(0.4)
        position, euler = arm.pose()
        print(f"[grasp] 提起后 pos=({position[0]:+.3f},{position[1]:+.3f},{position[2]:+.3f})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
