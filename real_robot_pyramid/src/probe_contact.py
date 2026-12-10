from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm


def main() -> int:
    parser = argparse.ArgumentParser(description="缓慢下探，用跟随误差判断是否触到物体")
    parser.add_argument("--x", type=float, required=True)
    parser.add_argument("--y", type=float, required=True)
    parser.add_argument("--z-start", type=float, default=-0.42)
    parser.add_argument("--z-end", type=float, default=-0.60)
    parser.add_argument("--step", type=float, default=0.0015)
    parser.add_argument("--settle", type=float, default=0.16)
    parser.add_argument("--lag", type=float, default=0.040, help="跟随误差阈值(rad)")
    parser.add_argument("--hits", type=int, default=3, help="连续多少步超阈值才算接触")
    parser.add_argument("--probe", action="store_true")
    args = parser.parse_args()

    arm = Arm("right")
    with arm:
        if args.probe:
            arm.robot.enable_arm(arm._enum, True)
            time.sleep(0.8)
        lower, upper = arm.joint_limits()
        seed = arm.joints()
        chain = []
        z = args.z_start
        while z >= args.z_end:
            solved = arm.robot.compute_inverse_kinematics(
                arm._enum, arm._position(args.x, args.y, z),
                arm._euler(0.0, 0.0, 0.0), list(seed))
            if solved is None:
                print(f"[probe] z={z:+.3f} 逆解失败，停止规划")
                break
            values = [float(v) for v in solved]
            if any(values[i] < lower[i] - 1e-3 or values[i] > upper[i] + 1e-3 for i in range(7)):
                print(f"[probe] z={z:+.3f} 越限，停止规划")
                break
            chain.append((z, values))
            seed = values
            z -= args.step
        print(f"[probe] 规划 {len(chain)} 步，{chain[0][0]:+.3f} → {chain[-1][0]:+.3f}")
        if not chain:
            return 1
        head = chain[0][1]
        jump = max(abs(a - b) for a, b in zip(head, arm.joints()))
        print(f"[probe] 起点与当前关节差 {jump:.3f} rad")
        if not args.probe:
            return 0
        if jump > 0.9:
            print("[probe] 起点太远，先经空中转场")
            position, _ = arm.pose()
            upward = arm.robot.compute_inverse_kinematics(
                arm._enum, arm._position(position[0], position[1], -0.28),
                arm._euler(0.0, 0.0, 0.0), arm.joints())
            across = arm.robot.compute_inverse_kinematics(
                arm._enum, arm._position(args.x, args.y, -0.28),
                arm._euler(0.0, 0.0, 0.0), upward if upward else arm.joints())
            if upward is None or across is None:
                print("[probe] 转场逆解失败")
                return 2

            def blend(target, seconds):
                start = arm.joints()
                frames = max(int(seconds / 0.02), 1)
                for index in range(frames):
                    ratio = (index + 1) / frames
                    arm.robot.joint_follow(
                        arm._enum, [a + (b - a) * ratio for a, b in zip(start, target)])
                    time.sleep(0.02)

            blend([float(v) for v in upward], 2.5)
            blend([float(v) for v in across], 2.5)
            time.sleep(0.3)
            head = chain[0][1]
            jump = max(abs(a - b) for a, b in zip(head, arm.joints()))
            print(f"[probe] 转场后剩余偏差 {jump:.3f} rad")
        if jump > 0.02:
            start = arm.joints()
            frames = int(2.5 / 0.02)
            for index in range(frames):
                ratio = (index + 1) / frames
                arm.robot.joint_follow(
                    arm._enum, [a + (b - a) * ratio for a, b in zip(start, head)])
                time.sleep(0.02)
            time.sleep(0.3)
            print(f"[probe] 已过渡到起点，剩余偏差 "
                  f"{max(abs(a - b) for a, b in zip(arm.joints(), head)):.3f} rad")

        baseline = max(abs(v) for v in arm.robot.get_state_dict()["right_arm"]["efforts"])
        streak = 0
        for index, (target_z, target) in enumerate(chain):
            arm.robot.joint_follow(arm._enum, target)
            time.sleep(args.settle)
            actual = arm.joints()
            lag = max(abs(a - b) for a, b in zip(actual, target))
            peak = max(abs(v) for v in arm.robot.get_state_dict()["right_arm"]["efforts"])
            if index % 10 == 0:
                print(f"[probe] z={target_z:+.3f} 跟随误差 {lag:.3f} 力矩 {peak:.2f}（基线 {baseline:.2f}）",
                      flush=True)
            streak = streak + 1 if lag > args.lag else 0
            if streak >= args.hits:
                print(f"[probe] 判定接触：z≈{target_z:+.3f}（误差 {lag:.3f}）")
                return 0
        print(f"[probe] 到 {chain[-1][0]:+.3f} 仍未接触")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
