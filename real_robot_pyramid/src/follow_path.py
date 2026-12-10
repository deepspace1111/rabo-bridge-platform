from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, append_log


def load_points(path: Path, reverse: bool) -> list[dict]:
    points = json.loads(path.read_text(encoding="utf-8"))["waypoints"]
    if reverse:
        points = list(reversed(points))
        base = float(points[0]["t"])
        points = [{**p, "t": round(base - float(p["t"]), 3)} for p in points]
    return points


def densify(points: list[dict], dt: float) -> list[list[float]]:
    frames: list[list[float]] = []
    for one, two in zip(points, points[1:]):
        span = float(two["t"]) - float(one["t"])
        count = max(int(round(span / dt)), 1)
        for index in range(count):
            ratio = index / count
            frames.append([a + (b - a) * ratio for a, b in zip(one["joints"], two["joints"])])
    frames.append([float(v) for v in points[-1]["joints"]])
    return frames


def main() -> int:
    parser = argparse.ArgumentParser(description="joint_follow 平滑回放手操轨迹")
    parser.add_argument("--path", default="config/safe_lift_v3.json")
    parser.add_argument("--reverse", action="store_true")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--blend", type=float, default=1.2, help="从当前位姿过渡到首点的时长")
    parser.add_argument("--limit", type=float, default=0.25, help="跟踪偏差上限(rad)")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    points = load_points(HERE / args.path, args.reverse)
    frames = densify(points, args.dt)
    print(f"[follow] {args.path} 反向={args.reverse} {len(points)} 点 → {len(frames)} 帧 "
          f"{len(frames) * args.dt:.1f} s")

    with Arm(args.arm) as arm:
        if args.execute:
            if not arm.robot.enable_arm(arm._enum, True):
                print("[follow] 使能失败")
                return 1
            time.sleep(0.8)
        current = arm.joints()
        jump = max(abs(a - b) for a, b in zip(current, frames[0]))
        print(f"[follow] 与首帧偏差 {jump:.3f} rad，混合 {args.blend:.1f} s")
        if not args.execute:
            print("[follow] dry-run")
            return 0

        blend_frames = max(int(args.blend / args.dt), 1)
        for index in range(blend_frames):
            ratio = (index + 1) / blend_frames
            frame = [a + (b - a) * ratio for a, b in zip(current, frames[0])]
            arm.robot.joint_follow(arm._enum, frame)
            time.sleep(args.dt)

        started = time.time()
        peak = 0.0
        for index, frame in enumerate(frames):
            arm.robot.joint_follow(arm._enum, frame)
            if index % 10 == 0:
                actual = arm.joints()
                deviation = max(abs(a - b) for a, b in zip(actual, frame))
                peak = max(peak, deviation)
                if deviation > args.limit:
                    print(f"[follow] 第 {index} 帧偏差 {deviation:.3f} rad 超限，停止下发")
                    break
                if max(arm.temperatures()) > 45.0:
                    print("[follow] 温度超限，停止下发")
                    break
            time.sleep(args.dt)
        time.sleep(0.5)
        position, euler = arm.pose()
        print(f"[follow] 完成 {time.time() - started:.1f} s 峰值偏差 {peak:.3f} rad")
        print(f"[follow] 最终 pos=({position[0]:+.4f},{position[1]:+.4f},{position[2]:+.4f}) "
              f"euler=({euler[0]:+.3f},{euler[1]:+.3f},{euler[2]:+.3f})")
        append_log("follow.jsonl", {"path": args.path, "reverse": args.reverse,
                                    "duration_s": time.time() - started, "peak": peak,
                                    "position": position, "at": time.time()})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
