from __future__ import annotations

import argparse
import json
import math
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
import sys

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, append_log


def load_waypoints(path: Path, reverse: bool) -> list[dict]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    points = payload["waypoints"]
    if reverse:
        points = list(reversed(points))
        base = float(points[0]["t"])
        points = [{**p, "t": round(base - float(p["t"]), 3)} for p in points]
    return points


def densify(points: list[dict], dt: float) -> list[list[float]]:
    dense: list[list[float]] = []
    for one, two in zip(points, points[1:]):
        span = float(two["t"]) - float(one["t"])
        count = max(int(round(span / dt)), 1)
        for index in range(count):
            ratio = index / count
            dense.append(
                [a + (b - a) * ratio for a, b in zip(one["joints"], two["joints"])]
            )
    dense.append([float(v) for v in points[-1]["joints"]])
    return dense


def main() -> int:
    parser = argparse.ArgumentParser(description="按时间轴连续流式下发关节路点")
    parser.add_argument("--path", default="config/safe_lift_v3.json")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--reverse", action="store_true")
    parser.add_argument("--dt", type=float, default=0.05, help="下发周期")
    parser.add_argument("--gain", type=float, default=1.0, help="速度倍率，越大越跟手")
    parser.add_argument("--min-speed", type=float, default=0.15)
    parser.add_argument("--max-speed", type=float, default=0.6)
    parser.add_argument("--accel", type=float, default=0.4)
    parser.add_argument("--deviation", type=float, default=0.20, help="跟踪偏差上限(rad)")
    parser.add_argument("--max-head-jump", type=float, default=0.12)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    points = load_waypoints(HERE / args.path, args.reverse)
    dense = densify(points, args.dt)
    print(f"[stream] {args.path} 反向={args.reverse}：{len(points)} 路点 → {len(dense)} 帧，{len(dense) * args.dt:.1f} s")

    with Arm(args.arm) as arm:
        if args.execute:
            if not arm.robot.enable_arm(arm._enum, True):
                print("[stream] 使能失败")
                return 1
            time.sleep(1.0)
        current = arm.joints()
        head = [float(v) for v in points[0]["joints"]]
        jump = max(abs(a - b) for a, b in zip(current, head))
        print(f"[stream] 首点偏差 {jump:.3f} rad")
        if args.execute and jump > args.max_head_jump:
            print("[stream] 首点偏差过大，拒绝执行")
            return 2

        speeds = []
        previous = head
        for frame in dense:
            delta = max(abs(a - b) for a, b in zip(frame, previous))
            speeds.append(min(max(delta / args.dt * args.gain, args.min_speed), args.max_speed))
            previous = frame
        print(f"[stream] 速度 {min(speeds):.2f}~{max(speeds):.2f} rad/s")
        if not args.execute:
            print("[stream] dry-run，未下发")
            return 0

        started = time.time()
        peak_deviation = 0.0
        rejects = 0
        for index, (frame, speed) in enumerate(zip(dense, speeds)):
            ok = arm.robot.move_to_joint_target(
                arm._enum, frame, speed=speed, accel=args.accel, block=False
            )
            if not ok:
                rejects += 1
            if index % 6 == 0:
                actual = arm.joints()
                deviation = max(abs(a - b) for a, b in zip(actual, frame))
                peak_deviation = max(peak_deviation, deviation)
                if deviation > args.deviation:
                    print(f"[stream] 第 {index} 帧偏差 {deviation:.3f} rad 超限，停止")
                    return 1
                temperature = max(arm.temperatures())
                if temperature > 45.0:
                    print(f"[stream] 温度 {temperature:.1f}°C 超限，停止")
                    return 1
            time.sleep(args.dt)
        arm.robot.move_to_joint_target(
            arm._enum, dense[-1], speed=args.min_speed, accel=args.accel, block=True
        )
        position, euler = arm.pose()
        print(
            f"[stream] 完成 {time.time() - started:.1f} s，峰值偏差 {peak_deviation:.3f} rad，"
            f"拒收 {rejects} 次"
        )
        print(f"[stream] 最终 pos=({position[0]:+.4f},{position[1]:+.4f},{position[2]:+.4f}) "
              f"euler=({euler[0]:+.3f},{euler[1]:+.3f},{euler[2]:+.3f})")
        append_log("stream.jsonl", {"path": args.path, "reverse": args.reverse,
                                    "duration_s": time.time() - started,
                                    "peak_deviation": peak_deviation, "rejects": rejects,
                                    "position": position, "euler": euler, "at": time.time()})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
