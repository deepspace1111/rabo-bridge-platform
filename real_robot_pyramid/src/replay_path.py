from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, append_log, show_pose


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="按录制的关节路点低速逐点回放")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--path", default="config/safe_lift.json")
    parser.add_argument("--speed", type=float, default=0.15)
    parser.add_argument("--accel", type=float, default=0.15)
    parser.add_argument("--delay", type=float, default=0.15)
    parser.add_argument("--max-error", type=float, default=0.06, help="到位后与目标关节的最大允许偏差(rad)")
    parser.add_argument("--max-head-jump", type=float, default=0.40, help="首个路点与当前姿态的最大允许差(rad)")
    parser.add_argument("--temp-limit", type=float, default=45.0)
    parser.add_argument("--start-index", type=int, default=1, help="从第几个路点开始（断点续走路用）")
    parser.add_argument("--timed", action="store_true", help="按录制时间戳给每段分配速度，实现连贯运动")
    parser.add_argument("--min-speed", type=float, default=0.05)
    parser.add_argument("--max-speed", type=float, default=0.60)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    payload = json.loads((HERE / args.path).read_text(encoding="utf-8"))
    waypoints = payload["waypoints"]
    print(f"[replay] {args.path}：{len(waypoints)} 路点，z {payload.get('z_range')}")

    with Arm(args.arm) as arm:
        if args.execute:
            if not arm.robot.enable_arm(arm._enum, True):
                print("[replay] 使能失败，停止")
                return 1
            time.sleep(1.0)
        lower, upper = arm.joint_limits()
        current = arm.joints()
        head = [float(value) for value in waypoints[0]["joints"]]
        head_jump = max(abs(a - b) for a, b in zip(current, head))
        print("[replay] 当前 " + " ".join(f"{value:+.3f}" for value in current))
        print("[replay] 首点 " + " ".join(f"{value:+.3f}" for value in head))
        print(f"[replay] 首点偏差 {head_jump:.3f} rad")
        if args.start_index == 1 and head_jump > args.max_head_jump:
            print(f"拒绝：首点偏差 {head_jump:.3f} 超过 {args.max_head_jump:.2f} rad，先手动对齐或换起点")
            return 2
        clamped = 0
        for waypoint in waypoints:
            values = [float(value) for value in waypoint["joints"]]
            for index in range(7):
                low, high = lower[index] + 1e-3, upper[index] - 1e-3
                if values[index] < low or values[index] > high:
                    values[index] = min(max(values[index], low), high)
                    clamped += 1
            waypoint["joints"] = values
        if clamped:
            print(f"[replay] 已把 {clamped} 个越界关节夹回软限位内（差值最大约 2°）")
        if not args.execute:
            print("[replay] dry-run：未发送运动指令（加 --execute 才执行）")
            return 0

        started = time.time()
        previous = list(waypoints[0]["joints"])
        previous_t = float(waypoints[0].get("t", 0.0))
        for index, waypoint in enumerate(waypoints, start=1):
            if index < args.start_index:
                continue
            target = [float(value) for value in waypoint["joints"]]
            dwell = 0.0 if args.timed else args.delay
            speed = args.speed
            if args.timed:
                delta = max(abs(a - b) for a, b in zip(target, previous))
                delta_t = max(float(waypoint.get("t", 0.0)) - float(previous_t), 0.02)
                if delta < 2e-4:
                    previous, previous_t = target, float(waypoint.get("t", 0.0))
                    continue
                speed = min(max(delta / delta_t, args.min_speed), args.max_speed)
            try:
                arm.move_joints(target, speed=speed, accel=args.accel, execute=True)
            except (RuntimeError, ValueError) as exc:
                print(f"[replay] 第 {index} 点失败并停止：{exc}")
                return 1
            if dwell:
                time.sleep(dwell)
            previous, previous_t = target, float(waypoint.get("t", 0.0))
            actual = arm.joints()
            error = max(abs(a - b) for a, b in zip(actual, target))
            temperature = max(arm.temperatures())
            position, _ = arm.pose()
            print(
                f"[replay] {index:02d}/{len(waypoints)} 速度 {speed:.2f} 误差 {error:.3f} rad  "
                f"z={position[2]:+.3f}  温度 {temperature:.1f}°C",
                flush=True,
            )
            append_log(
                "replay.jsonl",
                {
                    "path": args.path,
                    "index": index,
                    "target": target,
                    "actual": actual,
                    "error_rad": error,
                    "temperature_c": temperature,
                    "at": time.time(),
                },
            )
            if error > args.max_error:
                print(f"[replay] 误差 {error:.3f} rad 超限，停止")
                return 1
            if temperature > args.temp_limit:
                print(f"[replay] 温度 {temperature:.1f}°C 超限，停止")
                return 1

        position, euler = arm.pose()
        print(f"[replay] 完成，用时 {time.time() - started:.1f} s")
        print("[replay] 最终 " + show_pose(position, euler))
        print("[replay] 按规则停在原地，不做复位")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
