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

from motion import Arm, dump_json, show_pose

POS_STEP = 0.015
ANGLE_STEP = 0.05


def thin(samples: list[dict]) -> list[dict]:
    if not samples:
        return []
    kept = [samples[0]]
    for sample in samples[1:]:
        last = kept[-1]
        delta = math.dist(sample["position"], last["position"])
        angle = max(abs(a - b) for a, b in zip(sample["euler"], last["euler"]))
        if delta >= POS_STEP or angle >= ANGLE_STEP:
            kept.append(sample)
    if kept[-1] is not samples[-1]:
        kept.append(samples[-1])
    return kept


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="手操录点：以固定频率采样关节与位姿，抽稀成安全路径")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--name", default="safe_lift")
    parser.add_argument("--duration", type=float, default=180.0)
    parser.add_argument("--rate", type=float, default=5.0)
    parser.add_argument("--jsonl", default="logs/safe_path_samples.jsonl")
    parser.add_argument("--output", default="config/safe_path.json")
    args = parser.parse_args(argv)

    jsonl_path = HERE / args.jsonl
    jsonl_path.parent.mkdir(parents=True, exist_ok=True)
    samples: list[dict] = []
    started = time.time()
    last_print = 0.0

    with Arm(args.arm) as arm:
        print(f"[record] {args.arm} 采样 {args.rate:.1f} Hz，最长 {args.duration:.0f} s", flush=True)
        with jsonl_path.open("w", encoding="utf-8") as handle:
            while time.time() - started < args.duration:
                cycle_start = time.time()
                try:
                    joints = arm.joints()
                    position, euler = arm.pose()
                except RuntimeError as exc:
                    print(f"[record] 读取失败：{exc}", flush=True)
                    time.sleep(0.2)
                    continue
                record = {
                    "t": round(time.time() - started, 3),
                    "joints": [round(value, 5) for value in joints],
                    "position": [round(value, 5) for value in position],
                    "euler": [round(value, 5) for value in euler],
                }
                samples.append(record)
                handle.write(json.dumps(record, ensure_ascii=False) + "\n")
                handle.flush()
                if record["t"] - last_print >= 2.0:
                    last_print = record["t"]
                    peak = max(abs(value) for value in joints)
                    print(
                        f"[record] t={record['t']:5.1f}s " + show_pose(position, euler)
                        + f" |J|max={peak:.2f}",
                        flush=True,
                    )
                spent = time.time() - cycle_start
                time.sleep(max(0.0, 1.0 / args.rate - spent))

    waypoints = thin(samples)
    if not waypoints:
        print("[record] 没有采到有效样本")
        return 1

    zs = [item["position"][2] for item in samples]
    path_length = sum(
        math.dist(b["position"], a["position"]) for a, b in zip(samples, samples[1:])
    )
    payload = {
        "name": args.name,
        "arm": args.arm,
        "recorded_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "duration_s": round(time.time() - started, 2),
        "sample_count": len(samples),
        "waypoint_count": len(waypoints),
        "z_range": [round(min(zs), 4), round(max(zs), 4)],
        "path_length_m": round(path_length, 4),
        "waypoints": waypoints,
    }
    dump_json(HERE / args.output, payload)
    print(
        f"[record] 完成：{len(samples)} 采样 → {len(waypoints)} 路点，"
        f"路径长 {path_length * 100:.1f} cm，z 范围 [{min(zs):+.3f}, {max(zs):+.3f}]，"
        f"耗时 {payload['duration_s']:.1f} s",
        flush=True,
    )
    print(f"[record] 已写入 {HERE / args.output}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
