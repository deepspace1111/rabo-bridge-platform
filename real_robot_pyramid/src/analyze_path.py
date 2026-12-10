from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent


def load(path: Path) -> list[dict]:
    rows = []
    with path.open("r", encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="分析手操录点：时间线、停顿点、安全高度")
    parser.add_argument("--jsonl", default="logs/safe_path_samples.jsonl")
    parser.add_argument("--still-mm", type=float, default=1.5, help="停顿判定：相邻样本位移阈值(mm)")
    parser.add_argument("--min-dwell-s", type=float, default=0.8)
    parser.add_argument("--output", default="logs/dwell_points.json")
    args = parser.parse_args(argv)

    rows = load(HERE / args.jsonl)
    if not rows:
        print("没有样本")
        return 1
    print(f"样本 {len(rows)} 条，时长 {rows[-1]['t']:.1f} s")

    zs = [row["position"][2] for row in rows]
    print(f"z 范围 {min(zs):+.3f} ~ {max(zs):+.3f} m")

    print("--- 时间线（每 1 s） ---")
    last_t = -1.0
    for row in rows:
        if row["t"] - last_t >= 1.0:
            last_t = row["t"]
            p = row["position"]
            print(f"t={row['t']:6.1f}s  z={p[2]:+.3f}  pos=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})")

    still = [True]
    for a, b in zip(rows, rows[1:]):
        step = math.dist(a["position"], b["position"]) * 1000
        still.append(step < args.still_mm)

    segments: list[list[dict]] = []
    current: list[dict] = []
    for row, is_still in zip(rows, still):
        if is_still:
            current.append(row)
        else:
            if current:
                segments.append(current)
            current = []
    if current:
        segments.append(current)

    dwells = [seg for seg in segments if seg[-1]["t"] - seg[0]["t"] >= args.min_dwell_s]
    print(f"--- 停顿段 {len(dwells)} 个 ---")
    summary = []
    for index, seg in enumerate(dwells, start=1):
        mid = seg[len(seg) // 2]
        p = mid["position"]
        e = mid["euler"]
        duration = seg[-1]["t"] - seg[0]["t"]
        print(
            f"{index:02d}  t={seg[0]['t']:6.1f}~{seg[-1]['t']:6.1f}s ({duration:4.1f}s)  "
            f"pos=({p[0]:+.4f},{p[1]:+.4f},{p[2]:+.4f})  z={p[2]:+.4f}  "
            f"euler=({e[0]:+.3f},{e[1]:+.3f},{e[2]:+.3f})"
        )
        summary.append(
            {
                "index": index,
                "t_start": seg[0]["t"],
                "t_end": seg[-1]["t"],
                "duration_s": round(duration, 2),
                "position": mid["position"],
                "euler": mid["euler"],
                "joints": mid["joints"],
            }
        )

    target = HERE / args.output
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(json.dumps(summary, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"已写入 {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
