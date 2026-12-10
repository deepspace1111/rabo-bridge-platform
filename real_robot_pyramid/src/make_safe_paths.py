from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
rows = [
    json.loads(line)
    for line in (HERE / "logs" / "safe_path_samples.jsonl").read_text(encoding="utf-8").splitlines()
    if line.strip()
]


def thin(samples: list[dict], step: float) -> list[dict]:
    kept = [samples[0]]
    for row in samples[1:]:
        if math.dist(row["position"], kept[-1]["position"]) >= step:
            kept.append(row)
    if kept[-1] is not samples[-1]:
        kept.append(samples[-1])
    return kept


def dump(path: Path, name: str, note: str, samples: list[dict]) -> None:
    points = thin(samples, 0.012)
    payload = {
        "name": name,
        "arm": "right",
        "note": note,
        "sample_count": len(samples),
        "waypoint_count": len(points),
        "z_range": [
            round(min(row["position"][2] for row in samples), 4),
            round(max(row["position"][2] for row in samples), 4),
        ],
        "waypoints": [
            {"t": row["t"], "position": row["position"], "euler": row["euler"], "joints": row["joints"]}
            for row in points
        ],
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"{path.name}: {len(points)} 路点, z {payload['z_range']}, 来源 {len(samples)} 采样")


dump(HERE / "config" / "safe_path_full.json", "recorded_full", "手操全程：零位→抬升→过十个位→回落", rows)
lift = [row for row in rows if 22.8 <= row["t"] <= 31.2]
dump(HERE / "config" / "safe_lift.json", "safe_lift", "零位→桌面上方安全高度，起步抬升段", lift)
tour = [row for row in rows if 31.2 < row["t"] <= 52.0]
dump(HERE / "config" / "hover_tour.json", "hover_tour", "过十个抓取位上方（手操减速点，非精确抓取点）", tour)
