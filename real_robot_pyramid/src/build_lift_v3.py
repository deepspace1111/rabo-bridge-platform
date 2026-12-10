from __future__ import annotations

import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
rows = [
    json.loads(line)
    for line in (HERE / "logs" / "safe_v2_samples.jsonl").read_text(encoding="utf-8").splitlines()
    if line.strip()
]

T0, T1 = 77.7, 81.8
seg = [row for row in rows if T0 <= row["t"] <= T1]
print(f"取回程 {seg[0]['t']:.1f}~{seg[-1]['t']:.1f}s，{len(seg)} 采样")
print(f"  起点 z={seg[0]['position'][2]:+.3f}  终点 z={seg[-1]['position'][2]:+.3f}")

seg = list(reversed(seg))
kept = [seg[0]]
for row in seg[1:]:
    if math.dist(row["position"], kept[-1]["position"]) >= 0.003:
        kept.append(row)
if kept[-1] is not seg[-1]:
    kept.append(seg[-1])

base = seg[0]["t"]
waypoints = []
for row in kept:
    waypoints.append(
        {
            "t": round(base - row["t"], 3),
            "position": [round(v, 5) for v in row["position"]],
            "euler": [round(v, 5) for v in row["euler"]],
            "joints": [round(float(v), 6) for v in row["joints"]],
        }
    )

length = sum(math.dist(a["position"], b["position"]) for a, b in zip(waypoints, waypoints[1:]))
steps = [max(abs(a - b) for a, b in zip(one["joints"], two["joints"])) for one, two in zip(waypoints, waypoints[1:])]
print(f"  路点 {len(waypoints)}，路径长 {length * 100:.1f} cm，最大单步 {max(steps):.3f} rad")
print(f"  起 z={waypoints[0]['position'][2]:+.3f} → 终 z={waypoints[-1]['position'][2]:+.3f}")

payload = {
    "name": "safe_lift_v3",
    "arm": "right",
    "note": "手操回程反向：从停放位姿抬到巡游高度（已按 3 mm 抽稀）",
    "source": "logs/safe_v2_samples.jsonl",
    "waypoints": waypoints,
}
(HERE / "config" / "safe_lift_v3.json").write_text(
    json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
)
print("已写入 config/safe_lift_v3.json")
