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
rows = [row for row in rows if row["t"] < 52]

speeds: list[tuple[float, int]] = []
for index in range(1, len(rows) - 1):
    dt = rows[index + 1]["t"] - rows[index - 1]["t"]
    if dt <= 0:
        speeds.append((1e9, index))
        continue
    distance = math.dist(rows[index - 1]["position"], rows[index + 1]["position"]) / dt * 1000
    speeds.append((distance, index))

candidates: list[tuple[float, int]] = []
for position, (value, index) in enumerate(speeds):
    if rows[index]["t"] < 23:
        continue
    window = speeds[max(0, position - 5) : position + 6]
    if value <= min(item[0] for item in window) and value < 60:
        candidates.append((value, index))

picked: list[tuple[float, int]] = []
for value, index in sorted(candidates):
    if all(abs(rows[index]["t"] - rows[other]["t"]) > 0.7 for _, other in picked):
        picked.append((value, index))
    if len(picked) >= 12:
        break
picked.sort(key=lambda item: rows[item[1]]["t"])

for order, (value, index) in enumerate(picked, start=1):
    position = rows[index]["position"]
    euler = rows[index]["euler"]
    stamp = rows[index]["t"]
    print(
        f"{order:02d} t={stamp:6.1f}s v={value:5.1f}mm/s "
        f"pos=({position[0]:+.4f},{position[1]:+.4f},{position[2]:+.4f}) "
        f"euler=({euler[0]:+.3f},{euler[1]:+.3f},{euler[2]:+.3f})"
    )

if picked:
    xs = [rows[index]["position"][0] for _, index in picked]
    ys = [rows[index]["position"][1] for _, index in picked]
    zs = [rows[index]["position"][2] for _, index in picked]
    print(
        f"跨度 x {(max(xs) - min(xs)) * 100:.1f} cm, "
        f"y {(max(ys) - min(ys)) * 100:.1f} cm, "
        f"z {(max(zs) - min(zs)) * 100:.1f} cm"
    )
