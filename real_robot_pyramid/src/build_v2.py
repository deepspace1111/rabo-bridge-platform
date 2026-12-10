from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
rows = [
    json.loads(line)
    for line in (HERE / "logs" / "safe_v2_samples.jsonl").read_text(encoding="utf-8").splitlines()
    if line.strip()
]

LIFT_START, LIFT_END = 26.0, 35.6


def thin(samples: list[dict], step: float) -> list[dict]:
    kept = [samples[0]]
    for row in samples[1:]:
        if math.dist(row["position"], kept[-1]["position"]) >= step:
            kept.append(row)
    if kept[-1] is not samples[-1]:
        kept.append(samples[-1])
    return kept


lift = [row for row in rows if LIFT_START <= row["t"] <= LIFT_END]
dense = thin(lift, 0.003)
payload = {
    "name": "safe_lift_v2",
    "arm": "right",
    "note": "v2 手操抬升：零位 → 桌面上方悬停高度，10 Hz 采样 3 mm 抽稀",
    "source": "logs/safe_v2_samples.jsonl",
    "time_range": [lift[0]["t"], lift[-1]["t"]],
    "duration_s": round(lift[-1]["t"] - lift[0]["t"], 2),
    "z_range": [
        round(min(row["position"][2] for row in lift), 4),
        round(max(row["position"][2] for row in lift), 4),
    ],
    "waypoint_count": len(dense),
    "waypoints": [
        {"t": row["t"], "position": row["position"], "euler": row["euler"], "joints": row["joints"]}
        for row in dense
    ],
}
(HERE / "config" / "safe_lift_v2.json").write_text(
    json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
)
print(
    f"safe_lift_v2: {len(dense)} 路点 / {payload['duration_s']} s, "
    f"z {payload['z_range']}, 路径长 "
    f"{sum(math.dist(a['position'], b['position']) for a, b in zip(dense, dense[1:])) * 100:.1f} cm"
)

raw_dwells = json.loads((HERE / "logs" / "dwell_v2.json").read_text(encoding="utf-8"))
tour = [item for item in raw_dwells if 30.0 <= item["t_start"] <= 90.0]
clusters: list[dict] = []
for item in tour:
    for cluster in clusters:
        if math.dist(item["position"], cluster["position"]) < 0.03:
            cluster["members"].append(item)
            break
    else:
        clusters.append({"position": item["position"], "members": [item]})
print(f"巡游停顿聚成 {len(clusters)} 个位置：")
points = []
for order, cluster in enumerate(clusters, start=1):
    longest = max(cluster["members"], key=lambda item: item["duration_s"])
    points.append({"index": order, "position": longest["position"], "euler": longest["euler"], "joints": longest["joints"]})
    p = longest["position"]
    print(
        f"  {order:02d} ({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f})  "
        f"停留 {sum(m['duration_s'] for m in cluster['members']):.1f}s  "
        f"x{len(cluster['members'])}"
    )
(HERE / "logs" / "hover_points_v2.json").write_text(
    json.dumps(points, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
)

SIZE, SCALE = 620, 6.0
origin = np.array([0.15, -0.45])
canvas = np.full((SIZE, SIZE, 3), 22, dtype=np.uint8)


def to_px(x: float, y: float) -> tuple[int, int]:
    return (
        int(SIZE / 2 + (x - origin[0]) * 100 * SCALE),
        int(SIZE / 2 - (y - origin[1]) * 100 * SCALE),
    )


for step in range(-40, 41, 10):
    a = to_px(origin[0] + step / 100, origin[1] - 0.4)
    b = to_px(origin[0] + step / 100, origin[1] + 0.4)
    c = to_px(origin[0] - 0.4, origin[1] + step / 100)
    d = to_px(origin[0] + 0.4, origin[1] + step / 100)
    cv2.line(canvas, a, b, (55, 55, 55), 1)
    cv2.line(canvas, c, d, (55, 55, 55), 1)

for a, b in zip(rows, rows[1:]):
    if b["t"] < 25:
        continue
    if b["t"] > 90:
        continue
    color = (60, 230, 60) if b["t"] <= LIFT_END else (200, 160, 60)
    cv2.line(canvas, to_px(a["position"][0], a["position"][1]), to_px(b["position"][0], b["position"][1]), color, 1)

for point in points:
    px, py = to_px(point["position"][0], point["position"][1])
    cv2.circle(canvas, (px, py), 11, (50, 50, 235), -1)
    cv2.putText(canvas, str(point["index"]), (px - 8, py + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

sx, sy = to_px(rows[0]["position"][0], rows[0]["position"][1])
cv2.drawMarker(canvas, (sx, sy), (0, 220, 255), cv2.MARKER_CROSS, 22, 3)
cv2.putText(canvas, "green = lift v2, orange = tour, yellow cross = zero pose", (12, 24),
            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
cv2.putText(canvas, "1 div = 10 cm", (12, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (210, 210, 210), 1)
cv2.imwrite(str(HERE / "logs" / "v2_path_plot.png"), canvas)
print("已保存 logs/v2_path_plot.png")
