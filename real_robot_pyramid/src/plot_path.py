from __future__ import annotations

import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
rows = [
    json.loads(line)
    for line in (HERE / "logs" / "safe_path_samples.jsonl").read_text(encoding="utf-8").splitlines()
    if line.strip()
]

TOUR = [
    (36.7, "1"), (39.3, "2"), (40.7, "3"), (42.1, "4"), (43.5, "5"),
    (44.9, "6"), (46.3, "7"), (47.5, "8"), (48.7, "9"), (50.1, "10"),
]

SIZE = 700
SCALE = 5.0
ORIGIN = np.array([0.05, -0.40])
canvas = np.full((SIZE, SIZE, 3), 24, dtype=np.uint8)


def to_px(x: float, y: float) -> tuple[int, int]:
    px = int(SIZE / 2 + (x - ORIGIN[0]) * 100 * SCALE)
    py = int(SIZE / 2 - (y - ORIGIN[1]) * 100 * SCALE)
    return px, py


for step in range(-40, 41, 10):
    gx = ORIGIN[0] + step / 100
    gy = ORIGIN[1] + step / 100
    a = to_px(gx, ORIGIN[1] - 0.4)
    b = to_px(gx, ORIGIN[1] + 0.4)
    c = to_px(ORIGIN[0] - 0.4, gy)
    d = to_px(ORIGIN[0] + 0.4, gy)
    color = (60, 60, 60) if step % 20 else (110, 110, 110)
    cv2.line(canvas, a, b, color, 1)
    cv2.line(canvas, c, d, color, 1)

points = [(row["t"], row["position"][0], row["position"][1], row["position"][2]) for row in rows]
for (t0, x0, y0, _), (t1, x1, y1, _) in zip(points, points[1:]):
    color = (80, 220, 80) if 23 <= t1 <= 31 else (140, 140, 220)
    if t1 < 22:
        continue
    cv2.line(canvas, to_px(x0, y0), to_px(x1, y1), color, 2)

for stamp, label in TOUR:
    best = min(rows, key=lambda row: abs(row["t"] - stamp))
    px, py = to_px(best["position"][0], best["position"][1])
    cv2.circle(canvas, (px, py), 12, (40, 40, 230), -1)
    cv2.putText(canvas, label, (px - 8, py + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

start = rows[0]["position"]
sx, sy = to_px(start[0], start[1])
cv2.drawMarker(canvas, (sx, sy), (0, 200, 255), cv2.MARKER_CROSS, 24, 3)

peak = max(rows, key=lambda row: row["position"][2])
hx, hy = to_px(peak["position"][0], peak["position"][1])
cv2.drawMarker(canvas, (hx, hy), (255, 200, 0), cv2.MARKER_STAR, 26, 3)

cv2.putText(canvas, "XY path (1 div = 10 cm), green = lift, red = tour slowdowns", (14, 26),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
cv2.putText(canvas, "yellow cross = start (zero pose), blue star = highest point", (14, 50),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (220, 220, 220), 1)
cv2.putText(canvas, f"peak z = {peak['position'][2]:+.3f} m at t={peak['t']:.1f}s", (14, 74),
            cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 220, 120), 1)

target = HERE / "logs" / "path_plot.png"
cv2.imwrite(str(target), canvas)
print(f"saved {target}")
print(f"起点 {start}")
print(f"最高点 t={peak['t']:.1f}s pos={peak['position']}")

lift = [row for row in rows if 23.0 <= row["t"] <= 31.0]
waypoints = []
for row in lift:
    if not waypoints:
        waypoints.append(row)
        continue
    prev = waypoints[-1]
    if np.linalg.norm(np.array(row["position"]) - np.array(prev["position"])) >= 0.012:
        waypoints.append(row)
if lift and waypoints[-1] is not lift[-1]:
    waypoints.append(lift[-1])
payload = {
    "name": "safe_lift",
    "arm": "right",
    "note": "手操录制的起步抬升段：零位 → 桌面上方安全高度",
    "z_range": [round(min(row["position"][2] for row in lift), 4), round(max(row["position"][2] for row in lift), 4)],
    "waypoints": [
        {
            "t": row["t"],
            "position": row["position"],
            "euler": row["euler"],
            "joints": row["joints"],
        }
        for row in waypoints
    ],
}
out = HERE / "config" / "safe_path.json"
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
print(f"safe_lift 路点 {len(waypoints)} 个 → {out}")
