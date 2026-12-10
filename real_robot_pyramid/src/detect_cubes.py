from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent

CLASSES = {
    "pink": [((150, 40, 90), (179, 255, 255)), ((0, 40, 90), (8, 255, 255))],
    "yellow": [((18, 60, 110), (38, 255, 255))],
    "blue": [((88, 30, 110), (118, 255, 255))],
    "green": [((38, 45, 70), (85, 255, 255))],
}


def main() -> int:
    parser = argparse.ArgumentParser(description="按颜色分割方块，输出像素中心与相机系坐标")
    parser.add_argument("--output", default=str(HERE / "logs" / "cubes.json"))
    parser.add_argument("--image", default=str(HERE / "logs" / "cubes_annotated.png"))
    parser.add_argument("--min-area", type=int, default=2500)
    args = parser.parse_args()

    import cv2
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image

    store: dict[str, object] = {}
    rclpy.init(args=None)
    node = rclpy.create_node("pyramid_detect")
    node.create_subscription(Image, "/camera/color/image_raw", lambda m: store.setdefault("color", m), 10)
    node.create_subscription(Image, "/camera/depth/image_raw", lambda m: store.setdefault("depth", m), 10)
    node.create_subscription(
        CameraInfo, "/camera/depth/camera_info", lambda m: store.setdefault("info", m), 10
    )
    deadline = time.time() + 15.0
    while time.time() < deadline and len(store) < 3:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if len(store) < 3:
        print("取帧超时")
        return 1

    color = store["color"]
    channels = 3 if color.encoding.lower().startswith("rgb") else 4
    buffer = np.frombuffer(color.data, dtype=np.uint8)
    image = buffer.reshape(color.height, color.width, channels)[:, :, :3].copy()
    if color.encoding.lower().startswith("rgb"):
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    image = cv2.rotate(image, cv2.ROTATE_180)

    depth_message = store["depth"]
    depth_buffer = np.frombuffer(depth_message.data, dtype=np.uint16)
    depth = depth_buffer.reshape(depth_message.height, depth_message.width).astype(np.float64)
    depth = cv2.rotate(depth, cv2.ROTATE_180)
    unit = 0.001 if np.median(depth[depth > 0]) > 50 else 1.0

    info = store["info"]
    fx, fy, cx, cy = float(info.k[0]), float(info.k[4]), float(info.k[2]), float(info.k[5])

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    found = []
    for name, ranges in CLASSES.items():
        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for low, high in ranges:
            mask |= cv2.inRange(hsv, np.array(low), np.array(high))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
        for index in range(1, count):
            area = int(stats[index, cv2.CC_STAT_AREA])
            if area < args.min_area:
                continue
            u, v = centroids[index]
            patch = depth[max(0, int(v) - 6): int(v) + 7, max(0, int(u) - 6): int(u) + 7]
            valid = patch[patch > 0]
            if valid.size == 0:
                continue
            z = float(np.median(valid)) * unit
            x = (u - cx) * z / fx
            y = (v - cy) * z / fy
            found.append({
                "color": name, "pixel": [round(float(u), 1), round(float(v), 1)],
                "area": area, "camera_xyz": [round(x, 4), round(y, 4), round(z, 4)],
            })
    found.sort(key=lambda item: (item["pixel"][1], item["pixel"][0]))

    annotated = image.copy()
    for index, item in enumerate(found, start=1):
        u, v = item["pixel"]
        cv2.circle(annotated, (int(u), int(v)), 12, (0, 0, 0), 3)
        cv2.putText(annotated, f"{index}", (int(u) - 10, int(v) + 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
        cv2.putText(annotated, f"{index}", (int(u) - 10, int(v) + 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.imwrite(args.image, annotated)
    Path(args.output).write_text(json.dumps(found, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    print(f"检出 {len(found)} 块")
    for index, item in enumerate(found, start=1):
        x, y, z = item["camera_xyz"]
        print(f"  {index:02d} {item['color']:6s} px=({item['pixel'][0]:6.1f},{item['pixel'][1]:6.1f}) "
              f"cam=({x:+.3f},{y:+.3f},{z:+.3f}) 面积 {item['area']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
