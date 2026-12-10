from __future__ import annotations

import argparse
import time

import numpy as np

RANGES = {
    "红/品红": [(150, 180), (0, 8)],
    "黄": [(18, 38)],
    "绿": [(39, 85)],
    "浅蓝": [(86, 130)],
}


def classify(hue: np.ndarray) -> dict[str, np.ndarray]:
    masks: dict[str, np.ndarray] = {}
    for name, spans in RANGES.items():
        mask = np.zeros_like(hue, dtype=bool)
        for low, high in spans:
            mask |= (hue >= low) & (hue <= high)
        masks[name] = mask
    return masks


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="方块颜色盘点（HSV 粗分类 + 连通域）")
    parser.add_argument("--topic", default="/camera/color/image_raw")
    parser.add_argument("--min-area", type=int, default=4000)
    parser.add_argument("--timeout", type=float, default=12.0)
    args = parser.parse_args(argv)

    import cv2
    import rclpy
    from sensor_msgs.msg import Image

    store: dict[str, object] = {}

    def on_image(message: Image) -> None:
        if "image" not in store:
            store["image"] = message

    rclpy.init(args=None)
    node = rclpy.create_node("pyramid_inventory")
    node.create_subscription(Image, args.topic, on_image, 5)
    deadline = time.time() + args.timeout
    while time.time() < deadline and "image" not in store:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if "image" not in store:
        print("超时：没有图像")
        return 1

    message = store["image"]
    buffer = np.frombuffer(message.data, dtype=np.uint8)
    image = buffer.reshape(message.height, message.width, 3)
    if message.encoding.lower().startswith("rgb"):
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    hue = hsv[:, :, 0].astype(np.int16)
    saturation = hsv[:, :, 1].astype(np.int16)
    value = hsv[:, :, 2].astype(np.int16)
    bright = (saturation > 90) & (value > 70)

    masks = classify(hue)
    kernel = np.ones((7, 7), np.uint8)
    total = 0
    for name, mask in masks.items():
        combined = (mask & bright).astype(np.uint8)
        combined = cv2.morphologyEx(combined, cv2.MORPH_OPEN, kernel)
        combined = cv2.morphologyEx(combined, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
        count, labels, stats, centroids = cv2.connectedComponentsWithStats(combined, connectivity=8)
        blocks = []
        for index in range(1, count):
            area = int(stats[index, cv2.CC_STAT_AREA])
            if area < args.min_area:
                continue
            blocks.append((area, centroids[index]))
        total += len(blocks)
        detail = "、".join(f"({cx:.0f},{cy:.0f}) {area}px" for area, (cx, cy) in blocks)
        print(f"{name:<6} {len(blocks)} 块  {detail}")
    print(f"合计识别 {total} 块（阈值 area≥{args.min_area}px）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
