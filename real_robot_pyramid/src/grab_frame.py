from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="从 Gemini2 抓一帧彩色图并保存 PNG")
    parser.add_argument("--topic", default="/camera/color/image_raw")
    parser.add_argument("--output", default="logs/frame.png")
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args(argv)

    import cv2
    import rclpy
    from sensor_msgs.msg import Image

    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    captured: list[object] = []

    def handle(message: Image) -> None:
        if not captured:
            captured.append(message)

    rclpy.init(args=None)
    node = rclpy.create_node("pyramid_grab_frame")
    node.create_subscription(Image, args.topic, handle, 10)
    deadline = time.time() + args.timeout
    try:
        while time.time() < deadline and not captured:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not captured:
        print(f"超时：{args.timeout:.0f} s 内没有收到 {args.topic}", file=sys.stderr)
        return 1

    message = captured[0]
    height, width = message.height, message.width
    channels = 3 if message.encoding.lower().startswith("rgb") else 4
    buffer = np.frombuffer(message.data, dtype=np.uint8)
    expected = height * width * channels
    if buffer.size != expected:
        print(
            f"图像字节数不符：收到 {buffer.size}，期望 {expected}（encoding={message.encoding}）",
            file=sys.stderr,
        )
        return 1
    image = buffer.reshape(height, width, channels)[:, :, :3]
    if message.encoding.lower().startswith("rgb"):
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    cv2.imwrite(str(output), image)
    print(f"已保存 {output}  {width}x{height}  encoding={message.encoding}")
    print(f"frame_id={message.header.frame_id}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
