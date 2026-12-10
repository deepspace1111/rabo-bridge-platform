from __future__ import annotations

import argparse
import time

import numpy as np


def to_depth_array(message) -> np.ndarray:
    if "16" in message.encoding:
        buffer = np.frombuffer(message.data, dtype=np.uint16)
    else:
        buffer = np.frombuffer(message.data, dtype=np.uint8)
    return buffer.reshape(message.height, message.width).astype(np.float64)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="按像素点读深度并反投影到相机系，打印真实距离")
    parser.add_argument("--points", required=True, help="upright 图像坐标，分号分隔，例如 80,160;460,160")
    parser.add_argument("--flip", action="store_true", help="输入为翻转 180 度后的正立图坐标")
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args(argv)

    import rclpy
    from sensor_msgs.msg import CameraInfo, Image

    store: dict[str, object] = {}
    rclpy.init(args=None)
    node = rclpy.create_node("pyramid_measure")
    node.create_subscription(Image, "/camera/depth/image_raw", lambda m: store.setdefault("depth", m), 10)
    node.create_subscription(
        CameraInfo, "/camera/depth/camera_info", lambda m: store.setdefault("info", m), 10
    )
    deadline = time.time() + args.timeout
    while time.time() < deadline and not {"depth", "info"} <= store.keys():
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if not {"depth", "info"} <= store.keys():
        print("超时：未取到深度或内参")
        return 1

    info = store["info"]
    depth = to_depth_array(store["depth"])
    height, width = depth.shape
    fx, fy = float(info.k[0]), float(info.k[4])
    cx, cy = float(info.k[2]), float(info.k[5])
    unit = 0.001 if np.median(depth[depth > 0]) > 50 else 1.0

    coords = []
    for chunk in args.points.split(";"):
        u_text, v_text = chunk.split(",")
        coords.append((float(u_text), float(v_text)))

    points = []
    for u_in, v_in in coords:
        u = (width - 1 - u_in) if args.flip else u_in
        v = (height - 1 - v_in) if args.flip else v_in
        window = depth[max(0, int(v) - 3) : int(v) + 4, max(0, int(u) - 3) : int(u) + 4]
        values = window[window > 0]
        if values.size == 0:
            print(f"({u_in:.0f},{v_in:.0f}) → 无有效深度")
            points.append(None)
            continue
        z = float(np.median(values)) * unit
        x = (u - cx) / fx * z
        y = (v - cy) / fy * z
        points.append(np.array([x, y, z]))
        print(f"({u_in:.0f},{v_in:.0f}) → 3D ({x:+.3f}, {y:+.3f}, {z:+.3f}) m  depth {z * 100:.1f} cm")

    print("--- 相邻点距离 ---")
    for index in range(len(points) - 1):
        if points[index] is None or points[index + 1] is None:
            continue
        distance = float(np.linalg.norm(points[index] - points[index + 1])) * 100
        print(f"P{index}→P{index + 1}: {distance:.1f} cm")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
