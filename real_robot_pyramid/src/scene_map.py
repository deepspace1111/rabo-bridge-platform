from __future__ import annotations

import argparse
import time

import numpy as np


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="把深度+彩色转成相机系下的俯视散点图，附带 10cm 网格")
    parser.add_argument("--output", default="logs/scene_map.png")
    parser.add_argument("--max-depth", type=float, default=1.20)
    parser.add_argument("--scale", type=float, default=4.0, help="每厘米像素数")
    args = parser.parse_args(argv)

    import cv2
    import rclpy
    from sensor_msgs.msg import CameraInfo, Image

    store: dict[str, object] = {}
    rclpy.init(args=None)
    node = rclpy.create_node("pyramid_scene_map")
    node.create_subscription(Image, "/camera/depth/image_raw", lambda m: store.setdefault("depth", m), 5)
    node.create_subscription(Image, "/camera/color/image_raw", lambda m: store.setdefault("color", m), 5)
    node.create_subscription(
        CameraInfo, "/camera/depth/camera_info", lambda m: store.setdefault("info", m), 5
    )
    deadline = time.time() + 20.0
    while time.time() < deadline and not {"depth", "color", "info"} <= store.keys():
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if not {"depth", "color", "info"} <= store.keys():
        print("超时：未取到深度/彩色/内参")
        return 1

    info = store["info"]
    depth_raw = store["depth"]
    color_raw = store["color"]
    depth = np.frombuffer(depth_raw.data, dtype=np.uint16).reshape(depth_raw.height, depth_raw.width).astype(np.float64)
    color = np.frombuffer(color_raw.data, dtype=np.uint8).reshape(color_raw.height, color_raw.width, 3)
    if color_raw.encoding.lower().startswith("rgb"):
        color = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
    height, width = depth.shape
    if color.shape[0] != height:
        color = cv2.resize(color, (width, height))
    unit = 0.001 if np.median(depth[depth > 0]) > 50 else 1.0
    fx, fy = float(info.k[0]), float(info.k[4])
    cx, cy = float(info.k[2]), float(info.k[5])

    valid = (depth > 0) & (depth * unit < args.max_depth)
    rows, cols = np.nonzero(valid)
    z = depth[rows, cols] * unit
    points = np.stack(
        [(cols - cx) / fx * z, (rows - cy) / fy * z, z], axis=1
    )
    colors = color[rows, cols]

    rng = np.random.default_rng(1)
    best_count, best_plane = -1, None
    for _ in range(400):
        pick = rng.choice(points.shape[0], size=3, replace=False)
        a, b, c = points[pick]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal = normal / norm
        if abs(normal[2]) < 0.55:
            continue
        offset = -float(normal @ a)
        count = int((np.abs(points @ normal + offset) < 0.015).sum())
        if count > best_count:
            best_count, best_plane = count, (normal, offset)

    normal, offset = best_plane
    if normal[2] > 0:
        normal, offset = -normal, -offset
    inlier = np.abs(points @ normal + offset) < 0.015
    subset = points[inlier]
    centroid = subset.mean(axis=0)
    _, _, vh = np.linalg.svd(subset - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] > 0:
        normal = -normal
    offset = -float(normal @ centroid)
    height_cm = abs(offset) * 100

    basis_x = np.array([1.0, 0.0, 0.0])
    basis_x = basis_x - normal * (normal @ basis_x)
    if np.linalg.norm(basis_x) < 1e-3:
        basis_x = np.array([0.0, 1.0, 0.0]) - normal * normal[1]
    basis_x /= np.linalg.norm(basis_x)
    basis_y = np.cross(normal, basis_x)

    local_x = points @ basis_x
    local_y = points @ basis_y
    local_z = points @ normal + offset

    span = 120.0
    scale = args.scale
    canvas_span = int(span * scale)
    canvas = np.full((canvas_span, canvas_span, 3), 30, dtype=np.uint8)
    center = canvas_span // 2
    px = (center + local_x * 100 * scale * 0.9).astype(int)
    py = (center - local_y * 100 * scale * 0.9).astype(int)
    keep = (px >= 0) & (px < canvas_span) & (py >= 0) & (py < canvas_span)
    canvas[py[keep], px[keep]] = colors[keep]

    for step in range(-60, 61, 10):
        position = int(center + step * scale * 0.9)
        shade = (90, 90, 90) if step % 50 else (140, 140, 140)
        cv2.line(canvas, (position, 0), (position, canvas_span - 1), shade, 1)
        cv2.line(canvas, (0, position), (canvas_span - 1, position), shade, 1)
        cv2.putText(
            canvas, str(step), (position + 2, center + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 200), 1
        )
    table = np.abs(local_z) < 0.015
    if table.any():
        tx = local_x[table]
        ty = local_y[table]
        print(f"台面内点 {int(table.sum())} 个，横向 {np.percentile(tx, 1) * 100:+.0f}~{np.percentile(tx, 99) * 100:+.0f} cm，"
              f"纵向 {np.percentile(ty, 1) * 100:+.0f}~{np.percentile(ty, 99) * 100:+.0f} cm")
        print(f"  即 横向 {(np.percentile(tx, 99) - np.percentile(tx, 1)) * 100:.0f} cm × "
              f"纵向 {(np.percentile(ty, 99) - np.percentile(ty, 1)) * 100:.0f} cm")
    raised = (local_z > 0.02) & (local_z < 0.09)
    if raised.any():
        print(f"高出 2~9cm 的点 {int(raised.sum())} 个（方块顶面/侧面），"
              f"横向 {np.percentile(local_x[raised], 5) * 100:+.0f}~{np.percentile(local_x[raised], 95) * 100:+.0f} cm，"
              f"纵向 {np.percentile(local_y[raised], 5) * 100:+.0f}~{np.percentile(local_y[raised], 95) * 100:+.0f} cm")
    print(f"相机到台面垂直距离 {height_cm:.1f} cm，法向(相机系)=({normal[0]:+.3f},{normal[1]:+.3f},{normal[2]:+.3f})")

    import pathlib

    target = pathlib.Path(args.output)
    target.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(target), canvas)
    print(f"俯视散点已保存 {target}（1 格 = 10 cm）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
