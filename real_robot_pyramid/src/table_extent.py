from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np


def to_array(message) -> np.ndarray:
    dtype = np.uint16 if "16" in message.encoding else np.uint8
    channels = 1
    for token in ("rgb", "bgr", "rgba", "bgra"):
        if message.encoding.lower().startswith(token):
            channels = len(token)
    buffer = np.frombuffer(message.data, dtype=dtype)
    return buffer.reshape(message.height, message.width, channels)[:, :, 0]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="用深度图估计相机看到的工作台范围（相机坐标系）")
    parser.add_argument("--depth-topic", default="/camera/depth/image_raw")
    parser.add_argument("--info-topic", default="/camera/depth/camera_info")
    parser.add_argument("--timeout", type=float, default=15.0)
    parser.add_argument("--save", default="")
    args = parser.parse_args(argv)

    import rclpy
    from sensor_msgs.msg import CameraInfo, Image

    store: dict[str, object] = {}

    def on_depth(message: Image) -> None:
        store.setdefault("depth", message)

    def on_info(message: CameraInfo) -> None:
        store.setdefault("info", message)

    rclpy.init(args=None)
    node = rclpy.create_node("pyramid_table_extent")
    node.create_subscription(Image, args.depth_topic, on_depth, 10)
    node.create_subscription(CameraInfo, args.info_topic, on_info, 10)
    deadline = time.time() + args.timeout
    while time.time() < deadline and not {"depth", "info"} <= store.keys():
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()

    if not {"depth", "info"} <= store.keys():
        print("超时：没有同时收到深度图与相机内参")
        return 1

    info = store["info"]
    depth = to_array(store["depth"]).astype(np.float64)
    height, width = depth.shape
    fx, fy = float(info.k[0]), float(info.k[4])
    cx, cy = float(info.k[2]), float(info.k[5])

    valid = depth > 0
    if valid.sum() < 1000:
        print("深度图有效像素过少")
        return 1
    scale_guess = float(np.median(depth[valid]))
    unit = 0.001 if scale_guess > 50.0 else 1.0
    z = depth * unit

    rows, cols = np.nonzero(valid)
    sample = np.random.default_rng(0).choice(rows.size, size=min(60000, rows.size), replace=False)
    v = rows[sample]
    u = cols[sample]
    zz = z[v, u]
    points = np.stack([(u - cx) / fx * zz, (v - cy) / fy * zz, zz], axis=1)

    keep = points[:, 2] < 1.5
    points = points[keep]
    if points.shape[0] < 500:
        print("近距离点过少")
        return 1

    centroid = points.mean(axis=0)
    centered = points - centroid
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    normal = vh[-1]
    if normal[2] > 0:
        normal = -normal
    distance = float(centroid @ normal)

    for _ in range(3):
        residual = points @ normal - distance
        inlier = np.abs(residual) < 0.012
        if inlier.sum() < 500:
            break
        subset = points[inlier]
        centroid = subset.mean(axis=0)
        centered = subset - centroid
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        normal = vh[-1]
        if normal[2] > 0:
            normal = -normal
        distance = float(centroid @ normal)

    residual = points @ normal - distance
    plane = points[np.abs(residual) < 0.012]
    basis_x = np.array([1.0, 0.0, 0.0]) - normal * normal[0]
    basis_x /= np.linalg.norm(basis_x)
    basis_y = np.cross(normal, basis_x)

    local = plane - centroid
    ax = local @ basis_x
    ay = local @ basis_y
    lo_x, hi_x = np.percentile(ax, [1, 99])
    lo_y, hi_y = np.percentile(ay, [1, 99])

    print(f"内参 fx={fx:.1f} fy={fy:.1f} cx={cx:.1f} cy={cy:.1f}  ({width}x{height})")
    print(f"深度单位推测 1 单位 = {unit * 1000:.0f} mm，中位深度 {scale_guess:.0f} → {np.median(z[valid]):.3f} m")
    print(f"台面平面 法向(相机系) = ({normal[0]:+.3f}, {normal[1]:+.3f}, {normal[2]:+.3f})，距离 {distance:.3f} m")
    print(f"相机到台面 垂直距离 ≈ {abs(distance):.3f} m")
    print(f"可见台面范围  横向 {hi_x - lo_x:.0f} cm × 纵向 {hi_y - lo_y:.0f} cm（内点 {plane.shape[0]} 点）")
    print(f"  横向 [{lo_x * 100:+.0f}, {hi_x * 100:+.0f}] cm，纵向 [{lo_y * 100:+.0f}, {hi_y * 100:+.0f}] cm（相对台面内点质心）")
    print(f"台面占有效深度像素比例 {plane.shape[0] / max(rows.size, 1) * 100:.0f}%")

    if args.save:
        target = Path(args.save)
        target.parent.mkdir(parents=True, exist_ok=True)
        np.save(target, plane)
        print(f"台面点云已保存 {target}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
