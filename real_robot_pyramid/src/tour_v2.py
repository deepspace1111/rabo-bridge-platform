from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, append_log

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image


class Snapper:
    def __init__(self, topic: str, out_dir: Path) -> None:
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.latest: list[Image] = []
        rclpy.init(args=None)
        self.node = rclpy.create_node("pyramid_tour_snap")
        self.node.create_subscription(Image, topic, lambda msg: self.latest.append(msg), 5)

    def spin_once(self, seconds: float) -> None:
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def snap(self, name: str) -> bool:
        self.latest.clear()
        deadline = time.time() + 4.0
        while time.time() < deadline and not self.latest:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        if not self.latest:
            print(f"[tour] {name} 取帧超时")
            return False
        message = self.latest[-1]
        channels = 3 if message.encoding.lower().startswith("rgb") else 4
        buffer = np.frombuffer(message.data, dtype=np.uint8)
        image = buffer.reshape(message.height, message.width, channels)[:, :, :3]
        if message.encoding.lower().startswith("rgb"):
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        image = cv2.rotate(image, cv2.ROTATE_180)
        cv2.imwrite(str(self.out_dir / f"{name}.png"), image)
        print(f"[tour] {name} 已存")
        return True

    def close(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description="巡游九个悬停点并在每点取帧")
    parser.add_argument("--points", default=str(HERE / "logs" / "hover_points_v2.json"))
    parser.add_argument("--dt", type=float, default=0.02)
    parser.add_argument("--hold", type=float, default=1.0)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    points = [p for p in json.loads(Path(args.points).read_text(encoding="utf-8"))
              if p["position"][2] > -0.45]
    print(f"[tour] {len(points)} 个悬停点")

    snapper = None
    if args.execute:
        snapper = Snapper("/camera/color/image_raw", HERE / "logs" / "tour")

    arm = Arm("right")
    with arm:
        if args.execute:
            if not arm.robot.enable_arm(arm._enum, True):
                print("[tour] 使能失败")
                return 1
            time.sleep(0.8)
        current = arm.joints()
        for point in points:
            target = [float(v) for v in point["joints"]]
            delta = max(abs(a - b) for a, b in zip(target, current))
            span = min(max(3.0 * delta, 1.8), 4.5)
            print(f"[tour] 去 {point['index']:02d} 关节差 {delta:.3f} rad 用时 {span:.1f} s")
            if not args.execute:
                current = target
                continue
            frames = max(int(span / args.dt), 1)
            for index in range(frames):
                ratio = (index + 1) / frames
                arm.robot.joint_follow(
                    arm._enum, [a + (b - a) * ratio for a, b in zip(current, target)]
                )
                time.sleep(args.dt)
            hold = int(args.hold / args.dt)
            for _ in range(hold):
                arm.robot.joint_follow(arm._enum, target)
                time.sleep(args.dt)
            position, euler = arm.pose()
            print(f"[tour] {point['index']:02d} pos=({position[0]:+.3f},{position[1]:+.3f},"
                  f"{position[2]:+.3f}) euler=({euler[0]:+.2f},{euler[1]:+.2f},{euler[2]:+.2f})")
            snapper.snap(f"p{point['index']:02d}")
            append_log("tour.jsonl", {"index": point["index"], "position": position,
                                      "euler": euler, "at": time.time()})
            current = target
    if snapper:
        snapper.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
