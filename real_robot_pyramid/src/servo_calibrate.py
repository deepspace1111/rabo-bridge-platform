from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

import rclpy
from sensor_msgs.msg import Image


class Camera:
    def __init__(self) -> None:
        self.latest: list = []
        rclpy.init(args=None)
        self.node = rclpy.create_node("pyramid_servo_cam")
        self.node.create_subscription(Image, "/camera/color/image_raw", self._store, 5)
        self.node.create_subscription(Image, "/camera/depth/image_raw", self._dstore, 5)
        self.depth: list = []

    def _store(self, message) -> None:
        self.latest.append(message)

    def _dstore(self, message) -> None:
        self.depth.append(message)

    def spin(self, seconds: float) -> None:
        deadline = time.time() + seconds
        while time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.03)

    def grab(self) -> np.ndarray:
        self.latest.clear()
        deadline = time.time() + 4.0
        while time.time() < deadline and not self.latest:
            rclpy.spin_once(self.node, timeout_sec=0.03)
        message = self.latest[-1]
        channels = 3 if message.encoding.lower().startswith("rgb") else 4
        buffer = np.frombuffer(message.data, dtype=np.uint8)
        image = buffer.reshape(message.height, message.width, channels)[:, :, :3].copy()
        if message.encoding.lower().startswith("rgb"):
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        return cv2.rotate(image, cv2.ROTATE_180)

    def depth_map(self) -> np.ndarray:
        self.depth.clear()
        deadline = time.time() + 4.0
        while time.time() < deadline and not self.depth:
            rclpy.spin_once(self.node, timeout_sec=0.03)
        message = self.depth[-1]
        buffer = np.frombuffer(message.data, dtype=np.uint16)
        data = buffer.reshape(message.height, message.width).astype(np.float32)
        return cv2.rotate(data, cv2.ROTATE_180)

    def close(self) -> None:
        self.node.destroy_node()
        rclpy.shutdown()


def goto(arm: Arm, x: float, y: float, z: float, seconds: float = 2.2) -> bool:
    target = arm.robot.compute_inverse_kinematics(
        arm._enum, arm._position(x, y, z), arm._euler(0.0, 0.0, 0.0), arm.joints())
    if target is None:
        print(f"[servo] ({x:+.3f},{y:+.3f},{z:+.3f}) 逆解失败")
        return False
    start = arm.joints()
    frames = int(seconds / 0.02)
    for index in range(frames):
        ratio = (index + 1) / frames
        arm.robot.joint_follow(arm._enum, [a + (b - a) * ratio for a, b in zip(start, target)])
        time.sleep(0.02)
    time.sleep(0.3)
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--park", action="store_true")
    args = parser.parse_args()

    camera = Camera()
    arm = Arm("right")
    out = HERE / "logs"
    with arm:
        arm.robot.enable_arm(arm._enum, True)
        time.sleep(0.8)
        print("[servo] 当前 " + " ".join(f"{v:+.3f}" for v in arm.pose()[0]))
        sequence = [
            ("bg", -0.28, -0.22, -0.45),
            ("p0", 0.10, -0.34, -0.32),
            ("px", 0.16, -0.34, -0.32),
            ("py", 0.10, -0.28, -0.32),
        ]
        shots = []
        for name, x, y, z in sequence:
            if not goto(arm, x, y, z):
                return 1
            pose = arm.pose()[0]
            image = camera.grab()
            cv2.imwrite(str(out / f"servo_{name}.png"), image)
            shots.append((name, pose, image))
            print(f"[servo] {name} 到位 pos=({pose[0]:+.3f},{pose[1]:+.3f},{pose[2]:+.3f})")
        background = shots[0][2].astype(np.int16)
        for name, pose, image in shots[1:]:
            diff = np.abs(image.astype(np.int16) - background).sum(axis=2)
            mask = (diff > 60).astype(np.uint8) * 255
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((13, 13), np.uint8))
            count, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, 8)
            if count <= 1:
                print(f"[servo] {name} 没有检测到机械手")
                continue
            best = max(range(1, count), key=lambda i: stats[i, cv2.CC_STAT_AREA])
            area = int(stats[best, cv2.CC_STAT_AREA])
            u, v = centroids[best]
            x0, y0 = stats[best, cv2.CC_STAT_LEFT], stats[best, cv2.CC_STAT_TOP]
            w, h = stats[best, cv2.CC_STAT_WIDTH], stats[best, cv2.CC_STAT_HEIGHT]
            print(f"[servo] {name} 机械手质心=({u:.1f},{v:.1f}) bbox=({x0},{y0},{w},{h}) 面积={area}")
            overlay = image.copy()
            cv2.rectangle(overlay, (x0, y0), (x0 + w, y0 + h), (0, 255, 0), 2)
            cv2.circle(overlay, (int(u), int(v)), 6, (0, 0, 255), -1)
            cv2.imwrite(str(out / f"servo_{name}_blob.png"), overlay)
        camera.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
