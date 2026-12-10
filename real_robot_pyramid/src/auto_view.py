from __future__ import annotations

import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import cv2
import rclpy
from sensor_msgs.msg import Image

from motion import Arm

TOPIC = "/camera/color/image_raw"
MARGIN_PX = 40
MIN_Z = -0.40
MAX_Z = -0.03


class Viewer:
    def __init__(self) -> None:
        self.node = rclpy.create_node("pyramid_auto_view")
        self.latest: np.ndarray | None = None
        self.node.create_subscription(Image, TOPIC, self._handle, 5)

    def _handle(self, message: Image) -> None:
        buffer = np.frombuffer(message.data, dtype=np.uint8)
        image = buffer.reshape(message.height, message.width, 3)
        if message.encoding.lower().startswith("rgb"):
            image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
        self.latest = image

    def grab(self, timeout: float = 6.0) -> np.ndarray:
        self.latest = None
        deadline = time.time() + timeout
        while time.time() < deadline and self.latest is None:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.latest is None:
            raise RuntimeError("相机丢帧")
        return self.latest.copy()


def evaluate(image: np.ndarray) -> tuple[float, dict]:
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    height, width = image.shape[:2]
    saturation = hsv[:, :, 1].astype(np.int16)
    value = hsv[:, :, 2].astype(np.int16)
    hue = hsv[:, :, 0].astype(np.int16)

    cube = ((saturation > 110) & (value > 60)).astype(np.uint8)
    cube = cv2.morphologyEx(cube, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    wood = ((value > 110) & (saturation < 80) & (hue > 8) & (hue < 40)).astype(np.uint8)
    wood = cv2.morphologyEx(wood, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))

    cube_pixels = int(cube.sum())
    wood_pixels = int(wood.sum())
    if cube_pixels < 2000:
        return -1.0, {"wood": wood_pixels, "cube": cube_pixels, "inside": 0, "bbox": None}

    rows = np.nonzero(cube.any(axis=1))[0]
    cols = np.nonzero(cube.any(axis=0))[0]
    top, bottom, left, right = int(rows[0]), int(rows[-1]), int(cols[0]), int(cols[-1])
    inside = int(
        top >= MARGIN_PX
        and left >= MARGIN_PX
        and bottom < height - MARGIN_PX
        and right < width - MARGIN_PX
    )
    centre_penalty = abs((left + right) / 2 - width / 2) * 2.0
    score_value = float(wood_pixels) - centre_penalty
    if not inside:
        score_value -= 200000.0
    info = {
        "wood": wood_pixels,
        "cube": cube_pixels,
        "inside": inside,
        "bbox": (left, top, right, bottom),
    }
    return score_value, info


def describe(score_value: float, info: dict) -> str:
    return (
        f"score={score_value:+.0f} wood={info.get('wood')} cube={info.get('cube')} "
        f"inside={info.get('inside')} bbox={info.get('bbox')}"
    )


def main() -> int:
    rclpy.init(args=None)
    viewer = Viewer()
    with Arm("left") as arm:
        lower, upper = arm.joint_limits()
        current = arm.joints()
        image = viewer.grab()
        current_score, current_info = evaluate(image)
        print(f"[R0] " + describe(current_score, current_info), flush=True)
        print("当前关节 " + " ".join(f"{v:+.3f}" for v in current), flush=True)

        for round_index in range(1, 4):
            candidates: list[list[float]] = []
            for index, delta in ((3, 0.15), (3, -0.15), (5, 0.15), (5, -0.15)):
                target = list(current)
                target[index] += delta
                if not lower[index] + 0.02 <= target[index] <= upper[index] - 0.02:
                    continue
                if index == 3 and not -2.04 <= target[index] <= -1.20:
                    continue
                if index == 5 and not 0.55 <= target[index] <= 1.55:
                    continue
                candidates.append(target)
            if not candidates:
                print("无可用候选，结束搜索")
                break

            best_target = list(current)
            best_score, best_info = current_score, current_info
            for target in candidates:
                try:
                    arm.move_joints(target, speed=0.20, accel=0.20, execute=True)
                except RuntimeError as exc:
                    print(f"  移动失败：{exc}")
                    continue
                time.sleep(0.7)
                position, _ = arm.pose()
                if not MIN_Z <= position[2] <= MAX_Z:
                    print(f"  z={position[2]:+.3f} 越界，回退")
                    arm.move_joints(current, speed=0.20, accel=0.20, execute=True)
                    time.sleep(0.7)
                    continue
                try:
                    frame = viewer.grab()
                except RuntimeError as exc:
                    print(f"  {exc}")
                    continue
                candidate_score, candidate_info = evaluate(frame)
                tag = f"J4={target[3]:+.3f} J6={target[5]:+.3f} z={position[2]:+.3f}"
                print(f"  [R{round_index}] {tag} → " + describe(candidate_score, candidate_info), flush=True)
                if candidate_score > best_score:
                    best_score, best_info, best_target = candidate_score, candidate_info, list(target)
                arm.move_joints(current, speed=0.20, accel=0.20, execute=True)
                time.sleep(0.5)

            if best_score <= current_score + 1.0:
                print(f"第 {round_index} 轮没有更好的姿态，停止")
                break
            arm.move_joints(best_target, speed=0.20, accel=0.20, execute=True)
            time.sleep(0.9)
            current, current_score, current_info = best_target, best_score, best_info
            print(f"[R{round_index} 采纳] " + describe(current_score, current_info), flush=True)
            print("关节 " + " ".join(f"{v:+.4f}" for v in current), flush=True)

        frame = viewer.grab()
        logs = HERE / "logs"
        logs.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(logs / "best_view_raw.png"), frame)
        cv2.imwrite(str(logs / "best_view_upright.png"), cv2.rotate(frame, cv2.ROTATE_180))
        final_score, final_info = evaluate(frame)
        print("最终 " + describe(final_score, final_info))
        print("最终关节 " + " ".join(f"{v:+.4f}" for v in arm.joints()))
        position, euler = arm.pose()
        print(f"最终位姿 pos=({position[0]:+.4f},{position[1]:+.4f},{position[2]:+.4f}) "
              f"euler=({euler[0]:+.4f},{euler[1]:+.4f},{euler[2]:+.4f})")
    viewer.node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
