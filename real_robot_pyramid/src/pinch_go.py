from __future__ import annotations

import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm


def snap(tag: str) -> str:
    import cv2
    import numpy as np
    import rclpy
    from sensor_msgs.msg import Image

    captured: list[object] = []

    def handle(message: Image) -> None:
        if not captured:
            captured.append(message)

    rclpy.init(args=None)
    node = rclpy.create_node("pinch_snap")
    node.create_subscription(Image, "/camera/color/image_raw", handle, 10)
    deadline = time.time() + 12
    try:
        while time.time() < deadline and not captured:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not captured:
        return ""
    message = captured[0]
    image = np.frombuffer(message.data, dtype=np.uint8).reshape(
        message.height, message.width, 3)[:, :, :3].copy()
    upright = cv2.rotate(image, cv2.ROTATE_180)
    path = HERE / "logs" / f"pinch_{tag}.png"
    cv2.imwrite(str(path), upright)
    return str(path)


def main() -> int:
    values = [int(v) for v in sys.argv[1:7]]
    arm = Arm("right")
    with arm:
        before = snap("before")
        print(f"[pinch] 合拢前 {before}")
        arm.hand_set("speed", [45] * 6, execute=True)
        arm.hand_set("effort", [65] * 6, execute=True)
        arm.hand_set("position", values, execute=True)
        time.sleep(2.0)
        after = snap("after")
        print(f"[pinch] 合拢后 {after}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
