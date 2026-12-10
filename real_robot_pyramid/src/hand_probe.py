from __future__ import annotations

import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm


def snap(name: str) -> None:
    import cv2
    import numpy as np
    import rclpy
    from sensor_msgs.msg import Image

    captured: list[object] = []

    def handle(message: Image) -> None:
        if not captured:
            captured.append(message)

    rclpy.init(args=None)
    node = rclpy.create_node("hand_probe_snap")
    node.create_subscription(Image, "/camera/color/image_raw", handle, 10)
    deadline = time.time() + 12
    try:
        while time.time() < deadline and not captured:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not captured:
        print(f"[probe] 取帧失败 {name}")
        return
    message = captured[0]
    image = np.frombuffer(message.data, dtype=np.uint8).reshape(
        message.height, message.width, 3)[:, :, :3].copy()
    cv2.imwrite(str(HERE / "logs" / f"{name}.png"), cv2.cvtColor(image, cv2.COLOR_RGB2BGR))


def main() -> int:
    target = [102, 18, 0, 0, 0, 0]
    arm = Arm("right")
    with arm:
        arm.hand_set("speed", [50] * 6, execute=True)
        arm.hand_set("effort", [60] * 6, execute=True)
        arm.hand_set("position", target, execute=True)
        time.sleep(2.0)
        snap("probeA_connected")
        print("[probe] A 段：连接中已成拳，照片 probeA_connected.png")
    time.sleep(4.0)
    with arm:
        snap("probeB_reconnected")
        print("[probe] B 段：断开重连后照片 probeB_reconnected.png")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
