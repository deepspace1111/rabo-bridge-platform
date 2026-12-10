from __future__ import annotations

import json
import os
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, LOG_ROOT

COMMAND = LOG_ROOT / "robotd_cmd.json"
STATUS = LOG_ROOT / "robotd_status.json"
LOG = LOG_ROOT / "robotd.jsonl"


def write(path: Path, data: dict) -> None:
    temporary = path.with_suffix(".tmp")
    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False)
    os.replace(temporary, path)


def note(record: dict) -> None:
    with LOG.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def snap(name: str) -> str:
    import cv2
    import numpy as np
    import rclpy
    from sensor_msgs.msg import Image

    captured: list[object] = []

    def handle(message: Image) -> None:
        if not captured:
            captured.append(message)

    rclpy.init(args=None)
    node = rclpy.create_node("robotd_snap")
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
    path = LOG_ROOT / f"cam_{name}.png"
    cv2.imwrite(str(path), upright)
    return str(path)


def blend(arm: Arm, target: list[float], seconds: float) -> float:
    start = arm.joints()
    frames = max(int(seconds / 0.02), 1)
    for index in range(frames):
        ratio = (index + 1) / frames
        arm.robot.joint_follow(arm._enum, [a + (b - a) * ratio for a, b in zip(start, target)])
        time.sleep(0.02)
    time.sleep(0.25)
    return max(abs(a - b) for a, b in zip(target, arm.joints()))


def solve(arm: Arm, position: tuple[float, float, float], euler: tuple[float, float, float]) -> list[float] | None:
    solved = arm.robot.compute_inverse_kinematics(
        arm._enum, arm._position(*position), arm._euler(*euler), arm.joints())
    if solved is None:
        return None
    return [float(v) for v in solved]


def main() -> int:
    arm = Arm("right")
    arm.connect()
    arm.robot.enable_arm(arm._enum, True)
    write(STATUS, {"state": "ready", "pid": os.getpid(), "at": time.time()})
    note({"at": time.time(), "event": "start", "pid": os.getpid()})
    last_stamp = 0.0
    quit_now = False
    try:
        while not quit_now:
            if not COMMAND.exists():
                time.sleep(0.05)
                continue
            stamp = COMMAND.stat().st_mtime
            if stamp == last_stamp:
                time.sleep(0.05)
                continue
            last_stamp = stamp
            try:
                command = json.loads(COMMAND.read_text(encoding="utf-8"))
            except Exception:
                continue
            op = command.get("op", "")
            result: dict = {"op": op, "seq": command.get("seq"), "ok": True}
            try:
                if op == "rel":
                    position, euler = arm.pose()
                    target = (
                        position[0] + command.get("dx", 0.0),
                        position[1] + command.get("dy", 0.0),
                        position[2] + command.get("dz", 0.0),
                    )
                    solved = solve(arm, target, euler)
                    if solved is None:
                        result = {"op": op, "ok": False, "error": "逆解失败", "target": target}
                    else:
                        jump = max(abs(a - b) for a, b in zip(solved, arm.joints()))
                        if jump > command.get("limit", 0.45):
                            result = {"op": op, "ok": False, "error": f"关节跳变 {jump:.3f}"}
                        else:
                            lag = blend(arm, solved, command.get("seconds", 1.6))
                            result.update({"target": target, "jump": jump, "lag": lag})
                elif op == "pose":
                    position, euler = arm.pose()
                    target = (
                        command.get("x", position[0]),
                        command.get("y", position[1]),
                        command.get("z", position[2]),
                    )
                    angles = command.get("euler") or euler
                    solved = solve(arm, target, tuple(angles))
                    if solved is None:
                        result = {"op": op, "ok": False, "error": "逆解失败", "target": target}
                    else:
                        jump = max(abs(a - b) for a, b in zip(solved, arm.joints()))
                        if jump > command.get("limit", 0.45):
                            result = {"op": op, "ok": False, "error": f"关节跳变 {jump:.3f}"}
                        else:
                            lag = blend(arm, solved, command.get("seconds", 1.8))
                            result.update({"target": target, "jump": jump, "lag": lag})
                elif op == "joints":
                    values = [float(v) for v in command["values"]]
                    jump = max(abs(a - b) for a, b in zip(values, arm.joints()))
                    if jump > command.get("limit", 0.9):
                        result = {"op": op, "ok": False, "error": f"关节跳变 {jump:.3f}"}
                    else:
                        blend(arm, values, command.get("seconds", 2.0))
                        result.update({"jump": jump})
                elif op == "hand":
                    values = [int(v) for v in command["values"]]
                    arm.hand_set("speed", command.get("speed", [50] * 6), execute=True)
                    arm.hand_set("effort", command.get("effort", [65] * 6), execute=True)
                    arm.hand_set("position", values, execute=True)
                    time.sleep(command.get("settle", 1.5))
                    result.update({"values": values})
                elif op == "snap":
                    result["path"] = snap(command.get("name", "shot"))
                elif op == "state":
                    pass
                elif op == "enable":
                    arm.robot.enable_arm(arm._enum, True)
                elif op == "hold":
                    time.sleep(float(command.get("seconds", 1.0)))
                elif op == "quit":
                    quit_now = True
                else:
                    result = {"op": op, "ok": False, "error": "未知指令"}
                position, euler = arm.pose()
                result.update({
                    "position": [round(v, 4) for v in position],
                    "euler": [round(v, 4) for v in euler],
                    "joints": [round(v, 4) for v in arm.joints()],
                    "at": time.time(),
                })
            except Exception as error:
                result = {"op": op, "ok": False, "error": f"{type(error).__name__}: {error}",
                          "trace": traceback.format_exc(limit=2)}
            write(STATUS, result)
            note(result)
    finally:
        try:
            arm.disconnect()
        except Exception:
            pass
        write(STATUS, {"state": "closed", "at": time.time()})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
