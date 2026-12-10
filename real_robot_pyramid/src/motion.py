from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Sequence

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

CONFIG_ROOT = HERE / "config"
LOG_ROOT = HERE / "logs"
CONTROLLER_IP = "192.168.10.21"
TEMP_LIMIT_C = 50.0
SPEED_LIMIT = 0.25
ACCEL_LIMIT = 0.25


def load_json(path: Path, default: Any = None) -> Any:
    if not path.exists():
        if default is not None:
            return default
        raise FileNotFoundError(f"缺少配置文件：{path}")
    with path.open("r", encoding="utf-8") as handle:
        return json.load(handle)


def dump_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    with temporary.open("w", encoding="utf-8") as handle:
        json.dump(data, handle, ensure_ascii=False, indent=2)
        handle.write("\n")
    temporary.replace(path)


def append_log(name: str, record: dict[str, Any]) -> None:
    LOG_ROOT.mkdir(parents=True, exist_ok=True)
    path = LOG_ROOT / name
    with path.open("a", encoding="utf-8") as handle:
        handle.write(json.dumps(record, ensure_ascii=False) + "\n")


def check_hand_values(values: Sequence[Any]) -> tuple[int, ...]:
    if isinstance(values, (str, bytes)) or len(values) != 6:
        raise ValueError("手部参数必须是 6 个 0..255 整数")
    result: list[int] = []
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("手部参数必须是 6 个 0..255 整数")
        numeric = float(value)
        if not math.isfinite(numeric) or not numeric.is_integer():
            raise ValueError("手部参数必须是 6 个 0..255 整数")
        integer = int(numeric)
        if not 0 <= integer <= 255:
            raise ValueError("手部参数必须是 6 个 0..255 整数")
        result.append(integer)
    return tuple(result)


def check_rate(value: float, name: str, limit: float) -> float:
    numeric = float(value)
    if not math.isfinite(numeric) or numeric <= 0:
        raise ValueError(f"{name} 必须是正有限数")
    if numeric > limit:
        raise ValueError(f"{name} 超过上限 {limit}")
    return numeric


def parse_triple(text: str, name: str) -> list[float]:
    parts = [item for item in text.replace(" ", "").split(",") if item != ""]
    if len(parts) != 3:
        raise ValueError(f"{name} 需要三个逗号分隔的数值")
    values = [float(item) for item in parts]
    if not all(math.isfinite(item) for item in values):
        raise ValueError(f"{name} 包含非有限数值")
    return values


def show_pose(position: Sequence[float], euler: Sequence[float]) -> str:
    return (
        f"pos=({position[0]:+.4f}, {position[1]:+.4f}, {position[2]:+.4f}) "
        f"euler=({euler[0]:+.4f}, {euler[1]:+.4f}, {euler[2]:+.4f})"
    )


class Arm:
    def __init__(
        self,
        side: str,
        controller_ip: str = CONTROLLER_IP,
        temp_limit_c: float = TEMP_LIMIT_C,
    ) -> None:
        if side not in ("left", "right"):
            raise ValueError("side 必须是 left 或 right")
        from lbot.lbot_robot import LbotArm, LbotEuler, LbotPosition, LbotRobot

        self.side = side
        self.controller_ip = controller_ip
        self.temp_limit_c = temp_limit_c
        self.hand_config = load_json(CONFIG_ROOT / "hand.json")
        self._enum = LbotArm.LEFT_ARM if side == "left" else LbotArm.RIGHT_ARM
        self._position = LbotPosition
        self._euler = LbotEuler
        self.robot = LbotRobot(controller_ip)
        self.connected = False

    def connect(self, timeout: float = 10.0) -> "Arm":
        if not self.robot.connect(timeout=timeout):
            raise RuntimeError(f"无法连接 P7 控制器 {self.controller_ip}")
        time.sleep(0.3)
        self.connected = True
        return self

    def disconnect(self) -> None:
        if self.connected:
            self.robot.disconnect()
            self.connected = False

    def __enter__(self) -> "Arm":
        return self.connect()

    def __exit__(self, *_exc: object) -> None:
        self.disconnect()

    def raw(self) -> dict[str, Any]:
        state = self.robot.get_state_dict()
        if not state or not state.get("timestamp"):
            raise RuntimeError("P7 实时状态无效（时间戳为空），拒绝任何动作")
        return state

    def joints(self) -> list[float]:
        return self.arm_state()[0]

    def temperatures(self) -> list[float]:
        return self.arm_state()[1]

    def arm_state(self) -> tuple[list[float], list[float]]:
        state = self.raw()
        arm = state.get(f"{self.side}_arm") or {}
        joints = list(arm.get("joints") or [])
        temperatures = list(arm.get("temperatures") or [])
        if len(joints) != 7 or len(temperatures) != 7:
            raise RuntimeError("关节角或温度长度不是 7")
        values = [float(item) for item in joints + temperatures]
        if not all(math.isfinite(item) for item in values):
            raise RuntimeError("状态包含非有限数值")
        return values[:7], values[7:]

    def joint_limits(self) -> tuple[list[float], list[float]]:
        ok, first, second = self.robot.get_joint_limit(self._enum)
        if not ok:
            raise RuntimeError(f"读取关节限位失败：{self.robot.get_last_error()}")
        lower = [min(float(a), float(b)) for a, b in zip(first, second)]
        upper = [max(float(a), float(b)) for a, b in zip(first, second)]
        return lower, upper

    def pose(self) -> tuple[list[float], list[float]]:
        result = self.robot.get_cartesian_pose(self._enum)
        if result is None:
            raise RuntimeError(f"读取笛卡尔位姿失败：{self.robot.get_last_error()}")
        position, euler = result
        return [position.x, position.y, position.z], [euler.x, euler.y, euler.z]

    def tool_name(self) -> str | None:
        current = self.robot.get_current_tool_frame(self._enum)
        return None if current is None else str(current[0])

    def preflight(self, where: str = "动作前") -> dict[str, Any]:
        self.raw()
        joints, temperatures = self.arm_state()
        peak = max(temperatures)
        if peak > self.temp_limit_c:
            raise RuntimeError(f"{where}温度 {peak:.1f}°C 超过 {self.temp_limit_c:.0f}°C")
        lower, upper = self.joint_limits()
        tolerance = 2e-3
        violations = [
            f"J{index + 1}={value:+.4f}∉[{lower[index]:+.3f},{upper[index]:+.3f}]"
            for index, value in enumerate(joints)
            if not lower[index] - tolerance <= value <= upper[index] + tolerance
        ]
        if violations:
            print(f"[warn] {where}当前关节已超出软限位：" + "、".join(violations))
        return {
            "joints": joints,
            "temperatures": temperatures,
            "max_temperature_c": peak,
            "out_of_limit": violations,
        }

    def ik(self, position: Sequence[float], euler: Sequence[float]) -> list[float]:
        target_position = self._position(*[float(v) for v in position])
        target_euler = self._euler(*[float(v) for v in euler])
        solution = self.robot.compute_inverse_kinematics(
            self._enum, target_position, target_euler
        )
        if solution is None:
            raise RuntimeError("逆解失败：目标可能超出工作空间")
        return [float(value) for value in solution]

    def fk(self, joints: Sequence[float]) -> tuple[list[float], list[float]]:
        result = self.robot.compute_forward_kinematics(
            self._enum, [float(v) for v in joints]
        )
        if result is None:
            raise RuntimeError("正解失败")
        position, euler = result
        return [position.x, position.y, position.z], [euler.x, euler.y, euler.z]

    def move_pose(
        self,
        position: Sequence[float],
        euler: Sequence[float],
        speed: float = 0.05,
        accel: float = 0.05,
        *,
        linear: bool = False,
        execute: bool = False,
    ) -> dict[str, Any]:
        speed = check_rate(speed, "速度", SPEED_LIMIT)
        accel = check_rate(accel, "加速度", ACCEL_LIMIT)
        current_position, current_euler = self.pose()
        delta = [float(b) - float(a) for a, b in zip(current_position, position)]
        distance = math.sqrt(sum(item * item for item in delta))
        preflight = self.preflight("运动前")
        plan = {
            "arm": self.side,
            "kind": "linear" if linear else "pose",
            "from": {"position": current_position, "euler": current_euler},
            "to": {"position": [float(v) for v in position], "euler": [float(v) for v in euler]},
            "distance_m": distance,
            "speed_m_s": speed,
            "accel_m_s2": accel,
            "max_temperature_c": preflight["max_temperature_c"],
            "execute": execute,
        }
        print(f"[plan] {self.side} {'直线' if linear else '关节插值'} 位移 {distance * 100:.2f} cm")
        print(f"  起点 {show_pose(current_position, current_euler)}")
        print(f"  终点 {show_pose(position, euler)}")
        if distance < 1e-5:
            print("  目标与当前位姿一致，跳过")
            return plan
        if not execute:
            print("  dry-run：未发送运动指令（加 --execute 才执行）")
            return plan
        target = (
            self._position(*[float(v) for v in position]),
            self._euler(*[float(v) for v in euler]),
        )
        if linear:
            ok = self.robot.linear_move_to_pose(
                self._enum, target[0], target[1], speed=speed, accel=accel, block=True
            )
        else:
            ok = self.robot.move_to_pose_target(
                self._enum, target[0], target[1], speed=speed, accel=accel, block=True
            )
        append_log("motion.jsonl", {**plan, "ok": bool(ok), "at": time.time()})
        if not ok:
            self.hand_preset("open", execute=True)
            raise RuntimeError(f"运动失败：{self.robot.get_last_error()}")
        return plan

    def move_joints(
        self,
        joints: Sequence[float],
        speed: float = 0.10,
        accel: float = 0.10,
        *,
        execute: bool = False,
    ) -> dict[str, Any]:
        speed = check_rate(speed, "速度", 20.0)
        accel = check_rate(accel, "加速度", 20.0)
        if len(joints) != 7:
            raise ValueError("关节角必须是 7 个")
        target = [float(v) for v in joints]
        if not all(math.isfinite(value) for value in target):
            raise ValueError("关节角包含非有限数值")
        lower, upper = self.joint_limits()
        current = self.joints()
        for index, value in enumerate(target):
            if abs(value - current[index]) < 1e-4:
                continue
            if not lower[index] - 2e-3 <= value <= upper[index] + 2e-3:
                raise ValueError(f"目标 J{index + 1}={value:+.3f} 超出限位")
        preflight = self.preflight("运动前")
        plan = {
            "arm": self.side,
            "kind": "joint",
            "from": current,
            "to": target,
            "speed_rad_s": speed,
            "accel_rad_s2": accel,
            "max_temperature_c": preflight["max_temperature_c"],
            "execute": execute,
        }
        print("[plan] 关节运动")
        print("  " + " ".join(f"J{i + 1}={v:+.3f}" for i, v in enumerate(current)))
        print("→ " + " ".join(f"J{i + 1}={v:+.3f}" for i, v in enumerate(target)))
        if not execute:
            print("  dry-run：未发送运动指令（加 --execute 才执行）")
            return plan
        ok = self.robot.move_to_joint_target(
            self._enum, target, speed=speed, accel=accel, block=True
        )
        append_log("motion.jsonl", {**plan, "ok": bool(ok), "at": time.time()})
        if not ok:
            raise RuntimeError(f"关节运动失败：{self.robot.get_last_error()}")
        return plan

    def hand_set(
        self, kind: str, values: Sequence[Any], *, execute: bool = False
    ) -> tuple[int, ...]:
        checked = check_hand_values(values)
        setters = {
            "position": self.robot.l6_set_position,
            "speed": self.robot.l6_set_velocity,
            "effort": self.robot.l6_set_effort,
        }
        if kind not in setters:
            raise ValueError("kind 必须是 position、speed 或 effort")
        print(f"[hand] {self.side} {kind} = {list(checked)}")
        if not execute:
            print("  dry-run：未发送手指指令")
            return checked
        self.preflight("手指动作前")
        if not setters[kind](self._enum, list(checked)):
            raise RuntimeError(f"手指指令失败：{self.robot.get_last_error()}")
        append_log(
            "hand.jsonl",
            {"arm": self.side, "kind": kind, "values": list(checked), "at": time.time()},
        )
        return checked

    def hand_preset(self, name: str, *, execute: bool = False) -> tuple[int, ...]:
        presets = self.hand_config.get("presets") or {}
        if name not in presets:
            raise KeyError(f"hand.json 缺少预设 {name}，现有：{sorted(presets)}")
        self.hand_set("speed", self.hand_config["speed"], execute=execute)
        self.hand_set("effort", self.hand_config["effort"], execute=execute)
        return self.hand_set("position", presets[name], execute=execute)

    def grip(
        self,
        values: Sequence[Any],
        *,
        speed: Sequence[Any] | None = None,
        effort: Sequence[Any] | None = None,
        execute: bool = False,
    ) -> tuple[int, ...]:
        self.hand_set("speed", speed or self.hand_config["speed"], execute=execute)
        self.hand_set("effort", effort or self.hand_config["effort"], execute=execute)
        return self.hand_set("position", values, execute=execute)


def report(arm: Arm) -> None:
    joints, temperatures = arm.arm_state()
    position, euler = arm.pose()
    print(f"臂            : {arm.side}")
    print(f"控制器        : {arm.controller_ip}")
    print(f"工具坐标系    : {arm.tool_name()}")
    print("关节角(rad)   : " + " ".join(f"{v:+.4f}" for v in joints))
    print("温度(°C)      : " + " ".join(f"{v:.1f}" for v in temperatures))
    print(f"位姿          : {show_pose(position, euler)}")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="P7 右臂/左臂运动与灵巧手封装")
    parser.add_argument("--controller-ip", default=CONTROLLER_IP)
    sub = parser.add_subparsers(dest="command", required=True)

    check = sub.add_parser("check", help="只读：连接并打印关节、温度、位姿")
    check.add_argument("--arm", choices=("left", "right"), default="right")

    pose = sub.add_parser("solve", help="只读：对目标位姿求逆解")
    pose.add_argument("--arm", choices=("left", "right"), default="right")
    pose.add_argument("--position", required=True, help="x,y,z 单位米")
    pose.add_argument("--euler", required=True, help="roll,pitch,yaw 单位弧度")

    move = sub.add_parser("move", help="笛卡尔运动；默认 dry-run")
    move.add_argument("--arm", choices=("left", "right"), default="right")
    move.add_argument("--position", required=True)
    move.add_argument("--euler", required=True)
    move.add_argument("--speed", type=float, default=0.05)
    move.add_argument("--accel", type=float, default=0.05)
    move.add_argument("--linear", action="store_true")
    move.add_argument("--execute", action="store_true")

    joints = sub.add_parser("joints", help="关节运动；默认 dry-run")
    joints.add_argument("--arm", choices=("left", "right"), default="right")
    joints.add_argument("--target", required=True, help="7 个逗号分隔弧度")
    joints.add_argument("--speed", type=float, default=0.10)
    joints.add_argument("--accel", type=float, default=0.10)
    joints.add_argument("--execute", action="store_true")

    hand = sub.add_parser("hand", help="灵巧手预设；默认 dry-run")
    hand.add_argument("--arm", choices=("left", "right"), default="right")
    hand.add_argument("--preset", default="open")
    hand.add_argument("--execute", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        with Arm(args.arm, args.controller_ip) as arm:
            if args.command == "check":
                report(arm)
                return 0
            if args.command == "solve":
                solution = arm.ik(
                    parse_triple(args.position, "position"),
                    parse_triple(args.euler, "euler"),
                )
                print("逆解(rad) : " + " ".join(f"{v:+.4f}" for v in solution))
                back_position, back_euler = arm.fk(solution)
                print("正解复核  : " + show_pose(back_position, back_euler))
                return 0
            if args.command == "move":
                arm.move_pose(
                    parse_triple(args.position, "position"),
                    parse_triple(args.euler, "euler"),
                    speed=args.speed,
                    accel=args.accel,
                    linear=args.linear,
                    execute=args.execute,
                )
                return 0
            if args.command == "joints":
                target = [float(item) for item in args.target.split(",") if item.strip()]
                arm.move_joints(
                    target, speed=args.speed, accel=args.accel, execute=args.execute
                )
                return 0
            arm.hand_preset(args.preset, execute=args.execute)
            return 0
    except (RuntimeError, ValueError, KeyError, FileNotFoundError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
