from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import CONFIG_ROOT, Arm, append_log, load_json, show_pose

WAYPOINTS = CONFIG_ROOT / "waypoints.json"
TASK = CONFIG_ROOT / "task.json"


def load_task() -> dict[str, Any]:
    return load_json(TASK)


def load_point(name: str, side: str, task: dict[str, Any] | None = None) -> dict[str, Any]:
    points = load_json(WAYPOINTS).get("points", {})
    if name not in points:
        raise KeyError(f"waypoints.json 里没有点位 {name}")
    record = points[name]
    if record.get("arm") != side:
        raise ValueError(f"点位 {name} 属于 {record.get('arm')} 臂，当前是 {side} 臂")
    if record.get("tool") not in (None, "Arm_Tip"):
        raise ValueError(f"点位 {name} 记录于工具坐标系 {record.get('tool')}，不是 Arm_Tip")
    return record


def descend(record: dict[str, Any], dz: float) -> list[float]:
    position = record["position_m"]
    return [position[0], position[1], position[2] + dz]


def pick(
    arm: Arm,
    hover_name: str,
    task: dict[str, Any],
    *,
    execute: bool,
    grasp: str = "grasp",
    depth_m: float | None = None,
) -> dict[str, Any]:
    record = load_point(hover_name, arm.side, task)
    hover = record["position_m"]
    euler = record["euler_rad"]
    down = [hover[0], hover[1], hover[2] + (depth_m if depth_m is not None else task["approach_down_dz_m"])]
    travel = task["travel_speed_m_s"]
    approach = task["approach_speed_m_s"]
    print(f"== pick {hover_name} ==")
    arm.move_pose(hover, euler, speed=travel, accel=travel, execute=execute)
    arm.move_pose(down, euler, speed=approach, accel=approach, linear=True, execute=execute)
    if execute:
        arm.hand_preset(grasp, execute=True)
        time.sleep(task["settle_s"])
    else:
        print(f"  [hand] 闭合到预设 {grasp}")
    arm.move_pose(hover, euler, speed=approach, accel=approach, linear=True, execute=execute)
    result = {"kind": "pick", "point": hover_name, "down": down, "grasp": grasp, "execute": execute}
    print(f"  pick 完成程度：{'已执行' if execute else 'dry-run'}")
    append_log("sequence.jsonl", {**result, "arm": arm.side, "at": time.time()})
    return result


def place(
    arm: Arm,
    hover_name: str,
    task: dict[str, Any],
    *,
    execute: bool,
    depth_m: float | None = None,
    release: str = "open",
) -> dict[str, Any]:
    record = load_point(hover_name, arm.side, task)
    hover = record["position_m"]
    euler = record["euler_rad"]
    down = [hover[0], hover[1], hover[2] + (depth_m if depth_m is not None else task["approach_down_dz_m"])]
    travel = task["travel_speed_m_s"]
    approach = task["approach_speed_m_s"]
    print(f"== place {hover_name} ==")
    arm.move_pose(hover, euler, speed=travel, accel=travel, execute=execute)
    arm.move_pose(down, euler, speed=approach, accel=approach, linear=True, execute=execute)
    if execute:
        arm.hand_preset(release, execute=True)
        time.sleep(task["release_settle_s"])
    else:
        print(f"  [hand] 张开到预设 {release}")
    arm.move_pose(hover, euler, speed=approach, accel=approach, linear=True, execute=execute)
    result = {"kind": "place", "point": hover_name, "down": down, "release": release, "execute": execute}
    print(f"  place 完成程度：{'已执行' if execute else 'dry-run'}")
    append_log("sequence.jsonl", {**result, "arm": arm.side, "at": time.time()})
    return result


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="pick/place 原语；默认 dry-run")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--controller-ip", default="192.168.10.21")
    parser.add_argument("--point", required=True, help="示教点位名（上方悬停点）")
    parser.add_argument("--depth", type=float, help="覆盖 task.json 的下沉量（米，负值向下）")
    parser.add_argument("--execute", action="store_true")
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--pick", action="store_true")
    action.add_argument("--place", action="store_true")
    args = parser.parse_args(argv)

    try:
        task = load_task()
        with Arm(args.arm, args.controller_ip) as arm:
            if args.pick:
                pick(arm, args.point, task, execute=args.execute, depth_m=args.depth)
            else:
                place(arm, args.point, task, execute=args.execute, depth_m=args.depth)
        return 0
    except (RuntimeError, ValueError, KeyError, FileNotFoundError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
