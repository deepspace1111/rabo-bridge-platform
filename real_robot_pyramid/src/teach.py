from __future__ import annotations

import argparse
import datetime
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import CONFIG_ROOT, Arm, dump_json, load_json, show_pose

WAYPOINTS = CONFIG_ROOT / "waypoints.json"


def load_points() -> dict[str, dict]:
    data = load_json(WAYPOINTS, default={"points": {}})
    points = data.get("points")
    if not isinstance(points, dict):
        raise ValueError("waypoints.json 结构应为 {\"points\": {...}}")
    return points


def save_points(points: dict[str, dict]) -> None:
    dump_json(WAYPOINTS, {"points": dict(sorted(points.items()))})


def add_point(args: argparse.Namespace) -> int:
    points = load_points()
    with Arm(args.arm, args.controller_ip) as arm:
        joints, temperatures = arm.arm_state()
        position, euler = arm.pose()
        record = {
            "arm": args.arm,
            "kind": args.kind,
            "position_m": [round(value, 6) for value in position],
            "euler_rad": [round(value, 6) for value in euler],
            "joints_rad": [round(value, 6) for value in joints],
            "max_temperature_c": round(max(temperatures), 1),
            "tool": arm.tool_name(),
            "speed": args.speed,
            "acceleration": args.acceleration,
            "note": args.note or "",
            "recorded_at": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        }
        if args.name in points and not args.force:
            raise RuntimeError(f"点位 {args.name} 已存在，确认覆盖请加 --force")
        points[args.name] = record
    save_points(points)
    print(f"已记录 {args.name}: {show_pose(record['position_m'], record['euler_rad'])}")
    print(f"关节角: " + " ".join(f"{value:+.4f}" for value in record["joints_rad"]))
    if record["tool"] != "Arm_Tip":
        print(f"警告：当前工具坐标系是 {record['tool']}，示教与回放必须一致")
    return 0


def list_points(_args: argparse.Namespace) -> int:
    points = load_points()
    if not points:
        print("waypoints.json 为空")
        return 0
    for name, record in points.items():
        position = record.get("position_m", [0, 0, 0])
        print(
            f"{name:<24} {record.get('arm', '?'):<5} {record.get('kind', '?'):<5} "
            f"pos=({position[0]:+.4f}, {position[1]:+.4f}, {position[2]:+.4f})"
        )
    print(f"共 {len(points)} 个点位")
    return 0


def delete_point(args: argparse.Namespace) -> int:
    points = load_points()
    if args.name not in points:
        raise RuntimeError(f"点位 {args.name} 不存在")
    points.pop(args.name)
    save_points(points)
    print(f"已删除 {args.name}")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="读取当前位姿并写入命名点位，不发送运动")
    parser.add_argument("--controller-ip", default="192.168.10.21")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--speed", type=float, default=0.05)
    parser.add_argument("--acceleration", type=float, default=0.05)
    sub = parser.add_subparsers(dest="command", required=True)

    add = sub.add_parser("add", help="记录当前位姿")
    add.add_argument("--name", required=True)
    add.add_argument("--kind", choices=("pose", "joint"), default="pose")
    add.add_argument("--note", default="")
    add.add_argument("--force", action="store_true")

    sub.add_parser("list", help="列出已记录点位")

    remove = sub.add_parser("delete", help="删除点位")
    remove.add_argument("--name", required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "list":
            return list_points(args)
        if args.command == "delete":
            return delete_point(args)
        return add_point(args)
    except (RuntimeError, ValueError, FileNotFoundError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
