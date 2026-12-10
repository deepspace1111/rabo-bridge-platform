from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ctl import hand, load_points, send, snap

GRASP = [120, 55, 30, 0, 0, 0]
RELEASE = [170, 100, 225, 0, 0, 0]
PRE = [250, 240, 245, 0, 0, 0]
LIFT_STEP = 0.020
LIFT_MAX = 14
RETRACT = 0.150


def log(text: str) -> None:
    print(f"[{datetime.now():%H:%M:%S}] {text}", flush=True)


def pose_of(status: dict) -> list[float]:
    return status.get("position") or [0.0, 0.0, 0.0]


def go_grab(point: dict) -> dict:
    x, y, z = point["position"]
    status = send({"op": "pose", "x": x, "y": y, "z": z + 0.200, "euler": point["euler"],
                   "seconds": 3.0, "limit": 2.4})
    if status.get("ok"):
        status = send({"op": "pose", "x": x, "y": y, "z": z, "euler": point["euler"],
                       "seconds": 2.4, "limit": 1.2})
        if status.get("ok"):
            return status
    joints = point.get("joints") or []
    if len(joints) == 7:
        log("改用录制关节回放")
        return send({"op": "joints", "values": joints, "seconds": 2.6, "limit": 2.4})
    return status


def lift_high() -> float:
    top = pose_of(send({"op": "state"}))[2]
    for _ in range(LIFT_MAX):
        status = send({"op": "rel", "dz": LIFT_STEP, "seconds": 0.9, "limit": 1.3})
        if not status.get("ok"):
            break
        top = pose_of(status)[2]
    return top


def traverse(point: dict, ceil: float) -> dict:
    x, y, z = point["position"]
    status = {}
    offset = 0.0
    while offset <= max(ceil - z, 0.0) + 0.001:
        target = min(ceil - offset, ceil)
        status = send({"op": "pose", "x": x, "y": y, "z": target, "euler": point["euler"],
                       "seconds": 2.8, "limit": 1.3})
        if status.get("ok"):
            return status
        offset += 0.020
        if target <= z + 0.005:
            break
    return {"ok": False, "error": "转场失败"}


def run_pair(index: int, grab: dict, place: dict, execute: bool) -> bool:
    log(f"--- 第 {index + 1} 组：{grab['id']} → {place['id']}（{place.get('color', '未标')}）")
    log(f"抓取 {grab['position']}  放置 {place['position']}")
    if not execute:
        return True

    status = go_grab(grab)
    if not status.get("ok"):
        log(f"到位失败：{status.get('error')}  实际 {pose_of(status)}")
        return False
    log(f"到位 {pose_of(status)}")

    hand(GRASP, 35, 60)
    log("合手")

    top = lift_high()
    log(f"抬升到 z={top:.3f}")

    status = traverse(place, top)
    if not status.get("ok"):
        log(f"转场失败：{status.get('error')}")
        return False
    log(f"到塔位上方 {pose_of(status)}")

    status = send({"op": "pose", "x": place["position"][0], "y": place["position"][1],
                   "z": place["position"][2], "euler": place["euler"],
                   "seconds": 2.2, "limit": 1.3})
    if not status.get("ok"):
        log(f"下放失败：{status.get('error')}")
        return False
    log(f"下放到 {pose_of(status)}")

    hand(RELEASE, 25, 40)
    log("松手")
    send({"op": "rel", "dz": RETRACT / 2, "seconds": 1.4, "limit": 1.3})
    send({"op": "rel", "dz": RETRACT / 2, "seconds": 1.4, "limit": 1.3})
    hand(PRE, 40, 60)
    log(f"撤离到 {pose_of(send({'op': 'state'}))}")
    snap("live")
    return True


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--only", type=int, default=0, help="只跑前 N 组")
    parser.add_argument("--start", type=int, default=1, help="从第几组开始（1 起）")
    args = parser.parse_args()

    data = load_points()
    grabs = sorted(data["grabs"], key=lambda item: item.get("at", ""))
    places = sorted(data["places"], key=lambda item: item.get("at", ""))
    pairs = list(zip(grabs, places))
    log(f"共 {len(pairs)} 组")
    executed = 0
    for index, (grab, place) in enumerate(pairs):
        if index + 1 < args.start:
            continue
        if args.only and executed >= args.only:
            break
        if not run_pair(index, grab, place, args.execute):
            log("中止")
            return 1
        executed += 1
    log("完成")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
