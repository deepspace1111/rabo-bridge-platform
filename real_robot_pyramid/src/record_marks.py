from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from collections import deque
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

RAW = HERE / "logs" / "marks_raw.jsonl"
OUT = HERE / "logs" / "marks.json"


def main() -> int:
    parser = argparse.ArgumentParser(description="被动监听：手拖动时自动捕捉停顿点")
    parser.add_argument("--rate", type=float, default=10.0)
    parser.add_argument("--still", type=float, default=0.006, help="判定静止的位移阈值(米)")
    parser.add_argument("--window", type=float, default=1.2, help="静止窗口(秒)")
    parser.add_argument("--release", type=float, default=0.05, help="离开多远才允许记下一个点")
    parser.add_argument("--duration", type=float, default=900.0)
    parser.add_argument("--target", type=int, default=14)
    args = parser.parse_args()

    period = 1.0 / args.rate
    marks: list[dict] = []
    raw_handle = RAW.open("a", encoding="utf-8")
    arm = Arm("right")
    started = time.time()
    buffer: deque = deque(maxlen=int(args.window * args.rate) + 5)
    armed = False
    anchor: list[float] | None = None
    print(f"[marks] 开始监听，目标 {args.target} 个停顿点（先动一下机械臂开始）", flush=True)
    with arm:
        while time.time() - started < args.duration:
            position, euler = arm.pose()
            joints = arm.joints()
            now = time.time() - started
            if anchor is None:
                anchor = list(position)
            elif not armed and not marks:
                if max(abs(position[i] - anchor[i]) for i in range(3)) > 0.05:
                    armed = True
                    print("[marks] 检测到移动，开始记点", flush=True)
            raw_handle.write(json.dumps({"t": round(now, 3), "position": position,
                                         "euler": euler, "joints": joints}) + "\n")
            raw_handle.flush()
            buffer.append((now, position, euler, joints))

            if marks:
                last = marks[-1]["position"]
                distance = max(abs(position[i] - last[i]) for i in range(3))
                if distance > args.release:
                    armed = True
            if armed and len(buffer) >= buffer.maxlen - 2:
                spread = max(
                    max(abs(a[1][axis] - b[1][axis]) for axis in range(3))
                    for a in buffer for b in buffer
                )
                if spread < args.still:
                    pose = [statistics.median([item[1][axis] for item in buffer]) for axis in range(3)]
                    ang = [statistics.median([item[2][axis] for item in buffer]) for axis in range(3)]
                    marks.append({"index": len(marks) + 1,
                                  "position": [round(v, 5) for v in pose],
                                  "euler": [round(v, 5) for v in ang],
                                  "at": round(now, 2)})
                    OUT.write_text(json.dumps(marks, ensure_ascii=False, indent=2) + "\n",
                                   encoding="utf-8")
                    print(f"[marks] 第 {len(marks):02d} 个停点 "
                          f"pos=({pose[0]:+.3f},{pose[1]:+.3f},{pose[2]:+.3f})", flush=True)
                    armed = False
                    buffer.clear()
                    if len(marks) >= args.target:
                        print(f"[marks] 已到 {args.target} 个，结束", flush=True)
                        break
            time.sleep(period)
    raw_handle.close()
    print(f"[marks] 结束，共 {len(marks)} 个停点", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
