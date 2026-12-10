from __future__ import annotations

import json
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

OUT = HERE / "logs" / "marks.json"


def main() -> int:
    arm = Arm("right")
    out = []
    if OUT.exists():
        out = json.loads(OUT.read_text(encoding="utf-8"))
        print(f"已有 {len(out)} 个点，继续往后记（从 #{len(out) + 1} 开始）")
    with arm:
        print("把右手停到目标位置，然后按回车记录；输入 q 回车结束。")
        while True:
            index = len(out) + 1
            try:
                text = input(f"[{index:02d}] 回车记录 / q 结束 > ").strip().lower()
            except EOFError:
                break
            if text in ("q", "quit", "exit"):
                break
            if text in ("u", "undo") and out:
                print(f"   撤销 #{len(out):02d} pos={out[-1]['position']}")
                out.pop()
                OUT.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                continue
            position, euler = arm.pose()
            joints = arm.joints()
            out.append({
                "index": index,
                "position": [round(v, 5) for v in position],
                "euler": [round(v, 5) for v in euler],
                "joints": [round(v, 5) for v in joints],
                "at": time.time(),
            })
            OUT.write_text(json.dumps(out, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            print(f"    #{index:02d} pos=({position[0]:+.4f},{position[1]:+.4f},{position[2]:+.4f}) "
                  f"euler=({euler[0]:+.3f},{euler[1]:+.3f},{euler[2]:+.3f})")
    print(f"共记录 {len(out)} 个点，已写入 {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
