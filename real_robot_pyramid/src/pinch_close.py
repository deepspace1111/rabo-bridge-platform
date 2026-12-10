from __future__ import annotations

import json
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm, LOG_ROOT, dump_json

TARGET = [190, 160, 110, 0, 0, 0]


def main() -> int:
    arm = Arm("right")
    with arm:
        joints = arm.joints()
        position, euler = arm.pose()
        stamp = datetime.now().strftime("%H%M%S")
        record = {
            "stamp": datetime.now().isoformat(timespec="seconds"),
            "joints": joints,
            "position": position,
            "euler": euler,
            "hand_before": [250, 240, 245, 0, 0, 0],
            "hand_closed": TARGET,
        }
        dump_json(LOG_ROOT / f"pinch_pose_{stamp}.json", record)
        print("[pinch] 终末位姿 pos=({:+.4f},{:+.4f},{:+.4f}) euler=({:+.4f},{:+.4f},{:+.4f})".format(
            *position, *euler))
        print("[pinch] joints " + " ".join(f"{v:+.4f}" for v in joints))
        arm.hand_set("speed", [50] * 6, execute=True)
        arm.hand_set("effort", [65] * 6, execute=True)
        arm.hand_set("position", TARGET, execute=True)
        time.sleep(1.2)
        print("[pinch] 已合拢 -> " + " ".join(str(v) for v in TARGET))
        state = arm.robot.get_state_dict()
        for key, value in state.items():
            if "hand" in str(key).lower():
                print(f"[pinch] {key}: {value}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
