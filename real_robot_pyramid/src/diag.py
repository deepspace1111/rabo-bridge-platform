from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

arm = Arm("right")
with arm:
    raw = arm.robot.get_state_dict() or {}
    print("[diag] keys " + ",".join(sorted(raw.keys())))
    for key, value in raw.items():
        if key in ("timestamp",):
            continue
        print(f"[diag] {key} = {json.dumps(value, ensure_ascii=False)[:400]}")
    print("[diag] last_error = " + str(arm.robot.get_last_error()))
    print("[diag] controller = " + json.dumps(arm.robot.get_controller_info(), ensure_ascii=False))
