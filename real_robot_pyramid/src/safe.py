from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import Arm

mode = sys.argv[1] if len(sys.argv) > 1 else "disable"

arm = Arm("right")
with arm:
    if mode == "disable":
        print("[safe] enable_arm(False) -> " + str(arm.robot.enable_arm(arm._enum, False)))
    elif mode == "stop":
        print("[safe] emergency_stop -> " + str(arm.robot.emergency_stop(arm._enum, True)))
    elif mode == "clear":
        print("[safe] clear_errors -> " + str(arm.robot.clear_errors()))
    elif mode == "enable":
        print("[safe] enable_arm(True) -> " + str(arm.robot.enable_arm(arm._enum, True)))
    raw = arm.robot.get_state_dict()["right_arm"]
    print("[safe] joints " + " ".join(f"{v:+.3f}" for v in raw["joints"]))
    print("[safe] efforts " + " ".join(f"{v:+.1f}" for v in raw["efforts"]))
