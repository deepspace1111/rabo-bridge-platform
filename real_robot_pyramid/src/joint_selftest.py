from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ctl import send

STEP = 0.030
NAMES = ["J1", "J2", "J3", "J4", "J5", "J6", "J7"]


def joints_now() -> list[float]:
    return send({"op": "state"})["joints"]


def main() -> int:
    start = joints_now()
    print("[selftest] 起始 " + " ".join(f"{v:+.3f}" for v in start), flush=True)
    rows = []
    for index, name in enumerate(NAMES):
        base = joints_now()
        target = list(base)
        target[index] = base[index] + STEP
        status = send({"op": "joints", "values": target, "seconds": 1.2, "limit": 0.4})
        after = status.get("joints") or joints_now()
        moved = after[index] - base[index]
        ok = status.get("ok") and abs(moved) > STEP * 0.4
        rows.append((name, round(moved, 4), bool(status.get("ok")), ok))
        print(f"[selftest] {name} 目标 +{STEP:.3f} 实际 {moved:+.4f} {'正常' if ok else '无响应'}", flush=True)
        send({"op": "joints", "values": base, "seconds": 1.0, "limit": 0.4})
    print("[selftest] 汇总")
    for name, moved, accepted, ok in rows:
        print(f"  {name}: {moved:+.4f} {'OK' if ok else 'FAIL'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
