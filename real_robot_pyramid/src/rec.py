from __future__ import annotations

import argparse
import json
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
REMOTE = "/home/liboshi/robot/sub_workspace/work/pyramid_task"
STORE = HERE / "config" / "manual_points.json"


def read_status() -> dict:
    done = subprocess.run(["ssh", "dell", f"cat {REMOTE}/logs/robotd_status.json"],
                          capture_output=True, text=True, timeout=60)
    return json.loads(done.stdout)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("kind", choices=("grab", "place"))
    parser.add_argument("label")
    parser.add_argument("--color", default="")
    args = parser.parse_args()
    status = read_status()
    data = json.loads(STORE.read_text(encoding="utf-8")) if STORE.exists() else {"points": []}
    entry = {
        "kind": args.kind,
        "label": args.label,
        "color": args.color,
        "position": status["position"],
        "euler": status["euler"],
        "joints": status["joints"],
    }
    data["points"].append(entry)
    STORE.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"[{args.kind}] {args.label} {args.color} pos={status['position']} euler={status['euler']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
