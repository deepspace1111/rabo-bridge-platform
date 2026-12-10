from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ctl import send, fetch


def main() -> int:
    steps = json.loads(sys.argv[1])
    tags = sys.argv[2:] if len(sys.argv) > 2 else []
    index = 0
    for step in steps:
        if step.get("op") == "snap":
            tag = tags[index] if index < len(tags) else step.get("name", "shot")
            index += 1
            status = send(step, quiet=True)
            path = fetch(step.get("name", tag))
            print(f"[{tag}] pos={status.get('position')} 照片={'有' if path else '无'}")
            continue
        status = send(step, quiet=True)
        flag = "ok" if status.get("ok") else f"失败:{status.get('error')}"
        print(f"[{step.get('op')}] {flag} pos={status.get('position')} lag={status.get('lag')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
