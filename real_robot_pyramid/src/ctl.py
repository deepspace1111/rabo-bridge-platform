from __future__ import annotations

import json
import subprocess
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
VIEW = HERE.parent / "view"
REMOTE = "/home/liboshi/robot/sub_workspace/work/pyramid_task"
STATUS = f"{REMOTE}/logs/robotd_status.json"
COMMAND = f"{REMOTE}/logs/robotd_cmd.json"
_seq = [0]


def ssh(script: str, timeout: int = 60) -> str:
    done = subprocess.run(["ssh", "dell", script], capture_output=True, text=True, timeout=timeout)
    return (done.stdout or "") + (done.stderr or "")


def send(command: dict, timeout: float = 40.0) -> dict:
    _seq[0] += 1
    command = dict(command)
    command["seq"] = _seq[0]
    started = time.time()
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8") as handle:
        json.dump(command, handle, ensure_ascii=False)
        path = handle.name
    subprocess.run(["scp", "-o", "BatchMode=yes", path, f"dell:{COMMAND}"],
                   capture_output=True, text=True, timeout=60)
    Path(path).unlink(missing_ok=True)
    deadline = time.time() + timeout
    while time.time() < deadline:
        text = ssh(f"cat {STATUS}").strip()
        try:
            status = json.loads(text)
        except Exception:
            time.sleep(0.3)
            continue
        fresh = status.get("at", 0) >= started - 0.5
        matched = status.get("seq") == command["seq"] or (
            status.get("seq") is None and status.get("op") == command.get("op"))
        if fresh and matched:
            return status
        time.sleep(0.3)
    return {"ok": False, "error": "超时"}


def state() -> dict:
    return send({"op": "state"})


def load_points() -> dict:
    store = HERE / "config" / "manual_points.json"
    return json.loads(store.read_text(encoding="utf-8"))


def snap(name: str = "live") -> Path | None:
    status = send({"op": "snap", "name": name})
    if not status.get("ok"):
        return None
    ssh(f"cd {REMOTE} && python3 wb.py logs/cam_{name}.png logs/cam_{name}_wb.png 97")
    VIEW.mkdir(parents=True, exist_ok=True)
    target = VIEW / f"{name}.png"
    subprocess.run(["scp", "-o", "BatchMode=yes", f"dell:{REMOTE}/logs/cam_{name}_wb.png", str(target)],
                   capture_output=True, text=True, timeout=60)
    return target if target.exists() else None


def hand(values: list[int], speed: int = 35, effort: int = 60) -> dict:
    return send({"op": "hand", "values": values, "speed": [speed] * 6, "effort": [effort] * 6})


def lift_up(total: float = 0.15, step: float = 0.075) -> list[dict]:
    rounds = max(int(round(total / step)), 1)
    results = []
    for _ in range(rounds):
        results.append(send({"op": "rel", "dz": step, "seconds": 1.4, "limit": 0.9}))
    return results
