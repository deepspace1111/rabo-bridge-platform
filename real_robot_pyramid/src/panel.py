from __future__ import annotations

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from ctl import HERE, VIEW, hand, lift_up, send, snap, state

STORE = HERE / "config" / "manual_points.json"
HAND = {
    "pre_grasp": [250, 240, 245, 0, 0, 0],
    "grasp": [120, 55, 30, 0, 0, 0],
    "release": [170, 100, 225, 0, 0, 0],
}
LOCK = threading.Lock()


def load() -> dict:
    return json.loads(STORE.read_text(encoding="utf-8"))


def save(data: dict) -> None:
    STORE.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def grab() -> dict:
    with LOCK:
        send({"op": "enable"})
        pose = state()
        if not pose.get("ok"):
            return {"ok": False, "error": pose.get("error", "读位姿失败")}
        hand(HAND["grasp"], 35, 60)
        data = load()
        index = data.get("next_grab", len(data["grabs"]) + 1)
        point = {
            "id": f"G{index:02d}",
            "position": pose["position"],
            "euler": pose["euler"],
            "joints": pose["joints"],
            "at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        data["grabs"].append(point)
        data["next_grab"] = index + 1
        save(data)
        snap("live")
        return {"ok": True, "point": point}


def place(color: str) -> dict:
    with LOCK:
        send({"op": "enable"})
        pose = state()
        if not pose.get("ok"):
            return {"ok": False, "error": pose.get("error", "读位姿失败")}
        data = load()
        index = data.get("next_place", len(data["places"]) + 1)
        point = {
            "id": f"P{index:02d}",
            "color": color or "未标",
            "position": pose["position"],
            "euler": pose["euler"],
            "joints": pose["joints"],
            "at": time.strftime("%Y-%m-%d %H:%M:%S"),
        }
        data["places"].append(point)
        data["next_place"] = index + 1
        save(data)
        hand(HAND["release"], 25, 40)
        lift_up(0.15, 0.075)
        hand(HAND["pre_grasp"], 40, 60)
        snap("live")
        return {"ok": True, "point": point}


def abort() -> dict:
    with LOCK:
        hand(HAND["release"], 25, 40)
        lift_up(0.15, 0.075)
        hand(HAND["pre_grasp"], 40, 60)
        snap("live")
        return {"ok": True}


class Handler(BaseHTTPRequestHandler):
    server_version = "PyramidPanel/1.0"

    def log_message(self, *_args) -> None:
        return

    def _json(self, payload: dict, code: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _file(self, path: Path, mime: str) -> None:
        if not path.exists():
            self._json({"ok": False, "error": "文件不存在"}, 404)
            return
        body = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", mime)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        route = urlparse(self.path).path
        if route in ("/", "/index.html"):
            self._file(HERE / "panel.html", "text/html; charset=utf-8")
        elif route == "/api/data":
            self._json(load())
        elif route == "/api/export":
            body = json.dumps(load(), ensure_ascii=False, indent=2).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Disposition", "attachment; filename=manual_points.json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif route.startswith("/img/"):
            self._file(VIEW / Path(route).name, "image/png")
        else:
            self._json({"ok": False, "error": "未知路径"}, 404)

    def do_POST(self) -> None:
        route = urlparse(self.path).path
        length = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(raw or b"{}")
        except Exception:
            payload = {}
        try:
            if route == "/api/grab":
                self._json(grab())
            elif route == "/api/place":
                self._json(place(payload.get("color", "")))
            elif route == "/api/abort":
                self._json(abort())
            elif route == "/api/close":
                with LOCK:
                    hand(HAND["grasp"], 35, 60)
                    snap("live")
                self._json({"ok": True})
            elif route == "/api/open":
                with LOCK:
                    hand(HAND["release"], 25, 40)
                    snap("live")
                self._json({"ok": True})
            elif route == "/api/state":
                self._json(state())
            elif route == "/api/snap":
                with LOCK:
                    path = snap("live")
                self._json({"ok": bool(path)})
            elif route == "/api/delete":
                data = load()
                kind = payload.get("kind")
                key = "grabs" if kind == "grab" else "places"
                data[key] = [item for item in data[key] if item["id"] != payload.get("id")]
                save(data)
                self._json({"ok": True})
            elif route == "/api/label":
                data = load()
                for item in data["places"]:
                    if item["id"] == payload.get("id"):
                        item["color"] = payload.get("color", item.get("color", ""))
                save(data)
                self._json({"ok": True})
            else:
                self._json({"ok": False, "error": "未知路径"}, 404)
        except Exception as error:
            self._json({"ok": False, "error": f"{type(error).__name__}: {error}"}, 500)


def main() -> int:
    server = ThreadingHTTPServer(("127.0.0.1", 8765), Handler)
    print("panel: http://127.0.0.1:8765")
    server.serve_forever()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
