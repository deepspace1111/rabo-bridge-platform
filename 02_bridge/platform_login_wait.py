import os, sys, time, json, pathlib
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
PROFILE = str(ROOT / ".workbuddy" / "profile-sim")
TOKEN_OUT = ROOT / ".workbuddy" / "bridge" / "token_live.txt"
STATUS = ROOT / ".workbuddy" / "login_status.json"
TOKEN_OUT.parent.mkdir(parents=True, exist_ok=True)
EDGE = (os.environ.get("RABO_BROWSER")
        or r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

def dump(d):
    STATUS.write_text(json.dumps(d, ensure_ascii=False), encoding="utf-8")

with sync_playwright() as pw:
    ctx = pw.chromium.launch_persistent_context(
        PROFILE, headless=False, executable_path=EDGE,
        args=["--no-first-run", "--no-default-browser-check"],
        viewport={"width": 1280, "height": 860},
    )
    pg = ctx.pages[0] if ctx.pages else ctx.new_page()
    pg.goto("https://www.rabokit.com/main/scape-manage", wait_until="domcontentloaded", timeout=60000)
    dump({"state": "waiting_scan", "url": pg.url, "ts": time.strftime("%H:%M:%S")})
    deadline = time.time() + 900
    got = None
    while time.time() < deadline:
        time.sleep(3)
        try:
            for c in ctx.cookies():
                if c.get("name") == "id_token" and c.get("value"):
                    got = c["value"]
                    break
        except Exception:
            pass
        if got:
            TOKEN_OUT.write_text(got, encoding="utf-8")
            try:
                pg.goto("https://www.rabokit.com/main/scape-manage", wait_until="domcontentloaded", timeout=45000)
                time.sleep(6)
                body = pg.inner_text("body")[:400]
            except Exception as e:
                body = "post-login nav error: %r" % e
            dump({"state": "logged_in", "token_len": len(got), "ts": time.strftime("%H:%M:%S"),
                  "url": pg.url, "title": pg.title(), "body_head": body,
                  "has_logout": ("退出登录" in body) or ("无垠" in body)})
            time.sleep(3)
            break
        if int(time.time()) % 30 < 3:
            dump({"state": "waiting_scan", "ts": time.strftime("%H:%M:%S")})
    if not got:
        dump({"state": "timeout_no_scan", "ts": time.strftime("%H:%M:%S")})
    ctx.close()
