import os, json, pathlib
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(ROOT / ".workbuddy" / "profile-cookie")
APP = "https://www.rabokit.com/scape/333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
UUID = "333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

out = {}
with sync_playwright() as pw:
    ctx = pw.chromium.launch_persistent_context(
        PROFILE, headless=True, executable_path=CHROME,
        args=["--no-first-run", "--no-default-browser-check"],
    )
    pg = ctx.pages[0]
    pg.goto(APP, wait_until="domcontentloaded", timeout=90000)
    r = ctx.request.get(f"https://www.rabokit.com/v1/api/scene/{UUID}/package/files", timeout=60000)
    print("status", r.status, flush=True)
    txt = r.text()
    (ROOT / ".workbuddy" / "pkg.json").write_text(txt, encoding="utf-8")
    print("len", len(txt), flush=True)
    try:
        j = json.loads(txt)
        data = j.get("data", j)
        print("keys", list(data.keys())[:12], flush=True)
        files = data.get("files") or []
        print("files", [f.get("path") for f in files][:20], flush=True)
        cust = data.get("custom")
        print("CUSTOM", json.dumps(cust, ensure_ascii=False)[:2500], flush=True)
    except Exception as e:
        print("parse fail", repr(e)[:120], flush=True)
    ctx.close()
