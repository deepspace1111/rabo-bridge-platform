import os, time, json, pathlib
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(ROOT / ".workbuddy" / "profile-cookie")
U = "333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
DEV = f"https://www.rabokit.com/developer/{U}/?folder=%2Fworkspace%2Fagent_system"
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

with sync_playwright() as pw:
    ctx = pw.chromium.launch_persistent_context(
        PROFILE, headless=True, executable_path=CHROME,
        args=["--no-first-run", "--no-default-browser-check", "--disable-gpu"],
    )
    pg = ctx.pages[0]
    try:
        pg.goto("https://www.rabokit.com", wait_until="domcontentloaded", timeout=60000)
        print("home", pg.title()[:60], flush=True)
    except Exception as e:
        print("home fail", repr(e)[:100], flush=True)

    for p in (f"/v1/api/scene/{U}", "/v1/api/user/info", "/v1/api/user/profile"):
        try:
            r = ctx.request.get("https://www.rabokit.com" + p, timeout=40000)
            print(p, r.status, r.text()[:160].replace("\n", " "), flush=True)
        except Exception as e:
            print(p, "ERR", repr(e)[:80], flush=True)

    try:
        r = ctx.request.get(DEV, timeout=60000)
        print("DEV", r.status, len(r.text()), flush=True)
    except Exception as e:
        print("DEV ERR", repr(e)[:120], flush=True)
    ctx.close()
