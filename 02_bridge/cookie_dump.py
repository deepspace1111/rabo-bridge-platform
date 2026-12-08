import os, json, pathlib, time
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(ROOT / ".workbuddy" / "profile-cookie")
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

with sync_playwright() as pw:
    ctx = pw.chromium.launch_persistent_context(
        PROFILE, headless=True, executable_path=CHROME,
        args=["--no-first-run", "--no-default-browser-check"],
    )
    cookies = ctx.cookies("https://www.rabokit.com")
    out = {c["name"]: len(c["value"]) for c in cookies}
    print("cookie_names:", out)
    for c in cookies:
        if c["name"] in ("id_token", "token", "Authorization", "rabo_token"):
            (ROOT / ".workbuddy" / "bridge" / ("dump_" + c["name"] + ".txt")).write_text(c["value"], encoding="utf-8")
            print(c["name"], "saved len", len(c["value"]), c["value"][:25] + "...")
    ls = ctx.pages[0].goto("https://www.rabokit.com/main/scape-manage", wait_until="domcontentloaded", timeout=60000)
    time.sleep(6)
    try:
        b = ctx.pages[0].inner_text("body")
    except Exception:
        b = ""
    print("page_body:", b[:180].replace("\n", " | "))
    ctx.close()
