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
    pg.goto("https://www.rabokit.com", wait_until="domcontentloaded", timeout=60000)

    for body in ({"scape_id": U}, {"scape_id": U, "controller_id": "agent_system"}):
        r = ctx.request.post("https://www.rabokit.com/v1/api/ai/agent/sandbox/ensure",
                             data=json.dumps(body), timeout=120000,
                             headers={"Content-Type": "application/json"})
        print("ensure", body.get("controller_id", "base"), r.status, r.text()[:200].replace("\n", " "), flush=True)

    for i in range(6):
        t = time.time()
        r = ctx.request.get(DEV, timeout=60000)
        print("DEV try", i, r.status, len(r.text()), flush=True)
        if r.status == 200:
            break
        time.sleep(15)
    ctx.close()
