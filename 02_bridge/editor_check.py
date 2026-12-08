import os, time, pathlib
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(ROOT / ".workbuddy" / "profile-cookie")
APP = "https://www.rabokit.com/scape/333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

with sync_playwright() as pw:
    ctx = pw.chromium.launch_persistent_context(
        PROFILE, headless=True, executable_path=CHROME,
        args=["--no-first-run", "--no-default-browser-check", "--disable-gpu"],
        viewport={"width": 1600, "height": 1000},
    )
    pg = ctx.pages[0]
    pg.goto(APP, wait_until="domcontentloaded", timeout=90000)
    t0 = time.time()
    while time.time() - t0 < 240:
        try:
            if "启动仿真" in pg.inner_text("body"):
                break
        except Exception:
            pass
        time.sleep(5)
    time.sleep(2)
    try:
        pg.get_by_text("linker", exact=True).first.click(timeout=8000)
        time.sleep(1.2)
        vals = [pg.locator("[role=spinbutton]").nth(i).get_attribute("aria-valuenow") for i in range(6)]
        print("spin", vals)
    except Exception as e:
        print("fail", repr(e)[:100])
    ctx.close()
