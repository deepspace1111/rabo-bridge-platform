import os, time, json, pathlib
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(ROOT / ".workbuddy" / "profile-cookie")
APP = "https://www.rabokit.com/scape/333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

LOG = []
def dump():
    (ROOT / ".workbuddy" / "netlog.json").write_text(json.dumps(LOG, ensure_ascii=False, indent=1), encoding="utf-8")

with sync_playwright() as pw:
    ctx = pw.chromium.launch_persistent_context(
        PROFILE, headless=False, executable_path=CHROME,
        args=["--no-first-run", "--no-default-browser-check"],
        viewport={"width": 1600, "height": 1000},
    )
    pg = ctx.pages[0]

    def on_req(r):
        try:
            if r.method in ("POST", "PUT", "PATCH", "DELETE"):
                LOG.append({"t": time.time(), "m": r.method, "u": r.url, "d": (r.post_data or "")[:1500]})
                dump()
        except Exception:
            pass

    def on_resp(r):
        try:
            if r.request.method in ("POST", "PUT", "PATCH", "DELETE"):
                body = ""
                try:
                    body = r.text()[:600]
                except Exception:
                    pass
                LOG.append({"t": time.time(), "resp": r.status, "u": r.url, "b": body})
                dump()
        except Exception:
            pass

    pg.on("request", on_req)
    pg.on("response", on_resp)

    pg.goto(APP, wait_until="domcontentloaded", timeout=90000)
    t0 = time.time()
    while time.time() - t0 < 240:
        try:
            if "启动仿真" in pg.inner_text("body"):
                break
        except Exception:
            pass
        time.sleep(4)
    time.sleep(2)

    # collect all visible buttons first
    btns = []
    for b in pg.locator("button").all()[:200]:
        try:
            if b.is_visible():
                t = (b.inner_text() or "").strip().replace("\n", " ")[:14]
                if t:
                    btns.append(t)
        except Exception:
            pass
    print("BUTTONS", json.dumps(btns, ensure_ascii=False)[:1200], flush=True)

    pg.get_by_text("linker", exact=True).first.click(timeout=8000)
    time.sleep(1.0)
    sb = pg.locator("[role=spinbutton]").first
    print("before", sb.get_attribute("aria-valuenow"), flush=True)
    box = sb.bounding_box()
    pg.mouse.move(box["x"] + box["width"] / 2 - 20, box["y"] + box["height"] / 2)
    pg.mouse.down()
    for i in range(1, 41):
        pg.mouse.move(box["x"] + box["width"] / 2 - 20 + i * 5, box["y"] + box["height"] / 2)
        time.sleep(0.02)
    pg.mouse.up()
    time.sleep(0.8)
    print("afterdrag", sb.get_attribute("aria-valuenow"), flush=True)

    # try clicking every button whose text looks like save
    for name in ("保存", "发布", "应用", "确定", "另存为"):
        loc = pg.get_by_role("button", name=name)
        n = loc.count()
        print("btn", name, n, flush=True)
        if n:
            try:
                loc.first.click(timeout=4000)
                time.sleep(2.5)
                print("clicked", name, flush=True)
            except Exception as e:
                print("clickfail", name, repr(e)[:80], flush=True)

    dump()
    time.sleep(2)
    # reload and check persistence in-page
    pg.reload(wait_until="domcontentloaded", timeout=90000)
    time.sleep(12)
    try:
        pg.get_by_text("linker", exact=True).first.click(timeout=15000)
        time.sleep(1.5)
        v = pg.locator("[role=spinbutton]").first.get_attribute("aria-valuenow")
        print("afterreload", v, flush=True)
    except Exception as e:
        print("reloadcheck fail", repr(e)[:100], flush=True)
    print("NREQ", len([x for x in LOG if x.get("m")]), flush=True)
    ctx.close()
