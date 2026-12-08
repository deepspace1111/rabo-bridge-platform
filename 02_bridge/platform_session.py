import os, re, time, json, pathlib, traceback
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
WB = ROOT / ".workbuddy"
WB.mkdir(parents=True, exist_ok=True)
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(WB / "profile-sim")
APP = "https://www.rabokit.com/scape/333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
DEV = ("https://www.rabokit.com/developer/333c4d81-c6e5-49d4-b296-9cbb8ff9bf60/"
       "?folder=%2Fworkspace%2Fagent_system")
STATUS = WB / "sim_status.json"
SESSION = WB / "session_state.json"
CMD_IN = WB / "cmd.txt"
CMD_OUT = WB / "cmd_done.txt"
LOG = WB / "session_log.txt"
SHOT = ROOT / "research" / "simstate.png"
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"

def log(*a):
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(time.strftime("%H:%M:%S") + " " + " ".join(map(str, a)) + "\n")

def dump(path, obj):
    obj = dict(obj)
    obj["ts"] = time.strftime("%H:%M:%S")
    path.write_text(json.dumps(obj, ensure_ascii=False), encoding="utf-8")

def body(pg):
    try:
        return pg.inner_text("body")
    except Exception:
        return ""

def click(pg, name):
    for how in ("role", "text", "xpath"):
        try:
            el = (pg.get_by_role("button", name=name).first if how == "role"
                  else pg.get_by_text(name).first if how == "text"
                  else pg.locator("xpath=//*[contains(text(),'%s')]" % name).first)
            if el.count() and el.is_visible():
                el.click(timeout=8000)
                return how
        except Exception:
            pass
    return None

hashes = set()

def ensure_term(dev):
    if dev.locator(".xterm-helper-textarea").count():
        return True
    dev.bring_to_front()
    for _ in range(3):
        dev.keyboard.press("Control+`")
        time.sleep(4)
        if dev.locator(".xterm-helper-textarea").count():
            return True
        dev.mouse.click(520, 320)
        time.sleep(1)
    return bool(dev.locator(".xterm-helper-textarea").count())

try:
    with sync_playwright() as pw:
        ctx = pw.chromium.launch_persistent_context(
            PROFILE, headless=False, executable_path=CHROME,
            args=["--no-first-run", "--no-default-browser-check"],
            viewport={"width": 1500, "height": 950},
        )
        ctx.on("request", lambda r: (lambda m: hashes.add(m.group(1)) if m else None)(
            re.search(r"/developer/[0-9a-f-]{36}/(stable-[0-9a-f]{8,})/", r.url)))

        dev = ctx.pages[0]
        dev.goto(DEV, wait_until="domcontentloaded", timeout=90000)
        time.sleep(10)
        db = body(dev)
        term = ensure_term(dev)
        log("dev_ok", "请重新登录" not in db, "term", term, "hash", sorted(hashes))
        dump(SESSION, {"dev_url": dev.url, "dev_body": db[:200], "term": term,
                       "hashes": sorted(hashes), "stage": "dev_ready"})

        app = ctx.new_page()
        app.goto(APP, wait_until="domcontentloaded", timeout=90000)
        t0 = time.time()
        ok = False
        while time.time() - t0 < 480:
            b = body(app)
            if "启动仿真" in b and "正在加载应用" not in b:
                ok = True
                break
            time.sleep(6)
        log("app_loaded", ok)
        dump(SESSION, {"term": term, "hashes": sorted(hashes), "stage": "app_loaded", "app_loaded": ok})

        if "启动运行环境" in body(app):
            click(app, "启动运行环境")
            log("runtime_clicked")
            time.sleep(25)
        if "暂停" not in body(app):
            click(app, "启动仿真"); time.sleep(3); click(app, "确定")
            log("sim_clicked")

        t1 = time.time()
        while time.time() - t1 < 10800:
            b = body(app)
            running = ("仿真时间" in b) or ("暂停" in b)
            dump(STATUS, {"state": "running" if running else "waiting", "body": b[:240],
                          "term": term, "hash": sorted(hashes)})
            if "重新载入" in b:
                click(app, "重新载入")
                log("reloaded")
                time.sleep(20)
                continue
            if "确定要启动该应用的仿真" in b:
                click(app, "确定")
                log("confirm_clicked")
                time.sleep(20)
                continue
            if not running:
                click(app, "启动仿真"); time.sleep(3); click(app, "确定")
            if CMD_IN.exists():
                cmd = CMD_IN.read_text(encoding="utf-8").strip()
                CMD_IN.unlink()
                res = {"cmd": cmd}
                try:
                    if ensure_term(dev):
                        ta = dev.locator(".xterm-helper-textarea").first
                        ta.focus(timeout=15000)
                        dev.keyboard.type(cmd, delay=7)
                        time.sleep(0.6)
                        dev.keyboard.press("Enter")
                        res["typed"] = "ok"
                    else:
                        res["typed"] = "no_terminal"
                except Exception as e:
                    res["typed"] = "ERR %r" % e
                CMD_OUT.write_text(json.dumps(res, ensure_ascii=False), encoding="utf-8")
                log("cmd", cmd[:80], res.get("typed"))
            time.sleep(6)
        ctx.close()
except Exception:
    with open(WB / "session_crash.txt", "a", encoding="utf-8") as f:
        f.write(time.strftime("%H:%M:%S ") + traceback.format_exc() + "\n")
    raise
