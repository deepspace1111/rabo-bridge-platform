"""Cloud bridge v3: type into code-server terminal through platform_session.py queue,
read results through a logged-in browser context (profile-cookie).

  python cloud3.py run "<cmd>" [wait_s] [remote_out]
  python cloud3.py get <remote_abs_path>
"""
import os, sys, time, json, pathlib, urllib.parse, base64
from playwright.sync_api import sync_playwright

ROOT = pathlib.Path(os.environ.get("RABO_ROOT")
                     or pathlib.Path(__file__).resolve().parents[1]).resolve()
WB = ROOT / ".workbuddy"
WB.mkdir(parents=True, exist_ok=True)
CHROME = (os.environ.get("RABO_CHROME")
          or r"C:\Program Files\Google\Chrome\Application\chrome.exe")
PROFILE = str(WB / "profile-cookie")
APP = "333c4d81-c6e5-49d4-b296-9cbb8ff9bf60"
HASH = "stable-af19dedfa93e36b57eb87a9a00b8d2fda75ab5e2"
CMD_IN = WB / "cmd.txt"
CMD_OUT = WB / "cmd_done.txt"
os.environ["NO_PROXY"] = "127.0.0.1,localhost"
os.environ["no_proxy"] = "127.0.0.1,localhost"


def read_remote(ctx, remote):
    url = ("https://www.rabokit.com/developer/%s/%s/vscode-remote-resource?path=%s&tkn="
           % (APP, HASH, urllib.parse.quote(remote)))
    r = ctx.request.get(url, timeout=30000)
    b = r.body()
    try:
        return b.decode("utf-8")
    except UnicodeDecodeError:
        return b.decode("gbk", "replace")


def type_cmd(cmd, wait=10):
    if CMD_OUT.exists():
        CMD_OUT.unlink()
    CMD_IN.write_text(cmd, encoding="utf-8")
    t0 = time.time()
    while time.time() - t0 < 120:
        if CMD_OUT.exists():
            time.sleep(wait)
            return json.loads(CMD_OUT.read_text(encoding="utf-8"))
        time.sleep(1)
    return {"typed": "timeout"}


def main():
    mode = sys.argv[1]
    with sync_playwright() as pw:
        ctx = pw.chromium.launch_persistent_context(
            PROFILE, headless=True, executable_path=CHROME,
            args=["--no-first-run", "--no-default-browser-check", "--disable-gpu"],
        )
        if mode == "getfile":
            remote, local = sys.argv[2], sys.argv[3]
            url = ("https://www.rabokit.com/developer/%s/%s/vscode-remote-resource?path=%s&tkn="
                   % (APP, HASH, urllib.parse.quote(remote)))
            r = ctx.request.get(url, timeout=60000)
            pathlib.Path(local).write_bytes(r.body())
            print("SAVED", local, len(r.body()))
            return
        if mode == "get":
            print(read_remote(ctx, sys.argv[2]))
        elif mode == "put":
            local, remote = sys.argv[2], sys.argv[3]
            b64 = base64.b64encode(pathlib.Path(local).read_bytes()).decode()
            tmp = "/tmp/_put.b64"
            type_cmd("rm -f %s" % tmp, wait=1)
            for i in range(0, len(b64), 700):
                chunk = b64[i:i + 700]
                type_cmd("echo -n '%s' >> %s" % (chunk, tmp), wait=0.4)
            type_cmd("base64 -d %s > %s && wc -c %s" % (tmp, remote, remote), wait=3)
            print(read_remote(ctx, "/tmp/_put.b64")[:0])
            time.sleep(2)
            print("PUT_DONE", remote)
        elif mode == "run":
            cmd = sys.argv[2]
            wait = float(sys.argv[3]) if len(sys.argv) > 3 else 15
            out = sys.argv[4] if len(sys.argv) > 4 else "/tmp/run.log"
            full = "{ %s ; } > %s 2>&1; echo EXIT_$? >> %s" % (cmd, out, out)
            print("typed:", type_cmd(full, wait=wait))
            time.sleep(2)
            try:
                print(read_remote(ctx, out)[-4000:])
            except Exception as e:
                print("READ_FAIL", e)
        ctx.close()


main()
