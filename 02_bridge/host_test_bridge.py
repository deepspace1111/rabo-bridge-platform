"""Run the repository's official-sim checks through a signed-in host browser."""

import argparse
import base64
import hashlib
import json
import pathlib
import re
import shutil
import sys
import time
import urllib.parse

ROOT = pathlib.Path(__file__).resolve().parents[1]
QUEUE = ROOT / ".workbuddy" / "test_bridge"
PROFILE = ROOT / ".workbuddy" / "profile-test-host"
ORIGIN = "https://www.rabokit.com"
TESTS = {"probe": "probe_scene.py", "single_pick": "verify_single_pick.py"}
SCENE_PATH = re.compile(r"/developer/([0-9a-f-]{36})(?:/|$)")
BUILD_PATH = re.compile(r"/developer/([0-9a-f-]{36})/(stable-[0-9a-f]+)(?:/|$)")
APP_PATH = re.compile(r"/scape/([0-9a-f-]{36})/?$")
SIM_CLOCK = re.compile(r"仿真时间\s*[:：]?\s*(\d+:\d{2}:\d{2}(?:\.\d+)?)")


def write_json(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    tmp.replace(path)


def status(state, **details):
    write_json(QUEUE / "status.json", {"state": state, "updated": time.time(), **details})


def match_path(url, pattern):
    parsed = urllib.parse.urlsplit(url)
    if parsed.scheme == "https" and parsed.netloc == "www.rabokit.com":
        return pattern.match(parsed.path)
    return None


def account_status(context):
    from playwright.sync_api import Error

    try:
        response = context.request.get(f"{ORIGIN}/v1/api/user/profile", timeout=8000)
        try:
            result = {"profile_http": response.status}
            if response.ok:
                balance = response.json().get("data", {}).get("user", {}).get("sim_balance")
                if isinstance(balance, (int, float)):
                    result["sim_balance"] = balance
            return result
        finally:
            response.dispose()
    except (Error, ValueError, AttributeError):
        return {}


def app_status(page):
    body = page.locator("body").inner_text(timeout=5000)
    clock = SIM_CLOCK.search(body)
    if "此页面已停用" in body:
        state = "inactive_tab"
    elif "正在加载应用" in body:
        state = "loading"
    elif clock:
        state = "clock_visible"
    elif "启动仿真" in body:
        state = "ready_to_start"
    else:
        state = "waiting_app"
    return {"app_state": state, "clock": clock[1] if clock else None}


def clock_seconds(clock):
    hours, minutes, seconds = clock.split(":")
    return int(hours) * 3600 + int(minutes) * 60 + float(seconds)


def serve_app(context, page, scene, account):
    from playwright.sync_api import Error

    pending = QUEUE / "app-request.json"
    terminal_request = QUEUE / "request.json"
    dev = None
    builds = set()

    def record_build(request):
        match = match_path(request.url, BUILD_PATH)
        if match and match[1] == scene:
            builds.add(match[2])

    def open_workspace():
        workspace = context.new_page()
        folder = urllib.parse.quote("/workspace/agent_system", safe="")
        try:
            workspace.goto(f"{ORIGIN}/developer/{scene}/?folder={folder}",
                           wait_until="domcontentloaded", timeout=30000)
        except Error:
            pass
        return workspace

    context.on("request", record_build)
    while not page.is_closed():
        try:
            current = app_status(page)
        except Error:
            current = {"app_state": "loading", "clock": None}
        workspace = "waiting_for_sim"
        if current["app_state"] == "clock_visible" and terminal_request.is_file():
            if dev is None or dev.is_closed():
                status("opening_workspace", scene=scene, **account, **current)
                dev = open_workspace()
            workspace = "waiting_terminal"
            if builds:
                try:
                    terminal(dev)
                except Error:
                    pass
                else:
                    workspace = "ready"
                    status("running", scene=scene, workspace=workspace, **account, **current)
                    serve_terminal_request(context, dev, scene, builds, terminal_request)
        status("watching_app", scene=scene, workspace=workspace, **account, **current)
        if pending.is_file():
            request = json.loads(pending.read_text(encoding="utf-8"))
            request_id = request.get("id", "")
            if request.get("test") == "app_check" and re.fullmatch(r"[0-9a-f]{32}", request_id):
                pending.unlink()
                page.wait_for_timeout(2000)
                try:
                    later = app_status(page)
                    advanced = (
                        current["app_state"] == later["app_state"] == "clock_visible"
                        and clock_seconds(later["clock"]) > clock_seconds(current["clock"])
                    )
                    result = {"before": current, "after": later, "clock_advanced": advanced}
                except Error as exc:
                    result = {"error": f"{type(exc).__name__}: {exc}"}
                write_json(QUEUE / f"result-{request_id}.json", result)
        page.wait_for_timeout(1000)


def terminal(page):
    box = page.locator(".xterm-helper-textarea").first
    page.bring_to_front()
    if not box.count():
        page.keyboard.press("Control+`")
    box.wait_for(state="attached", timeout=12000)
    return box


def type_command(page, box, command):
    box.focus()
    page.keyboard.type(command)
    page.keyboard.press("Enter")


def parse_test_output(data):
    output, separator, exit_status = data.rpartition("\n__RABO_TEST_EXIT__=")
    if separator and re.fullmatch(r"\d+\n?", exit_status):
        return {"exit_code": int(exit_status), "output": output}
    return None


def read_output(context, scene, hashes, path, diagnostics, page=None):
    from playwright.sync_api import TimeoutError as BrowserTimeout

    for build in sorted(hashes):
        url = f"{ORIGIN}/developer/{scene}/{build}/vscode-remote-resource"
        try:
            response = context.request.get(url, params={"path": path, "tkn": ""}, timeout=5000)
        except BrowserTimeout:
            diagnostics["api_timeout"] = True
        else:
            try:
                diagnostics["api_http"] = response.status
                if response.ok:
                    data = response.text()
                    diagnostics["api_bytes"] = len(data.encode())
                    result = parse_test_output(data)
                    if result is not None:
                        return result
            finally:
                response.dispose()
        if page is not None:
            address = url + "?" + urllib.parse.urlencode({"path": path, "tkn": ""})
            fallback = page.evaluate(
                """async url => {
                    try {
                        const response = await fetch(url, {
                            credentials: "same-origin", signal: AbortSignal.timeout(4000)
                        });
                        return {status: response.status, body: response.ok ? await response.text() : ""};
                    } catch (error) {
                        return {error: error.name};
                    }
                }""",
                address,
            )
            diagnostics["browser_http"] = fallback.get("status")
            diagnostics["browser_error"] = fallback.get("error")
            data = fallback.get("body", "")
            diagnostics["browser_bytes"] = len(data.encode())
            result = parse_test_output(data)
            if result is not None:
                return result
    return None


def run_test(context, page, scene, hashes, request_id, test):
    from playwright.sync_api import TimeoutError as BrowserTimeout

    box = terminal(page)
    remote = f"/tmp/rabo-bridge-test-{request_id}"
    if test == "check":
        command = "printf 'official terminal ready\\n'; command -v python3; command -v ros2"
    else:
        script = ROOT / "03_robot" / TESTS[test]
        staging_dir = "/workspace/agent_system/.rabo-tests"
        staged = f"{staging_dir}/{request_id}-{script.name}"
        source = script.read_bytes()
        checksum = hashlib.sha256(source).hexdigest()
        payload = base64.b64encode(source).decode("ascii")
        type_command(page, box, f"mkdir -p {staging_dir} && : > {remote}.b64")
        page.wait_for_timeout(750)
        for offset in range(0, len(payload), 640):
            chunk = payload[offset : offset + 640]
            type_command(page, box, f"printf '%s' '{chunk}' >> {remote}.b64")
            page.wait_for_timeout(100)
        command = (
            f"if base64 -d {remote}.b64 > {staged}.tmp && "
            f"printf '%s  %s\\n' {checksum} {staged}.tmp | sha256sum -c --status && "
            f"mv {staged}.tmp {staged}; then "
            f"cd /workspace/agent_system && timeout 60s python3 -u {staged}"
        )
        if test == "probe":
            command += " && cat /tmp/scene.txt"
        command += "; else echo 'Upload integrity check failed' >&2; (exit 65); fi"
    type_command(
        page,
        box,
        f"{{ {command}; }} > {remote}.log 2>&1; "
        f"printf '\\n__RABO_TEST_EXIT__=%s\\n' \"$?\" >> {remote}.log",
    )
    deadline = time.monotonic() + 95
    diagnostics = {}
    attempt = 0
    while time.monotonic() < deadline:
        attempt += 1
        try:
            result = read_output(context, scene, hashes, f"{remote}.log", diagnostics,
                                 page if attempt % 4 == 0 else None)
        except BrowserTimeout:
            result = None
        if result is not None:
            return result
        page.wait_for_timeout(1000)
    raise TimeoutError(f"Did not receive a completed test log from the official environment: {diagnostics}")


def serve_terminal_request(context, dev, scene, hashes, pending):
    request = json.loads(pending.read_text(encoding="utf-8"))
    pending.unlink()
    request_id, test = request.get("id", ""), request.get("test")
    if not re.fullmatch(r"[0-9a-f]{32}", request_id) or test not in TESTS.keys() | {"check"}:
        return
    try:
        result = run_test(context, dev, scene, hashes, request_id, test)
    except Exception as exc:
        result = {"error": f"{type(exc).__name__}: {exc}"}
    write_json(QUEUE / f"result-{request_id}.json", result)


def wait_for_developer(context, target_url=None):
    from playwright.sync_api import Error

    builds = {}
    navigation_status = {}
    attempted = set()

    def record_build(request):
        match = match_path(request.url, BUILD_PATH)
        if match:
            scene, build = match.groups()
            builds.setdefault(scene, set()).add(build)

    def record_navigation(response):
        match = match_path(response.url, SCENE_PATH)
        if match and response.request.is_navigation_request():
            navigation_status[match[1]] = response.status

    context.on("request", record_build)
    context.on("response", record_navigation)
    account = account_status(context)
    target_scene = None
    if target_url:
        target_scene = match_path(target_url, SCENE_PATH)[1]
        page = context.new_page()
        try:
            page.goto(target_url, wait_until="domcontentloaded", timeout=30000)
        except Error:
            pass
    else:
        print("Open the target scene's developer page from Rabokit in this Chrome window.", flush=True)
    while context.pages:
        for page in reversed(context.pages):
            match = match_path(page.url, SCENE_PATH)
            if not match:
                continue
            scene = match[1]
            if target_scene is not None and scene != target_scene:
                continue
            if not builds.get(scene):
                try:
                    resources = page.evaluate("performance.getEntriesByType('resource').map(r => r.name)")
                except Error:
                    continue
                for url in resources:
                    build = match_path(url, BUILD_PATH)
                    if build and build[1] == scene:
                        builds.setdefault(scene, set()).add(build[2])
            if not builds.get(scene):
                continue
            if page not in attempted:
                attempted.add(page)
                try:
                    terminal(page)
                except Error:
                    pass
            if page.locator(".xterm-helper-textarea").count():
                return page, scene, builds[scene], account
            status("waiting_terminal", scene=scene, **account)
            break
        else:
            status("waiting_developer", developer_http=navigation_status, **account)
        try:
            context.pages[0].wait_for_timeout(1000)
        except Error:
            if not context.pages:
                return None
    return None


def main():
    global QUEUE
    from playwright.sync_api import sync_playwright

    args = argparse.ArgumentParser(description=__doc__)
    mode = args.add_mutually_exclusive_group()
    mode.add_argument("--app", help="Official Rabokit application URL to monitor")
    mode.add_argument("--developer", help="Official Rabokit developer URL for an existing simulation")
    args.add_argument("--profile", type=pathlib.Path, default=PROFILE)
    args.add_argument("--queue-dir", type=pathlib.Path, default=QUEUE)
    options = args.parse_args()
    app = match_path(options.app, APP_PATH) if options.app else None
    if options.app and app is None:
        args.error("--app requires https://www.rabokit.com/scape/<scene-id>")
    if options.developer and not match_path(options.developer, SCENE_PATH):
        args.error("--developer requires https://www.rabokit.com/developer/<scene-id>/")

    QUEUE = options.queue_dir.resolve()
    QUEUE.mkdir(parents=True, exist_ok=True)
    status("starting")
    browser = shutil.which("google-chrome") or shutil.which("chromium")
    launch = {"executable_path": browser} if browser else {}
    with sync_playwright() as playwright:
        context = playwright.chromium.launch_persistent_context(str(options.profile.resolve()), headless=False, **launch)
        try:
            login = context.pages[0]
            login.goto(f"{ORIGIN}/main/scape-manage", wait_until="domcontentloaded")
            status("waiting_login")
            while not any(cookie["name"] == "id_token" for cookie in context.cookies([ORIGIN])):
                login.wait_for_timeout(1000)

            if app:
                account = account_status(context)
                page = next((tab for tab in context.pages if urllib.parse.urlsplit(tab.url).path == app[0]), None)
                if page is None:
                    page = login
                    page.goto(f"{ORIGIN}/scape/{app[1]}", wait_until="domcontentloaded", timeout=90000)
                print("Official simulation page is connected. Keep this window open.", flush=True)
                serve_app(context, page, app[1], account)
                return

            developer = wait_for_developer(context, options.developer)
            if developer is None:
                return
            dev, scene, hashes, account = developer

            pending = QUEUE / "request.json"
            status("ready", scene=scene, **account)
            print("Official test bridge is ready. Keep this terminal open.", flush=True)
            while not dev.is_closed():
                if not pending.exists():
                    status("ready", scene=scene, **account)
                    dev.wait_for_timeout(1000)
                    continue
                status("running", scene=scene, **account)
                serve_terminal_request(context, dev, scene, hashes, pending)
        finally:
            context.close()
            status("stopped")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
