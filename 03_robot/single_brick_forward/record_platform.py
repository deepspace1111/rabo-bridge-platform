"""Drive the official simulator through its signed-in browser and record each round."""
import gzip
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time
import uuid

from playwright.sync_api import Error, sync_playwright

ROOT = Path(__file__).resolve().parents[2]
TAG = os.environ.get("RABO_FORWARD_RUN", "")
if TAG and not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", TAG):
    raise ValueError("RABO_FORWARD_RUN must be a simple name")
SUBDIR = Path(TAG) if TAG else Path()
WORK = ROOT / ".workbuddy" / "single_brick_forward_retest" / SUBDIR
REQUEST = WORK / "command.json"
SCENE = "15365327-6880-4377-85ee-39f8e6864093"
OUTPUT = ROOT / "04_evidence" / "single_brick_forward_retest" / SUBDIR
sys.path.insert(0,str(ROOT/"02_bridge"))
import host_test_bridge as bridge


class Recorder:
    """Collect timestamped frames from the simulation part of the page."""

    def __init__(self, app):
        self.app = app
        self.frames = []
        self.folder = None

    def begin(self, label):
        if self.folder is not None:
            raise RuntimeError("Another round is already recording")
        if label not in ("round-01","round-02","round-03"):
            raise RuntimeError("Unexpected recording name")
        self.label = label
        self.folder = WORK / "frames" / label
        self.folder.mkdir(parents=True,exist_ok=False)
        self.frames = []
        self.app.bring_to_front()
        self.capture()
        return {"recording": label}

    def capture(self):
        if self.folder is None:
            return
        now = time.monotonic()
        if self.frames and now-self.frames[-1][0]<.12:
            return
        path=self.folder/f"{len(self.frames)+1:05d}.jpg"
        self.app.screenshot(path=str(path),type="jpeg",quality=82,
                            clip={"x":0,"y":0,"width":770,"height":900},
                            timeout=4000)
        self.frames.append((now,path))

    def finish(self):
        if self.folder is None:
            raise RuntimeError("There is no recording to finish")
        self.app.bring_to_front()
        self.capture()
        if len(self.frames)<2:
            raise RuntimeError("The round produced too few frames")
        folder=self.folder
        manifest=folder/"frames.txt"
        parts=[]
        for index,(when,path) in enumerate(self.frames):
            following=self.frames[index+1][0]-when if index+1<len(self.frames) else .5
            parts.extend((f"file '{path.name}'", f"duration {max(.040,following):.3f}"))
        parts.append(f"file '{self.frames[-1][1].name}'")
        manifest.write_text("\n".join(parts)+"\n",encoding="utf-8")
        OUTPUT.mkdir(parents=True,exist_ok=True)
        out=OUTPUT/f"{self.label}.mp4"
        subprocess.run(["ffmpeg","-nostdin","-loglevel","error","-y","-f","concat","-safe","0",
                        "-i",str(manifest),"-vf","fps=15","-c:v","libx264","-preset","fast",
                        "-crf","21","-pix_fmt","yuv420p","-movflags","+faststart",str(out)],
                       check=True,timeout=90)
        count=len(self.frames)
        self.folder=None
        self.frames=[]
        return {"path":str(out),"frames":count}


def navigate(page, url):
    response=page.goto(url,wait_until="domcontentloaded",timeout=45000)
    return response.status if response else None


def start_app(app):
    app.bring_to_front()
    for label in ("启动运行环境","启动仿真"):
        button=app.get_by_role("button",name=label,exact=True)
        candidates=button if button.count() else app.get_by_text(label,exact=True)
        if candidates.count() and candidates.first.is_visible():
            candidates.first.click(timeout=10000)
            app.wait_for_timeout(1800)
            confirm=app.get_by_role("button",name="确定",exact=True)
            if confirm.count() and confirm.first.is_visible():
                confirm.first.click(timeout=10000)
            app.wait_for_timeout(2500)
    return bridge.app_status(app)


def run_remote(context, app, dev, hashes, recorder, argv):
    command_page=dev
    terminal=None
    if os.environ.get("RABO_FORWARD_SINGLE_VIEW")=="1":
        app.bring_to_front()
        for frame in app.frames:
            field=frame.locator(".xterm-helper-textarea").first
            if field.count():
                command_page=app
                terminal=field
                break
    if terminal is None:
        terminal=bridge.terminal(dev)
    remote=f"/tmp/rabo-forward-{uuid.uuid4().hex}"
    source=(WORK/"payload.py").read_bytes()
    payload=bridge.base64.b64encode(gzip.compress(source)).decode("ascii")
    checksum=bridge.hashlib.sha256(source).hexdigest()

    def send(text):
        bridge.type_command(command_page,terminal,text)

    send(f": > {remote}.b64")
    command_page.wait_for_timeout(350)
    for k in range(0,len(payload),560):
        send(f"printf '%s' '{payload[k:k+560]}' >> {remote}.b64")
        command_page.wait_for_timeout(160)
    cmd=f'timeout 85s /opt/rabo-venvs/agent_system/bin/python -u {remote}.py {shlex.join(argv)}'
    send(f"{{ cd /workspace/agent_system && base64 -d {remote}.b64 | gzip -dc > {remote}.py && "
         f"printf '%s  %s\\n' {checksum} {remote}.py | sha256sum -c && {cmd}; }} > {remote}.log 2>&1; "
         f"printf '\\n__RABO_TEST_EXIT__=%s\\n' \"$?\" >> {remote}.log")
    app.bring_to_front()
    recorder.capture()
    deadline=time.monotonic()+145.
    diagnostics={}
    attempt=0
    while time.monotonic()<deadline:
        result=bridge.read_output(context,SCENE,hashes,f"{remote}.log",diagnostics,dev if attempt%4==3 else None)
        if result is not None:
            recorder.capture()
            return result
        attempt+=1
        pause=time.monotonic()+.65
        while time.monotonic()<pause:
            recorder.capture()
            app.wait_for_timeout(70)
    return {"error":"Remote log did not report completion","diagnostics":diagnostics}


def main():
    WORK.mkdir(parents=True,exist_ok=True)
    hashes=set()
    with sync_playwright() as playwright:
        context=playwright.chromium.launch_persistent_context(
            str(ROOT/".workbuddy"/"profile-test-dev"),
            executable_path="/usr/bin/google-chrome",headless=False,
            args=["--no-first-run","--no-default-browser-check"],viewport={"width":1450,"height":900})
        try:
            def discover(request):
                match=bridge.match_path(request.url,bridge.BUILD_PATH)
                if match and match[1]==SCENE:
                    hashes.add(match[2])
            context.on("request",discover)
            app=context.pages[0]
            dev=None
            http=navigate(app,f"{bridge.ORIGIN}/scape/{SCENE}")
            recorder=Recorder(app)
            bridge.write_json(WORK/"status.json",{"http":http,"app":bridge.app_status(app)})
            print("Recorder connected",http,flush=True)
            deadline=time.monotonic()+1500
            while time.monotonic()<deadline and not app.is_closed():
                if not REQUEST.exists():
                    recorder.capture()
                    app.wait_for_timeout(95)
                    continue
                request=json.loads(REQUEST.read_text(encoding="utf-8"))
                REQUEST.unlink()
                action=request["action"]
                if action=="close":
                    break
                try:
                    if action=="start":
                        result=start_app(app)
                    elif action=="observe":
                        app.bring_to_front()
                        result=bridge.app_status(app)
                    elif action=="developer":
                        if dev is None or dev.is_closed():
                            dev=context.new_page()
                        status=navigate(dev,f"{bridge.ORIGIN}/developer/{SCENE}/?folder=%2Fworkspace%2Fagent_system")
                        bridge.terminal(dev)
                        app.bring_to_front()
                        result={"http":status,"terminal":True,"builds":len(hashes)}
                    elif action=="video_start":
                        result=recorder.begin(request["label"])
                    elif action=="video_end":
                        result=recorder.finish()
                    elif action=="test":
                        if dev is None or not hashes:
                            raise RuntimeError("Developer terminal unavailable")
                        result=run_remote(context,app,dev,hashes,recorder,request.get("argv",[]))
                        result["app_after_test"]=bridge.app_status(app)
                    else:
                        raise RuntimeError("Unknown browser action")
                except (RuntimeError,Error,subprocess.SubprocessError) as exc:
                    result={"error":f"{type(exc).__name__}: {str(exc).splitlines()[0]}"}
                name=request.get("name",action)
                bridge.write_json(WORK/f"result-{name}.json",result)
                print(name,{k:v for k,v in result.items() if k!="output"},flush=True)
        finally:
            context.close()


if __name__=="__main__":
    main()
