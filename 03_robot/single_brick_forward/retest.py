"""Run three recorded simulator trials from the saved single-brick procedure."""
import argparse
import ast
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time

CODE = Path(__file__).resolve().parent
ROOT = CODE.parents[1]
TAG = os.environ.get("RABO_FORWARD_RUN", "")
if TAG and not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", TAG):
    raise ValueError("RABO_FORWARD_RUN must be a simple name")
SUBDIR = Path(TAG) if TAG else Path()
WORK = ROOT/".workbuddy"/"single_brick_forward_retest"/SUBDIR
EVIDENCE = ROOT/"04_evidence"/"single_brick_forward_retest"/SUBDIR
REQUEST = WORK/"command.json"
REST_Z = .7248922


def write_json(path, data):
    temporary=path.with_suffix(".tmp")
    temporary.write_text(json.dumps(data,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    temporary.replace(path)


def browser(action, name, **options):
    out=WORK/f"result-{name}.json"
    if out.exists():
        raise RuntimeError(f"Result already exists: {name}")
    if REQUEST.exists():
        raise RuntimeError("The browser already has a pending action")
    write_json(REQUEST,{"action":action,"name":name,**options})
    deadline=time.monotonic()+175.
    while time.monotonic()<deadline:
        if out.exists():
            result=json.loads(out.read_text(encoding="utf-8"))
            if "error" in result:
                raise RuntimeError(result["error"])
            return result
        time.sleep(.24)
    raise RuntimeError("The browser has not returned a result")


def prepare_payload(filename, plan, argv):
    source=(CODE/filename).read_text(encoding="utf-8")
    if plan is not None:
        tree=ast.parse(source)
        param=next(n for n in tree.body if isinstance(n,ast.Assign)
                   and any(isinstance(t,ast.Name) and t.id=="PLAN" for t in n.targets))
        lines=source.splitlines()
        lines[param.lineno-1:param.end_lineno]=["PLAN = "+repr(plan)]
        source="\n".join(lines)+"\n"
    capture=(CODE/"capture.py").read_text(encoding="utf-8")
    if filename=="capture.py":
        body=capture
    else:
        entry="main" if filename.startswith("carry") else "run"
        body=f"""import json
import sys
sys.argv = [sys.argv[0], *{argv!r}]
space = {{"__name__": "saved_controller"}}
exec(compile({source!r}, {filename!r}, "exec"), space)
code = space[{entry!r}]()
print(json.dumps({{"controller_exit": code}}), flush=True)
try:
    exec(compile({capture!r}, "capture.py", "exec"), {{"__name__": "__main__"}})
except SystemExit:
    pass
"""
    payload=WORK/"payload.py"
    compile(body,str(payload),"exec")
    payload.write_text(body,encoding="utf-8")


def run_stage(directory, label, filename, plan=None, argv=()):
    label=f"{directory.name}-{label}"
    prepare_payload(filename,plan,list(argv))
    for upload in range(1,4):
        result=browser("test",f"{label}-{upload}")
        text=result.get("output","")
        (directory/f"{label}-{upload}.log").write_text(text,encoding="utf-8")
        transport_error=any(flag in text for flag in ("base64: invalid input","gzip: stdin:",": FAILED"))
        if not transport_error or '"stage"' in text or '"phase"' in text:
            break
    events=[]
    for line in text.splitlines():
        if line.startswith("{"):
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    state=next((x for x in reversed(events) if "held" in x and "bricks" in x),None)
    if state is None:
        raise RuntimeError(f"No live state captured at {label}")
    write_json(directory/f"{label}-state.json",state)
    return events,state


def make_plan(directory, stage, state, planner, options=()):
    source=directory/f"{stage}-start.json"
    destination=directory/f"{stage}-plan.json"
    write_json(source,state)
    child=subprocess.run([sys.executable,str(CODE/planner),"--start",str(source),
                          "--output",str(destination),*options],
                         cwd=ROOT,text=True,capture_output=True,timeout=30)
    (directory/f"{stage}-plan.log").write_text(child.stdout+child.stderr,encoding="utf-8")
    if child.returncode!=0:
        raise RuntimeError(child.stderr.strip().splitlines()[-1] if child.stderr.strip() else
                           child.stdout.strip() or f"The {stage} route was blocked")
    return json.loads(destination.read_text(encoding="utf-8"))


def last(events,key,value):
    return next((x for x in reversed(events) if x.get(key)==value),{})


def support(state):
    target=state["bricks"].get("prop2")
    if not target:
        return False
    xyz,(x,y,z,w)=target
    vertical=max(abs(2*(x*z-y*w)),abs(2*(y*z+x*w)),abs(1-2*(x*x+y*y)))
    return abs(xyz[2]-REST_Z)<.003 and vertical>.996 and state["brick_drift_mm"]<=2.


def round_trip(directory, result):
    events,state=run_stage(directory,"grasp","grasp.py",argv=["--hold-at-mm","40"])
    result["grasp"]=last(events,"stage","hold")
    if not result["grasp"].get("passed") or not state["held"]:
        result["stop"]="Grasp did not stabilize"
        return
    for distance, stage in [(70,"forward-70"),(50,"forward-50")]:
        plan=make_plan(directory,stage,state,"plan_forward_carry.py",["--distance-mm",str(distance)])
        events,state=run_stage(directory,stage,"carry_continue.py",plan)
        result[stage]=last(events,"phase","forward_carry")
        if not state["held"]:
            result["stop"]="Grasp did not pass the stability check after forward transport"
            return
        if distance==70 and not result[stage].get("passed"):
            result["stop"]="Initial forward segment reached a protection limit"
            return
    before=state["bricks"]["prop2"][0]
    plan=make_plan(directory,"place",state,"plan_place_current.py")
    events,state=run_stage(directory,"place","place.py",plan)
    result["place"]=last(events,"stage","result")
    result["release_commanded"]=any(e.get("stage")=="release_thumb" for e in events)
    result["table_supported"]=support(state)
    result["controlled_placement"]=(result["place"].get("placed",False) and
           result["place"].get("retreat_ok",False) and result["release_commanded"] and result["table_supported"])
    if result["table_supported"] and not result["place"].get("retreat_ok"):
        try:
            withdraw=make_plan(directory,"withdraw",state,"plan_place_withdraw.py",
                               ["--place-plan",str(directory/"place-plan.json")])
            events,state=run_stage(directory,"withdraw","withdraw.py",withdraw)
            result["withdraw"]=last(events,"stage","result")
            result["table_supported"]=support(state)
        except RuntimeError as error:
            result["withdraw_error"]=str(error)
    final=state["bricks"].get("prop2")
    if final:
        result["final_xyz_m"]=final[0]
        result["landing_xy_error_mm"]=1000*math.dist(final[0][:2],before[:2])


def prepare_browser():
    if (WORK/"ready.json").exists():
        return
    driver=WORK/"status.json"
    deadline=time.monotonic()+30
    while not driver.exists() and time.monotonic()<deadline:
        time.sleep(.25)
    if not driver.exists():
        raise SystemExit("Start record_platform.py in the signed-in desktop browser first")
    if not (WORK/"result-bootstrap-start.json").exists():
        browser("start","bootstrap-start")
    for n in range(1,19):
        status=browser("observe",f"bootstrap-observe-{n}")
        if status.get("clock") is not None:
            break
        if status.get("app_state")=="ready_to_start":
            browser("start",f"bootstrap-retry-start-{n}")
        time.sleep(1)
    else:
        raise RuntimeError("The simulator clock is not running")
    dev=browser("developer","bootstrap-developer")
    if not dev.get("terminal") or not dev.get("builds"):
        raise RuntimeError("The simulation's developer terminal did not connect")
    write_json(WORK/"ready.json",{"scene":"running","terminal":True})


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rounds",type=int,choices=(1,2,3),default=3)
    parser.add_argument("--prepare",action="store_true")
    parser.add_argument("--no-video",action="store_true")
    args=parser.parse_args()
    prepare_browser()
    if args.prepare:
        print("Simulator and developer terminal are ready",flush=True)
        return
    EVIDENCE.mkdir(parents=True,exist_ok=True)
    trials=[]
    for n in range(1,args.rounds+1):
        directory=EVIDENCE/f"round-{n:02d}"
        directory.mkdir(exist_ok=False)
        result={"trial":n}
        if not args.no_video:
            browser("video_start",f"{directory.name}-record-start",label=directory.name)
        try:
            round_trip(directory,result)
        except (RuntimeError,subprocess.SubprocessError) as error:
            result["error"]=str(error)
        finally:
            if not args.no_video:
                video=browser("video_end",f"{directory.name}-record-end")
                result["video"]={**video,"path":Path(video["path"]).name}
            write_json(directory/"summary.json",result)
            trials.append(result)
            write_json(EVIDENCE/"summary.json",{"trials":trials})
            print(json.dumps(result,ensure_ascii=False),flush=True)


if __name__=="__main__":
    main()
