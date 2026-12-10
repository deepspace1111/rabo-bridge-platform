"""Run a single placement at the first forward target, then raise the wrist."""
import argparse
import json
import math
from pathlib import Path
import runpy

CODE = Path(__file__).resolve().parent
api = runpy.run_path(str(CODE / "retest.py"))
run_stage, make_plan = api["run_stage"], api["make_plan"]
last, support, write_json = api["last"], api["support"], api["write_json"]


def run(directory, summary, distance_mm):
    path = directory / "summary.json"
    events, state = run_stage(directory, "grasp", "grasp.py", argv=["--hold-at-mm", "40"])
    summary["grasp"] = last(events, "stage", "hold")
    write_json(path, summary)
    if not summary["grasp"].get("passed") or not state["held"]:
        raise RuntimeError("Grasp did not stabilize")
    stage = f"forward-{distance_mm}"
    plan = make_plan(directory, stage, state, "plan_forward_carry.py", ["--distance-mm", str(distance_mm)])
    if plan["planned_stop"]:
        raise RuntimeError(f"Forward path stops before the target: {plan['planned_stop']}")
    events, state = run_stage(directory, stage, "carry_continue.py", plan)
    summary["forward"] = last(events, "phase", "forward_carry")
    write_json(path, summary)
    if not summary["forward"].get("passed") or not state["held"]:
        raise RuntimeError("Forward carry did not remain stable")
    _, state = run_stage(directory, "observe-for-placement", "capture.py")
    if not state["held"]:
        raise RuntimeError("No brick held at the forward target")
    place_and_rotate(directory, summary, state)


def place_and_rotate(directory, summary, state):
    target = state["bricks"]["prop2"][0]
    plan = make_plan(directory, "place", state, "plan_place_current.py")
    events, state = run_stage(directory, "place", "place_unload.py", plan)
    summary["placement"] = last(events, "stage", "result")
    summary["table_contact"] = last(events, "stage", "on_table")
    summary["release"] = last(events, "stage", "release_unload")
    summary["table_supported"] = support(state)
    summary["placement_error_mm"] = 1000 * math.dist(state["bricks"]["prop2"][0][:2], target[:2])
    write_json(directory / "summary.json", summary)
    if not summary["table_supported"]:
        raise RuntimeError("Brick has no verified table support")
    plan = make_plan(directory, "upward-wrist", state, "plan_wrist_up.py")
    events, state = run_stage(directory, "upward-wrist", "wrist_up.py", plan)
    summary["upward_wrist"] = last(events, "stage", "wrist_result")
    summary["table_supported"] = support(state)
    summary["placement_error_mm"] = 1000 * math.dist(state["bricks"]["prop2"][0][:2], target[:2])
    if not summary["upward_wrist"].get("passed") or not summary["table_supported"]:
        raise RuntimeError("Final wrist position or stable support could not be verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--distance-mm", type=int, default=70)
    parser.add_argument("--record", choices=("round-01", "round-02", "round-03"))
    args = parser.parse_args()
    if args.distance_mm <= 0:
        parser.error("--distance-mm must be positive")
    if not api["TAG"]:
        raise SystemExit("Set RABO_FORWARD_RUN to a new trial name")
    name = "trial-01" if args.distance_mm == 70 else f"trial-forward-{args.distance_mm}"
    directory = api["EVIDENCE"] / name
    directory.mkdir(parents=True)
    path = directory / "summary.json"
    summary = {"requested_forward_mm": args.distance_mm}
    recording = False
    try:
        api["prepare_browser"]()
        if args.record:
            api["browser"]("video_start", f"{name}-record-start", label=args.record)
            recording = True
        run(directory, summary, args.distance_mm)
    except Exception as error:
        summary["error"] = str(error)
        raise
    finally:
        if recording:
            try:
                summary["video"] = api["browser"]("video_end", f"{name}-record-end")
            except RuntimeError as error:
                summary["video_error"] = str(error)
        write_json(path, summary)
        print(json.dumps(summary, ensure_ascii=False), flush=True)
