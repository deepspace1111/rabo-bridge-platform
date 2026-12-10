from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motion import CONFIG_ROOT, Arm, append_log, load_json
from pick_place import load_point, load_task, pick, place


def validate(pairs: list[dict], side: str) -> None:
    problems: list[str] = []
    for index, pair in enumerate(pairs, start=1):
        for key in ("pick", "place"):
            name = pair.get(key)
            if not name:
                problems.append(f"第 {index} 组缺少 {key} 字段")
                continue
            try:
                load_point(name, side)
            except (KeyError, ValueError) as exc:
                problems.append(f"第 {index} 组：{exc}")
    if problems:
        raise RuntimeError("示教点位不完整：\n  " + "\n  ".join(problems))


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="4-3-2-1 金字塔主流程；默认 dry-run")
    parser.add_argument("--arm", choices=("left", "right"), default="right")
    parser.add_argument("--controller-ip", default="192.168.10.21")
    parser.add_argument("--start", type=int, default=1, help="从第几块开始，1 起")
    parser.add_argument("--count", type=int, help="只跑几块")
    parser.add_argument("--pause", type=float, default=0.5, help="两块之间的间隔秒数")
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args(argv)

    try:
        task = load_task()
        pairs = list(task["order"])
        if not 1 <= args.start <= len(pairs):
            raise ValueError(f"--start 必须在 1..{len(pairs)}")
        end = len(pairs) if args.count is None else min(len(pairs), args.start - 1 + args.count)
        selected = pairs[args.start - 1 : end]
        validate(selected, args.arm)

        print(f"计划：{len(selected)} 块，臂={args.arm}，模式={'执行' if args.execute else 'dry-run'}")
        print(f"方块 {task['cube_m'] * 100:.0f} cm，层分布 {task['layers']}")
        for index, pair in enumerate(selected, start=args.start):
            print(f"  {index:02d}  {pair['pick']} → {pair['place']}")

        started = time.time()
        done = 0
        with Arm(args.arm, args.controller_ip) as arm:
            for index, pair in enumerate(selected, start=args.start):
                print(f"\n===== 第 {index}/{len(pairs)} 块 =====")
                pick(arm, pair["pick"], task, execute=args.execute)
                place(arm, pair["place"], task, execute=args.execute)
                done += 1
                if args.pause > 0:
                    time.sleep(args.pause)
        append_log(
            "build.jsonl",
            {
                "arm": args.arm,
                "start": args.start,
                "done": done,
                "execute": args.execute,
                "elapsed_s": round(time.time() - started, 2),
                "at": time.time(),
            },
        )
        print(f"\n完成 {done} 块，用时 {time.time() - started:.1f} s")
        return 0
    except (RuntimeError, ValueError, KeyError, FileNotFoundError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
