#!/usr/bin/env python3
"""fk_fingertip.py —— 用本机 MuJoCo + 平台 joint_states 算出指尖/爪心的世界坐标。

为什么要这个工具：

* 平台的整机手**没有位姿回传**（`get_joint_angles` / `get_clench` 直接抛 AttributeError）；
* `move_to(x,y,z,r,p,y)` 打的是**腕部/法兰**，不是爪心；
* 于是"看起来对准了、实际差几厘米"这件事只能靠运动学算，不能靠猜。

两套用法：

1) 复盘模式（有 joint_states 时）——最准
       python fk_fingertip.py --js js.json --block 0.10 0.14
   js.json 由云端 `03_robot/dump_joint_states.py` 生成。

2) 规划模式（没有 joint_states 时）——用"腕部命令位姿"直接推算爪心
       python fk_fingertip.py --wrist-pose 0.13 0.20 -0.44 0 -90 0 --fingers closed
   输出"如果腕部到位在这里，爪心会落在哪里"，用来设计抓取点。

注意（本项目踩过的坑）：
    `rcd72e2_*` 是**右手**，`r136d7b_*` 是**左手**。
    名字里完全看不出来，早期误把右手偏移套在左臂上 → y 方向镜像 → 合爪必抓空。
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

try:
    import mujoco
except ImportError:
    sys.exit("需要 mujoco：pip install mujoco")

HERE = Path(__file__).resolve().parent
DEFAULT_MODEL = HERE.parent / "01_scene" / "scene_linker_x010.xml"

SIDES = {
    "left": {
        "root": "r412d23_link_c7c36cf32f",
        "wrist": "r412d23_link_c610da48be",
        "hand": {
            "palm": "r136d7b_link_2848c4d4a8",
            "thumb": "r136d7b_link_2a0b523d7a",
            "index": "r136d7b_link_c58a174e90",
            "middle": "r136d7b_link_bbef50a1fb",
            "ring": "r136d7b_link_18bb8bf370",
            "pinky": "r136d7b_link_5d106ae0c2",
        },
        "finger_prefix": "lh_",
    },
    "right": {
        "root": "rbd03eb_link_13df66db66",
        "wrist": "rbd03eb_link_6f608c6b6f",
        "hand": {
            "palm": "rcd72e2_link_88a3e0c332",
            "thumb": "rcd72e2_link_5ae49a3236",
            "index": "rcd72e2_link_a2f4f6b186",
            "middle": "rcd72e2_link_511486cf47",
            "ring": "rcd72e2_link_b10c8fa93e",
            "pinky": "rcd72e2_link_96bd30482c",
        },
        "finger_prefix": "rh_",
    },
}


def norm(s):
    return "".join(ch for ch in s.lower() if ch.isalnum())


def build_joint_map(model):
    table = {}
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        if name:
            table[name] = j
    return table, {norm(k): k for k in table}


def resolve(name, table, normed):
    if name in table:
        return table[name]
    key = norm(name)
    if key in normed:
        return table[normed[key]]
    for nk, orig in normed.items():
        if nk.endswith(key) or key.endswith(nk):
            return table[orig]
    return None


def euler_from_mat(R):
    sy = max(-1.0, min(1.0, -R[2, 0]))
    pitch = math.asin(sy)
    if abs(sy) > 0.9999:
        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0
    else:
        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def mat_from_euler(roll, pitch, yaw):
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    cz, sz = math.cos(y), math.sin(y)
    cy, sy = math.cos(p), math.sin(p)
    cx, sx = math.cos(r), math.sin(r)
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    return Rz @ Ry @ Rx


def body_pose(model, d, name):
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if bid < 0:
        return None, None
    return np.array(d.xpos[bid]), np.array(d.xmat[bid]).reshape(3, 3)


def set_fingers(model, d, side, mode):
    """把该侧手指关节统一设为 张开(min) / 闭合(max)。"""
    pref = SIDES[side]["finger_prefix"]
    touched = 0
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j)
        if not name or not name.startswith(pref):
            continue
        if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
            continue
        lo, hi = model.jnt_range[j]
        if not model.jnt_limited[j]:
            lo, hi = -1.0, 1.0
        target = lo if mode == "open" else hi
        d.qpos[model.jnt_qposadr[j]] = float(target)
        touched += 1
    return touched


def report(model, d, side, block, block_z):
    cfg = SIDES[side]
    wp, wR = body_pose(model, d, cfg["wrist"])
    if wp is None:
        sys.exit(f"模型里找不到腕部 body：{cfg['wrist']}")
    r, p, y = euler_from_mat(wR)
    print(f"[{side}] 腕部（法兰） {cfg['wrist']}")
    print(f"  world pos = ({wp[0]:+.4f}, {wp[1]:+.4f}, {wp[2]:+.4f})")
    print(f"  rpy(ZYX)  = ({r:+.2f}, {p:+.2f}, {y:+.2f}) deg")
    print()

    print("指尖 / 掌心（世界坐标；Δwrist 为腕部系下的固定工具偏移）")
    pts, locals_ = {}, {}
    for label, bname in cfg["hand"].items():
        bp, _ = body_pose(model, d, bname)
        if bp is None:
            print(f"  {label:<7} 缺失 {bname}")
            continue
        pts[label] = bp
        delta = bp - wp
        local = wR.T @ delta
        locals_[label] = local
        print(f"  {label:<7} ({bp[0]:+.4f}, {bp[1]:+.4f}, {bp[2]:+.4f})"
              f"  Δwrist=({local[0]:+.4f},{local[1]:+.4f},{local[2]:+.4f})  |Δ|={np.linalg.norm(local)*1000:6.1f} mm")

    if {"thumb", "index"}.issubset(pts):
        span = np.linalg.norm(pts["thumb"] - pts["index"]) * 1000
        center = (pts["thumb"] + pts["index"]) / 2.0
        lc = wR.T @ (center - wp)
        print()
        print("拇指-食指对捏")
        print(f"  指距     = {span:.1f} mm")
        print(f"  爪心世界 = ({center[0]:+.4f}, {center[1]:+.4f}, {center[2]:+.4f})")
        print(f"  爪心Δwrist = ({lc[0]:+.4f}, {lc[1]:+.4f}, {lc[2]:+.4f})   ← 直接抄进抓取脚本")

    if block:
        bx, by = block
        tgt = np.array([bx, by, block_z])
        print()
        print(f"目标方块中心 = ({bx:+.4f}, {by:+.4f}, {block_z:+.4f})")
        for label, bp in pts.items():
            dist = np.linalg.norm(bp - tgt) * 1000
            horiz = math.hypot(bp[0] - bx, bp[1] - by) * 1000
            print(f"  {label:<7} 距离 {dist:7.1f} mm   水平 {horiz:7.1f} mm")
        if {"thumb", "index"}.issubset(pts):
            c = (pts["thumb"] + pts["index"]) / 2.0
            print(f"  爪心     距离 {np.linalg.norm(c - tgt) * 1000:7.1f} mm"
                  f"   水平 {math.hypot(c[0] - bx, c[1] - by) * 1000:7.1f} mm")


def plan_mode(model, d, side, wrist_pose, block, block_z):
    """给定腕部命令位姿，反推爪心落点（手指取 closed 配置）。"""
    cfg = SIDES[side]
    wp0, wR0 = body_pose(model, d, cfg["wrist"])
    x, y, z, roll, pitch, yaw = wrist_pose
    R = mat_from_euler(roll, pitch, yaw)
    wp = np.array([x, y, z])

    print(f"[{side}] 规划模式：腕部命令位姿 ({x:+.4f}, {y:+.4f}, {z:+.4f})"
          f" rpy=({roll:+.1f},{pitch:+.1f},{yaw:+.1f})")
    out = {}
    for label, bname in cfg["hand"].items():
        bp0, _ = body_pose(model, d, bname)
        if bp0 is None:
            continue
        local = wR0.T @ (bp0 - wp0)
        out[label] = wp + R @ local
        print(f"  {label:<7} 预计 ({out[label][0]:+.4f}, {out[label][1]:+.4f}, {out[label][2]:+.4f})")

    if {"thumb", "index"}.issubset(out):
        c = (out["thumb"] + out["index"]) / 2.0
        span = np.linalg.norm(out["thumb"] - out["index"]) * 1000
        print(f"  爪心     预计 ({c[0]:+.4f}, {c[1]:+.4f}, {c[2]:+.4f})   指距 {span:.1f} mm")
        if block:
            bx, by = block[0], block[1]
            dz = c[2] - block_z
            dxy = math.hypot(c[0] - bx, c[1] - by)
            print(f"  与目标({bx:+.3f},{by:+.3f},{block_z:+.3f})：水平差 {dxy*1000:+.1f} mm，高度差 {dz*1000:+.1f} mm")
            print(f"  修正建议：腕部 x{'-' if c[0]>bx else '+'}{abs(c[0]-bx)*1000:.1f} mm，"
                  f"y{'-' if c[1]>by else '+'}{abs(c[1]-by)*1000:.1f} mm，"
                  f"z{'-' if c[2]>block_z else '+'}{abs(dz)*1000:.1f} mm")


def solve_mode(model, d, side, target, rpy, block_z):
    """给目标爪心位置，反推腕部命令位姿（世界系 + 基座系）。"""
    cfg = SIDES[side]
    wp0, wR0 = body_pose(model, d, cfg["wrist"])
    tp, _ = body_pose(model, d, cfg["hand"]["thumb"])
    ip, _ = body_pose(model, d, cfg["hand"]["index"])
    local = wR0.T @ (((tp + ip) / 2.0) - wp0)
    R = mat_from_euler(*rpy)
    wrist = np.array(target) - R @ local

    basep = np.array(d.xpos[body_id(model, cfg["root"])])
    base = wrist - basep

    print(f"[{side}] 求解：让爪心落在 ({target[0]:+.4f}, {target[1]:+.4f}, {target[2]:+.4f})")
    print(f"  腕部 rpy 取 ({rpy[0]:+.0f}, {rpy[1]:+.0f}, {rpy[2]:+.0f}) deg")
    print(f"  爪心偏移 Δwrist = ({local[0]:+.4f}, {local[1]:+.4f}, {local[2]:+.4f})")
    print(f"  腕部世界坐标 = ({wrist[0]:+.4f}, {wrist[1]:+.4f}, {wrist[2]:+.4f})")
    print(f"  腕部基座系   = ({base[0]:+.4f}, {base[1]:+.4f}, {base[2]:+.4f})   ← 这个直接喂 move_to")
    print()
    print("  说明：move_to 的 xyz 用的是**基座系**（原点在左臂根），世界系 = 基座系 + 臂根世界位置。")
    print(f"  臂根世界位置 = ({basep[0]:+.4f}, {basep[1]:+.4f}, {basep[2]:+.4f})")


def body_id(model, name):
    bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    if bid < 0:
        sys.exit(f"模型里找不到 body：{name}")
    return bid


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--solve", nargs=3, type=float, metavar=("X", "Y", "Z"),
                    help="反向求解：给定爪心世界坐标，求腕部命令位姿")
    ap.add_argument("--rpy", nargs=3, type=float, default=[0.0, 0.0, 0.0],
                    help="配合 --solve：腕部姿态，单位 deg，默认 0 0 0（指尖朝下）")
    ap.add_argument("--js", help="joint_states JSON（复盘模式）")
    ap.add_argument("--wrist-pose", nargs=6, type=float, metavar=("X", "Y", "Z", "R", "P", "Y"),
                    help="腕部命令位姿（规划模式），单位 m / deg")
    ap.add_argument("--side", choices=sorted(SIDES), default="left")
    ap.add_argument("--model", default=str(DEFAULT_MODEL))
    ap.add_argument("--fingers", choices=["asis", "open", "closed"], default="asis",
                    help="手指配置；复盘模式默认沿用 joint_states，规划模式建议 closed")
    ap.add_argument("--block", nargs=2, type=float, metavar=("X", "Y"))
    ap.add_argument("--block-z", type=float, default=0.7249)
    args = ap.parse_args()
    if not args.js and not args.wrist_pose and not args.solve:
        ap.error("至少给 --js / --wrist-pose / --solve 之一")

    model = mujoco.MjModel.from_xml_path(args.model)
    d = mujoco.MjData(model)
    table, normed = build_joint_map(model)

    applied, missed = 0, []
    if args.js:
        raw = json.loads(Path(args.js).read_text(encoding="utf-8"))
        joints = raw.get("joints") or raw
        if not isinstance(joints, dict):
            sys.exit("js.json 格式不对：需要 {'joints': {name: value}}")
        for name, val in joints.items():
            j = resolve(name, table, normed)
            if j is None:
                missed.append(name)
                continue
            if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                continue
            d.qpos[model.jnt_qposadr[j]] = float(val)
            applied += 1
        print(f"model  : {args.model}")
        print(f"ns     : {raw.get('ns', '-')}")
        print(f"joints : 应用 {applied} 个" + (f"，未匹配 {len(missed)}: {missed[:6]}" if missed else ""))
        print()

    mode = args.fingers
    if mode == "asis" and args.wrist_pose:
        mode = "closed"
    if mode != "asis":
        n = set_fingers(model, d, args.side, mode)
        print(f"手指   : 全部置 {mode}（{n} 个关节）")

    mujoco.mj_forward(model, d)

    if args.wrist_pose:
        plan_mode(model, d, args.side, args.wrist_pose, args.block, args.block_z)
    elif args.solve:
        solve_mode(model, d, args.side, args.solve, args.rpy, args.block_z)
    else:
        report(model, d, args.side, args.block, args.block_z)

    print()
    print("提示：Δwrist 与腕部朝向无关，是固定值；把它加到 move_to 的目标上，就是爪心落点。")


if __name__ == "__main__":
    main()
