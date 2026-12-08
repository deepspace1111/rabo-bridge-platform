#!/usr/bin/env python3
"""dump_joint_states.py —— 云端运行，把某一时刻的全部关节角存成 JSON。

为什么需要它：平台的手没有位姿回传，`move_to` 打的又是腕部而不是爪心。
把 joint_states 拉回本机，用同款 MJCF 跑一次 FK（03_robot/fk_fingertip.py），
就能算出手指到底在哪，不用相机、不用猜。

用法（云端）：
    python3 -u dump_joint_states.py                    # 采 2 秒，写 /tmp/js.json
    python3 -u dump_joint_states.py /tmp/js2.json 3    # 自定义路径与时长

配合动作（推荐姿势）：臂已到位、**合爪之前**采样一次；合爪之后再采一次，
两次一比就知道手指到底动了多少。
"""
import json
import os
import sys
import time

import urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

NS = os.environ.get("ROS2_NAMESPACE", "").strip("/")
OUT = sys.argv[1] if len(sys.argv) > 1 else "/tmp/js.json"
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 2.0


class Dumper(Node):
    def __init__(self):
        super().__init__("js_dump")
        self.joints = {}
        self.seen = []
        topics = []
        for side in ("arm_left", "arm_right"):
            t = f"/{NS}/{side}/joint_states" if NS else f"/{side}/joint_states"
            topics.append(t)
            self.create_subscription(JointState, t, self.cb, 10)
        self.topics = topics

    def cb(self, msg):
        stamp = f"{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}"
        for name, pos in zip(msg.name, msg.position):
            self.joints[name] = float(pos)
        self.seen.append((msg.header.frame_id or "-", stamp, len(msg.name)))


def main():
    rclpy.init()
    node = Dumper()
    print(f"ns      = {NS or '(空，用根命名空间)'}")
    print(f"订阅    = {node.topics}")
    deadline = time.time() + DUR
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    payload = {
        "ns": NS,
        "stamp": time.time(),
        "frames": [{"frame": f, "stamp": s, "n": n} for f, s, n in node.seen[-4:]],
        "joints": node.joints,
    }
    with open(OUT, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, ensure_ascii=False, indent=1, sort_keys=True)
    print(f"关节数  = {len(node.joints)}")
    print(f"消息数  = {len(node.seen)}")
    print(f"写出    = {OUT}")
    print("预览    =", json.dumps(dict(list(node.joints.items())[:8]), ensure_ascii=False))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
