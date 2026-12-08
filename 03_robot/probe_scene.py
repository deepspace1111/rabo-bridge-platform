"""P0 probe: dump scene facts from the official sim (read-only).

Run in the cloud workspace with the sim running:
    cd /workspace/agent_system && python3 probe_scene.py
Writes /tmp/scene.txt
"""
import os
import json
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
import tf2_ros

NS = os.environ.get("ROS2_NAMESPACE", "")


def main():
    rclpy.init()
    node = Node("probe", namespace=NS)
    out = {"namespace": NS, "topics": sorted([t for t, _ in node.get_topic_names_and_types()])}

    poses = {}
    subs = []

    def mk(name):
        def cb(msg: PoseStamped):
            p = msg.pose.position
            q = msg.pose.orientation
            poses[name] = (round(p.x, 4), round(p.y, 4), round(p.z, 4),
                           round(q.x, 4), round(q.y, 4), round(q.z, 4), round(q.w, 4))
        return cb

    for t in out["topics"]:
        if t.endswith("/pose"):
            subs.append(node.create_subscription(PoseStamped, t, mk(t), 10))

    joints = {}

    def js_cb(msg: JointState):
        joints[msg.name[0].split("_")[0] if msg.name else "?"] = dict(
            zip(msg.name, [round(v, 3) for v in msg.position]))

    node.create_subscription(JointState, "arm_left/joint_states", js_cb, 10)

    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    t0 = time.time()
    while time.time() - t0 < 8:
        rclpy.spin_once(node, timeout_sec=0.2)

    frames = {}
    for parent, child in [("world", "arm_left"), ("world", "arm_right")]:
        try:
            tr = buf.lookup_transform(parent, child, rclpy.time.Time())
            frames[f"{parent}->{child}"] = [round(tr.transform.translation.x, 4),
                                            round(tr.transform.translation.y, 4),
                                            round(tr.transform.translation.z, 4)]
        except Exception as e:
            frames[f"{parent}->{child}"] = f"ERR {type(e).__name__}"

    try:
        all_frames = [f.split(":")[1].strip() for f in buf.all_frames_as_yaml().splitlines()
                      if f.strip().endswith(":")]
    except Exception:
        all_frames = []

    out["poses"] = poses
    out["joints_sample"] = joints
    out["tf"] = frames
    out["frames"] = sorted(set(all_frames))[:80]

    with open("/tmp/scene.txt", "w") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print("wrote /tmp/scene.txt", len(poses), "poses")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
