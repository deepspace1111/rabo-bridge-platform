import os, time, json, urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))

import rclpy
from geometry_msgs.msg import PoseStamped
from rabo_robolib import LbotDualArm

NS = os.environ.get("ROS2_NAMESPACE", "")
rb = LbotDualArm(mode="sim")
L, H = rb.left_arm, rb.left_hand
L.enable()
time.sleep(0.8)

node = rclpy.create_node("push", namespace=NS)
P = {}
for nm, ty in node.get_topic_names_and_types():
    if nm.endswith("/pose") and any("PoseStamped" in x for x in ty):
        k = nm.split("/")[-3]
        node.create_subscription(PoseStamped, nm, lambda m, k=k: P.__setitem__(k, (m.pose.position.x, m.pose.position.y, m.pose.position.z)), 10)

def spin(sec=0.5):
    t0 = time.time()
    while time.time() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.05)
    return dict(P)

PI = 3.14159265358979
B = spin(1.5)
TGT = "red_q0dq9r"
bx, by, bz = B[TGT]
print("tgt", [round(v, 4) for v in (bx, by, bz)], flush=True)
H.close(blocking=False)
time.sleep(0.8)

def mv(x, y, z, tag, pitch=-PI / 2):
    ok = L.move_to(x, y, z, 0.0, pitch, 0.0, blocking=True)
    time.sleep(0.2)
    ap = L.get_pose()[0]
    q = spin(0.4)[TGT]
    print(tag, bool(ok), [round(v, 3) for v in ap], "blk", [round(v, 3) for v in q], flush=True)
    return q

q0 = spin(0.4)[TGT]
# put closed fingers right at block centre height, then sweep through in +x
mv(bx - 0.13, by, -0.50, "pre")
q1 = mv(bx - 0.13 + 0.04, by, -0.50, "sweep1")
q2 = mv(bx - 0.13 + 0.10, by, -0.50, "sweep2")
q3 = mv(bx - 0.13 + 0.16, by, -0.50, "sweep3")

# vertical stab straight down into the block
mv(bx + 0.03, by, -0.40, "above", pitch=-PI / 2)
q4 = mv(bx + 0.03, by, -0.55, "stab")

moved = max(abs(q[0] - q0[0]), abs(q[1] - q0[1]), abs(q[2] - q0[2])) * 1000
print("MAX_MOVE_mm", round(moved, 1), flush=True)
open("/tmp/push.json", "w").write(json.dumps({"q0": q0, "q4": q4, "moved": moved}, ensure_ascii=False))
print("DONE", flush=True)
