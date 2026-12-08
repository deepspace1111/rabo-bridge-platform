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

node = rclpy.create_node("ys", namespace=NS)
P = {}
for nm, ty in node.get_topic_names_and_types():
    if nm.endswith("/pose") and any("PoseStamped" in x for x in ty):
        k = nm.split("/")[-3]
        node.create_subscription(PoseStamped, nm, lambda m, k=k: P.__setitem__(k, (m.pose.position.x, m.pose.position.y, m.pose.position.z)), 10)

def spin(sec=0.4):
    t0 = time.time()
    while time.time() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.05)
    return dict(P)

PI = 3.14159265358979
PITCH = -PI / 2
OFFX = -0.03
TGT = "red_q0dq9r"

def go(x, y, z, tol=6):
    ok = L.move_to(x, y, z, 0.0, PITCH, 0.0, blocking=True)
    time.sleep(0.1)
    ap, rp = L.get_pose()
    err = 1000 * max(abs(ap[0] - x), abs(ap[1] - y), abs(ap[2] - z))
    return bool(ok) and err < tol, ap

try:
    H.set_force([0.8] * 6); H.set_speed([0.35] * 6)
except Exception:
    pass

res = []
for dy in (0.0, 0.03, 0.06):
    B = spin(0.8)
    bx, by, bz = B[TGT]
    if bz < 0.5:
        print("block lost, skip", flush=True)
        break
    L.home()
    time.sleep(2.0)
    H.open(blocking=False)
    time.sleep(0.8)
    TX, TY = bx - OFFX, by + dy
    ok1, _ = go(TX, TY, -0.30)
    ok2, _ = go(TX, TY, -0.45) if ok1 else (False, None)
    H.close(blocking=False)
    time.sleep(1.7)
    go(TX, TY, -0.26)
    time.sleep(1.0)
    q = spin(0.8)[TGT]
    dz = (q[2] - bz) * 1000
    rec = {"dy": dy, "ok": [ok1, ok2], "dz": round(dz, 1), "after": [round(v, 3) for v in q]}
    res.append(rec)
    print(rec, flush=True)
    if abs(dz) > 8:
        print("GRASPED", flush=True)
        break

open("/tmp/ysweep.json", "w").write(json.dumps(res, ensure_ascii=False, indent=1))
print("DONE", flush=True)
