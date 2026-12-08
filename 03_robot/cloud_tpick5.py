import os, time, json, urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))

import rclpy
import numpy as np
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from rabo_robolib import LbotDualArm

NS = os.environ.get("ROS2_NAMESPACE", "")
rb = LbotDualArm(mode="sim")
L, H = rb.left_arm, rb.left_hand
L.enable()
time.sleep(0.8)

node = rclpy.create_node("tp5", namespace=NS)
P, IMG = {}, {}
for nm, ty in node.get_topic_names_and_types():
    if nm.endswith("/pose") and any("PoseStamped" in x for x in ty):
        k = nm.split("/")[-3]
        node.create_subscription(PoseStamped, nm, lambda m, k=k: P.__setitem__(k, (m.pose.position.x, m.pose.position.y, m.pose.position.z)), 10)
    if any("sensor_msgs/msg/Image" in x for x in ty) and ("cam_side" in nm or "cam_top" in nm):
        k = "side" if "side" in nm else "top"
        node.create_subscription(Image, nm, lambda m, k=k: IMG.__setitem__(k, m), 2)

def spin(sec=0.4):
    t0 = time.time()
    while time.time() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.05)
    return dict(P)

def snap(tag):
    IMG.clear()
    t0 = time.time()
    while time.time() - t0 < 7 and len(IMG) < 2:
        rclpy.spin_once(node, timeout_sec=0.05)
    try:
        import cv2
        for k, m in IMG.items():
            a = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(m.height, m.width, -1)
            cv2.imwrite("/tmp/%s_%s.png" % (tag, k), a[:, :, ::-1])
        print("SNAP", tag, list(IMG), flush=True)
    except Exception as e:
        print("snapfail", repr(e)[:60], flush=True)

PI = 3.14159265358979
PITCH = -PI / 2
OFFX = -0.03

B = spin(1.4)
TGT = "blue"
bx, by, bz = B[TGT]
print("tgt", TGT, [round(v, 4) for v in (bx, by, bz)], flush=True)
try:
    H.set_force([0.8] * 6); H.set_speed([0.35] * 6)
except Exception:
    pass

def go(x, y, z, tag, tol=6, pitch=PITCH):
    ok = L.move_to(x, y, z, 0.0, pitch, 0.0, blocking=True)
    time.sleep(0.1)
    ap, rp = L.get_pose()
    err = 1000 * max(abs(ap[0] - x), abs(ap[1] - y), abs(ap[2] - z))
    print(tag, bool(ok), [round(v, 3) for v in ap], "yaw", round(rp[2], 2), "err", round(err, 1), flush=True)
    return bool(ok) and err < tol

TX, TY = bx - OFFX, by
H.open(blocking=False)
time.sleep(0.9)

okH = False
for att in range(1, 4):
    go(TX, TY, -0.34, "hover#%d" % att)
    ap = L.get_pose()[0]
    if abs(ap[0] - TX) < 0.006 and abs(ap[2] + 0.34) < 0.006:
        okH = True
        break
    L.home()
    time.sleep(2.0)
print("hover_ok", okH, flush=True)

moved = False
z = -0.36
while okH and z > -0.462:
    z -= 0.006
    if not go(TX, TY, z, "d%.3f" % z):
        print("stop at", round(z, 3), flush=True)
        break
    zb = spin(0.35)[TGT][2]
    d = (zb - bz) * 1000
    if abs(d) > 1.5:
        print("BLOCK MOVED", round(d, 1), "at z", round(z, 3), flush=True)
        moved = True
        break

snap("guard")
if okH and not moved:
    H.close(blocking=False)
    time.sleep(1.8)
    snap("closed")
    go(TX, TY, -0.30, "lift")
    time.sleep(1.2)
    z3 = spin(0.9)[TGT][2]
    print("dz_mm", round((z3 - bz) * 1000, 1), flush=True)
    snap("lift")
open("/tmp/tpick5.json", "w").write(json.dumps({"hover_ok": okH, "z": z, "moved": moved}, ensure_ascii=False))
print("DONE", flush=True)
