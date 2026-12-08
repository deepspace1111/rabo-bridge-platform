import os, time, json
import urllib.request
def _no_net(*a, **k):
    raise OSError("offline")
urllib.request.urlopen = _no_net

from rabo_robolib import LbotDualArm

rb = LbotDualArm(mode="sim")
L = rb.left_arm
L.enable()
time.sleep(1.0)

OFF = (-0.13, 0.0, 1.2515)   # world = base + OFF

def wait(t=12.0):
    t0 = time.time()
    try:
        while L.is_moving():
            if time.time() - t0 > t:
                break
            time.sleep(0.05)
    except Exception:
        time.sleep(0.8)
    time.sleep(0.35)

p0, rpy0 = L.get_pose()
rows = []

def probe(tag, wx, wy, wz):
    bx, by, bz = wx - OFF[0], wy - OFF[1], wz - OFF[2]
    rec = {"tag": tag, "world": [round(wx, 3), round(wy, 3), round(wz, 3)]}
    try:
        L.move_to(bx, by, bz, *rpy0)
        wait()
        ap, _ = L.get_pose()
        d = (((ap[0] - bx) ** 2 + (ap[1] - by) ** 2 + (ap[2] - bz) ** 2) ** 0.5) * 1000
        rec["err_mm"] = round(d, 1)
        rec["reached"] = bool(d < 3.0)
        rec["actual_base"] = [round(v, 4) for v in ap]
    except Exception as e:
        rec["reached"] = False
        rec["err"] = str(e)[:120]
    rows.append(rec)
    print(tag, rec.get("reached"), rec.get("err_mm"), flush=True)
    return rec

B = [("blue", 0.20, 0.14), ("blue_nqt79r", 0.10, 0.32), ("green", 0.10, 0.08),
     ("red", 0.20, 0.08), ("red_f53hme", 0.10, 0.26), ("red_jz8nbe", 0.10, 0.20),
     ("red_q0dq9r", 0.10, 0.14), ("yellow", 0.20, 0.20), ("yellow_7mendl", 0.20, 0.32),
     ("yellow_71v07g", 0.20, 0.26)]

for name, x, y in B:
    probe("pick/hover/" + name, x, y, 0.83)
for name in ["red_jz8nbe", "red_q0dq9r", "blue", "yellow"]:
    x, y = dict((n, (a, b)) for n, a, b in B)[name]
    probe("pick/grasp/" + name, x, y, 0.745)

for cx in (0.26, 0.28, 0.30, 0.305):
    probe("tower_z75/x%.3f" % cx, cx, 0.20, 0.75)
    probe("tower_z80/x%.3f" % cx, cx, 0.20, 0.80)

try:
    L.move_to(p0[0], p0[1], p0[2], *rpy0)
    wait()
except Exception:
    pass

open("/tmp/reach3.json", "w").write(json.dumps({"rpy": list(rpy0), "rows": rows}, ensure_ascii=False, indent=1))
print("WROTE")
