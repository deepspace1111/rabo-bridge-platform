import os, time, json, urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))

from rabo_robolib import LbotDualArm

rb = LbotDualArm(mode="sim")
L = rb.left_arm
L.enable()
time.sleep(1.0)
PI = 3.14159265358979

res = []
for x in (0.13, 0.23):
    for z in (-0.38, -0.41, -0.44, -0.47):
        ok = L.move_to(x, 0.14, z, 0.0, -PI / 2, 0.0, blocking=True)
        time.sleep(0.12)
        ap, rp = L.get_pose()
        err = 1000 * max(abs(ap[0] - x), abs(ap[1] - 0.14), abs(ap[2] - z))
        rec = {"x": x, "z": z, "ok": bool(ok), "p": [round(v, 3) for v in ap],
               "rpy": [round(v, 2) for v in rp], "err": round(err, 1)}
        res.append(rec)
        print(rec, flush=True)

open("/tmp/topdown.json", "w").write(json.dumps(res, ensure_ascii=False, indent=1))
print("DONE", flush=True)
