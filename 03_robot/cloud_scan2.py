import os, time, json, urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))

from rabo_robolib import LbotDualArm

rb = LbotDualArm(mode="sim")
L = rb.left_arm
L.enable()
time.sleep(1.0)

res = []
for x in (0.045, 0.060, 0.075, 0.090):
    for z in (-0.470, -0.490, -0.505, -0.520, -0.527):
        ok = L.move_to(x, 0.14, z, 0.0, 0.0, 0.0, blocking=True)
        time.sleep(0.12)
        ap, _ = L.get_pose()
        err = 1000 * max(abs(ap[0] - x), abs(ap[1] - 0.14), abs(ap[2] - z))
        rec = {"x": x, "z": z, "ok": bool(ok), "p": [round(v, 3) for v in ap], "err": round(err, 1)}
        res.append(rec)
        print(rec, flush=True)

open("/tmp/scan2.json", "w").write(json.dumps(res, ensure_ascii=False, indent=1))
print("DONE", flush=True)
