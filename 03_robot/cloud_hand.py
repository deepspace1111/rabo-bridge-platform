import time, traceback, urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))
from rabo_robolib import LbotDualArm

rb = LbotDualArm(mode="sim")
H = rb.left_hand
print("methods", [m for m in dir(H) if not m.startswith("_")], flush=True)
for tag, fn in (("open_nb", lambda: H.open(blocking=False)),
                ("close_nb", lambda: H.close(blocking=False)),
                ("clench", lambda: H.clench(blocking=False)),
                ("get_clench", lambda: H.get_clench())):
    try:
        print(tag, "->", fn(), flush=True)
    except Exception:
        print(tag, "EXC", traceback.format_exc()[-200:], flush=True)
    time.sleep(2.0)
try:
    print("angles", H.get_joint_angles(), flush=True)
except Exception:
    print("angles EXC", traceback.format_exc()[-200:], flush=True)
print("DONE", flush=True)
