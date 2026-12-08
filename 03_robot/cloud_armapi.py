import os, urllib.request
urllib.request.urlopen = lambda *a, **k: (_ for _ in ()).throw(OSError("offline"))
from rabo_robolib import LbotDualArm

rb = LbotDualArm(mode="sim")
L = rb.left_arm
print([m for m in dir(L) if not m.startswith("_")], flush=True)
print("POSE", L.get_pose(), flush=True)
try:
    print("MODE", L.get_mode(), flush=True)
except Exception as e:
    print("mode err", repr(e)[:60], flush=True)
rb.shutdown()
