import os, time, json
import urllib.request
def _no_net(*a, **k):
    raise OSError("offline")
urllib.request.urlopen = _no_net

import rclpy
from sensor_msgs.msg import Image

NS = os.environ.get("ROS2_NAMESPACE", "")
rclpy.init()
node = rclpy.create_node("snap", namespace=NS)

WANT = ["cam_top", "cam_side"]
got = {}

def mk(k):
    def f(m):
        if k in got:
            return
        buf = bytes(m.data)
        got[k] = (m.width, m.height, m.encoding, buf)
        try:
            import numpy as np
            arr = np.frombuffer(buf, dtype=np.uint8)
            if m.encoding in ("rgb8", "bgr8"):
                arr = arr.reshape(m.height, m.width, 3)
                try:
                    import cv2
                    if m.encoding == "rgb8":
                        arr = arr[:, :, ::-1]
                    cv2.imwrite("/tmp/%s.png" % k, arr)
                except Exception:
                    from PIL import Image as I
                    if m.encoding == "rgb8":
                        arr = arr[:, :, ::-1]
                    I.fromarray(arr).save("/tmp/%s.png" % k)
        except Exception as e:
            print("save fail", k, repr(e), flush=True)
    return f

for nm, ty in node.get_topic_names_and_types():
    for k in WANT:
        if nm.endswith("/%s/image_raw" % k):
            node.create_subscription(Image, nm, mk(k), 2)

t0 = time.time()
while time.time() - t0 < 12 and len(got) < len(WANT):
    rclpy.spin_once(node, timeout_sec=0.2)

for k, v in got.items():
    print(k, v[0], v[1], v[2], "bytes", len(v[3]), flush=True)
print("files", [f for f in os.listdir("/tmp") if f.endswith(".png")], flush=True)
