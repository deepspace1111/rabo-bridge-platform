from __future__ import annotations

import sys

import cv2

source, target = sys.argv[1], sys.argv[2]
x0, x1, y0, y1 = (int(v) for v in sys.argv[3:7])
factor = float(sys.argv[7]) if len(sys.argv) > 7 else 3.0
image = cv2.imread(source)
crop = image[y0:y1, x0:x1]
cv2.imwrite(target, cv2.resize(crop, None, fx=factor, fy=factor, interpolation=cv2.INTER_CUBIC))
print(f"{target} {crop.shape}")
