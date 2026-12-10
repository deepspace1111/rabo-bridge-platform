from __future__ import annotations

import sys

import cv2
import numpy as np

source, target = sys.argv[1], sys.argv[2]
percentile = float(sys.argv[3]) if len(sys.argv) > 3 else 97.0

image = cv2.imread(source).astype(np.float32)
flat = image.reshape(-1, 3)
reference = np.percentile(flat, percentile, axis=0)
gain = float(reference.mean()) / np.maximum(reference, 1.0)
gain = np.clip(gain, 0.5, 2.0)
fixed = np.clip(image * gain, 0, 255).astype(np.uint8)

hsv = cv2.cvtColor(fixed, cv2.COLOR_BGR2HSV).astype(np.float32)
hue, sat, val = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

mask = ((hue >= 103) & (hue <= 148) & (sat > 60) & (val > 55)).astype(np.uint8)
mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((17, 17), np.uint8))
mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
soft = cv2.GaussianBlur(mask.astype(np.float32), (9, 9), 0)[:, :, None]

ratio = np.clip((hue - 103.0) / 45.0, 0.0, 1.0)
new_hue = np.clip(180.0 - ratio * 14.0, 166.0, 180.0)
new_sat = np.clip(sat * 1.18 + 12.0, 0.0, 255.0)

hsv[:, :, 0] = hue * (1 - soft[:, :, 0]) + new_hue * soft[:, :, 0]
hsv[:, :, 1] = sat * (1 - soft[:, :, 0]) + new_sat * soft[:, :, 0]

result = cv2.cvtColor(np.clip(hsv, 0, 255).astype(np.uint8), cv2.COLOR_HSV2BGR)
cv2.imwrite(target, result)
print(f"{target} gain(BGR)={gain.round(3).tolist()} 修正像素={int(mask.sum())}")
