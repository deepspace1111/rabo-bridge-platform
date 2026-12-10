from __future__ import annotations

import sys

import cv2

source, target = sys.argv[1], sys.argv[2]
quality = int(sys.argv[3]) if len(sys.argv) > 3 else 88
image = cv2.imread(source)
cv2.imwrite(target, image, [cv2.IMWRITE_JPEG_QUALITY, quality])
print(f"{target} {image.shape}")
