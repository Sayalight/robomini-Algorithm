"""中文路径兼容的图像读写。

Windows 下 cv2.imread / cv2.imwrite 对非 ASCII 路径会静默失败，
统一改用 imencode / imdecode + 二进制文件读写。
"""

from pathlib import Path

import cv2
import numpy as np


def imread_unicode(path) -> np.ndarray | None:
    with open(path, "rb") as f:
        data = np.frombuffer(f.read(), dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def imwrite_unicode(path, image: np.ndarray) -> bool:
    suffix = Path(path).suffix or ".png"
    ok, buffer = cv2.imencode(suffix, image)
    if not ok:
        return False
    with open(path, "wb") as f:
        f.write(buffer.tobytes())
    return True
