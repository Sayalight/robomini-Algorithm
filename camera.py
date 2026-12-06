"""相机 / 视频 / 图片三种输入源封装（题2）。

题2 要求：调用相机并实时显示相机画面。调用示例：
    python main.py --source camera --index 0 --color blue
    python live.py --index 0 --color blue     # 持续运行版
"""

from pathlib import Path
from typing import Tuple

import cv2
import numpy as np

from imageio_compat import imread_unicode


class VideoSource:
    def __init__(self, source, width: int | None = None,
                 height: int | None = None, fps: float | None = None):
        self.source = source
        self.width = width
        self.height = height
        self.fps_request = fps
        self.cap = None
        self._still = None
        self.is_image = isinstance(source, (str, Path)) and \
            Path(source).suffix.lower() in (".jpg", ".jpeg", ".png", ".bmp", ".webp")

    def open(self) -> bool:
        if self.is_image:
            self._still = imread_unicode(self.source)
            return self._still is not None
        self.cap = cv2.VideoCapture(self.source)
        if not self.cap.isOpened():
            return False
        if self.width:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if self.fps_request:
            self.cap.set(cv2.CAP_PROP_FPS, self.fps_request)
        return True

    def read(self) -> Tuple[bool, np.ndarray | None]:
        if self.is_image:
            return self._still is not None, self._still
        if self.cap is None:
            return False, None
        ok, frame = self.cap.read()
        return (bool(ok), frame if ok else None)

    def fps(self) -> float:
        if self.cap is None:
            return 0.0
        return float(self.cap.get(cv2.CAP_PROP_FPS))

    def release(self) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def describe(self) -> str:
        if self.is_image:
            return f"image: {self.source}"
        if isinstance(self.source, int):
            return f"camera index {self.source}"
        return f"video: {self.source}"
