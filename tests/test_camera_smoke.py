"""真实相机链路自测：打开相机读 10 帧，跑检测并保存一张标注截图。

不弹窗口，适合在无桌面/远程环境下先确认"相机 → 检测 → 标注 → 存图"
整条链路正常。摄像头画面不是能量机关时，输出 5 个 IDLE 靶属正常现象。

运行：
    python tests/test_camera_smoke.py
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from camera import VideoSource
from config import DetectorConfig
from detector import EnergyDetector
from draw import draw_detections
from imageio_compat import imwrite_unicode

ROOT = Path(__file__).resolve().parent.parent


def main():
    cap = VideoSource(0, width=640, height=480)
    if not cap.open():
        print("FAIL: cannot open camera index 0")
        return 1
    print(f"camera opened: {cap.describe()}")

    detector = EnergyDetector(DetectorConfig(color="blue"))
    last_annotated = None
    times = []
    for i in range(10):
        ok, frame = cap.read()
        if not ok or frame is None:
            print(f"FAIL: read frame {i} failed")
            cap.release()
            return 1
        started = time.perf_counter()
        result = detector.detect(frame)
        elapsed = time.perf_counter() - started
        times.append(elapsed)
        last_annotated = draw_detections(frame, result, fps=1.0 / max(elapsed, 1e-6))
        if i >= 2:  # 前两帧预热
            states = [d.state for d in result.detections]
            print(f"frame {i}: {len(result.detections)} targets, "
                  f"{elapsed * 1000:.1f} ms, states={states}")
    cap.release()

    out = ROOT / "samples" / "camera_capture.png"
    out.parent.mkdir(exist_ok=True)
    if last_annotated is not None:
        imwrite_unicode(out, last_annotated)
        print(f"saved annotated camera frame: {out}")

    mean_ms = sum(times[2:]) / max(len(times) - 2, 1) * 1000
    print(f"mean detect time (excl. warmup): {mean_ms:.1f} ms")
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
