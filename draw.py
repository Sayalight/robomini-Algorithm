"""识别结果可视化：在图像上绘制靶框、状态标签与机关轴心。"""

import cv2

from config import STATE_COLORS
from detector import DetectionResult


def draw_detections(image, result: DetectionResult, show_axis: bool = True,
                    show_legend: bool = True, fps: float | None = None):
    """返回带标注的副本，不修改原图。"""
    out = image.copy()

    if show_axis and result.axis is not None:
        ax, ay = int(result.axis[0]), int(result.axis[1])
        cv2.drawMarker(out, (ax, ay), (200, 200, 200), cv2.MARKER_CROSS, 16, 1)
        if result.radius > 20:
            cv2.circle(out, (ax, ay), int(result.radius), (110, 110, 110), 1)

    for det in result.detections:
        x1, y1, x2, y2 = det.bbox
        color = STATE_COLORS.get(det.state, STATE_COLORS["unknown"])
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        label = f"{det.state.upper()} {det.confidence:.2f}"
        label_y = max(16, y1 - 6)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(out, (x1, label_y - th - 4), (x1 + tw + 8, label_y + 2), color, -1)
        cv2.putText(out, label, (x1 + 4, label_y - 2), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (20, 20, 20), 1, cv2.LINE_AA)

    if show_legend:
        cv2.rectangle(out, (8, 4), (285, 72), (235, 235, 235), -1)
        y0 = 20
        for i, (state, label) in enumerate([
            ("active", "ACTIVE = waiting to be hit"),
            ("done", "DONE = already activated"),
            ("idle", "IDLE = not selected"),
        ]):
            y = y0 + i * 20
            cv2.rectangle(out, (12, y - 10), (26, y + 2), STATE_COLORS[state], -1)
            cv2.putText(out, label, (34, y), cv2.FONT_HERSHEY_SIMPLEX,
                        0.5, (30, 30, 30), 1, cv2.LINE_AA)

    if fps is not None:
        x = out.shape[1] - 130
        cv2.rectangle(out, (x - 6, 6), (out.shape[1] - 6, 34), (235, 235, 235), -1)
        cv2.putText(out, f"FPS: {fps:.1f}", (x, 28),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (30, 30, 30), 1, cv2.LINE_AA)

    return out
