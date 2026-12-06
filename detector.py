"""能量机关灯效识别核心算法（题1）。

流水线：
  1. HSV 按阵营灯色分割亮灯条，形态学去噪；
  2. 取亮色连通域质心作为"有亮条"的靶心（十字的质心仍在靶心）；
  3. 对靶心 RANSAC 圆拟合得到机关轴心与半径，用 5 靶 72° 等角确定相位；
  4. 在每个理论靶位的小窗口内统计亮像素相对"轴心→靶心"径向的四个方向
     （径向两侧 + 切向两侧）：4 向全亮=待激活，仅径向 2 向亮=已激活，
     无亮=未选中；
  5. 输出每靶 bbox、状态与置信度。

为什么不用"细长轮廓"筛选：待激活靶的十字灯条在图像里连成一个近似正方形的
连通域，长宽比筛选会把它漏掉。直接在靶位上做极坐标方向统计不受连通形状影响，
且天然对机关旋转不敏感。
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Tuple

import cv2
import numpy as np

from config import DetectorConfig


@dataclass
class Detection:
    center: Tuple[float, float]
    bbox: Tuple[int, int, int, int]   # x1, y1, x2, y2
    state: str                        # active | done | idle | unknown
    confidence: float
    lit_directions: Tuple[bool, bool, bool, bool]  # 径向外、径向内、切向+、切向-
    radial_error_deg: float


@dataclass
class DetectionResult:
    detections: List[Detection]
    axis: Optional[Tuple[float, float]]
    radius: float
    color: str


def _circle_from_3(p1: np.ndarray, p2: np.ndarray, p3: np.ndarray):
    a = np.array([
        [2 * p1[0], 2 * p1[1], 1.0],
        [2 * p2[0], 2 * p2[1], 1.0],
        [2 * p3[0], 2 * p3[1], 1.0],
    ])
    b = np.array([
        p1[0] ** 2 + p1[1] ** 2,
        p2[0] ** 2 + p2[1] ** 2,
        p3[0] ** 2 + p3[1] ** 2,
    ])
    try:
        cx, cy, c = np.linalg.solve(a, b)
    except np.linalg.LinAlgError:
        return None
    r2 = c + cx * cx + cy * cy
    if r2 <= 0 or not np.isfinite(r2):
        return None
    return float(cx), float(cy), math.sqrt(r2)


def _least_squares_circle(points: np.ndarray):
    if len(points) < 3:
        return None
    a = np.column_stack((2 * points[:, 0], 2 * points[:, 1], np.ones(len(points))))
    b = points[:, 0] ** 2 + points[:, 1] ** 2
    sol, _, _, _ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy, c = sol
    r2 = c + cx * cx + cy * cy
    if r2 <= 0 or not np.isfinite(r2):
        return None
    return float(cx), float(cy), math.sqrt(r2)


class EnergyDetector:
    def __init__(self, config: Optional[DetectorConfig] = None):
        self.cfg = config or DetectorConfig()

    def _color_mask(self, hsv: np.ndarray) -> np.ndarray:
        h, s, v = cv2.split(hsv)
        bright = (s >= self.cfg.min_saturation) & (v >= self.cfg.min_value)
        if self.cfg.color == "red":
            hue = (h <= self.cfg.red_hue_max) | (h >= self.cfg.red_hue_min)
        else:
            hue = (h >= self.cfg.blue_hue_lo) & (h <= self.cfg.blue_hue_hi)
        mask = (hue & bright).astype(np.uint8) * 255
        k_open = self.cfg.morph_open_ksize
        k_close = self.cfg.morph_close_ksize
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((k_open, k_open), np.uint8))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((k_close, k_close), np.uint8))
        return mask

    def _target_centers(self, mask: np.ndarray) -> np.ndarray:
        """亮条中心 → 靶心。

        待激活靶的十字连成一个连通域，质心即靶心；已激活靶的两条径向灯条
        中间有间隔，会被拆成两个连通域，需要按距离合并后取面积加权中心。
        """
        n, _, stats, cents = cv2.connectedComponentsWithStats(mask, 8)
        components = [
            (cents[i].astype(float), float(stats[i, cv2.CC_STAT_AREA]))
            for i in range(1, n)
            if stats[i, cv2.CC_STAT_AREA] >= self.cfg.min_component_area
        ]
        components.sort(key=lambda item: item[1], reverse=True)

        groups: list[list[tuple[np.ndarray, float]]] = []
        for center, area in components:
            best_idx, best_dist = -1, float("inf")
            for idx, group in enumerate(groups):
                gc = sum((c * a for c, a in group), np.zeros(2)) / sum(a for _, a in group)
                dist = float(np.linalg.norm(center - gc))
                if dist < self.cfg.merge_distance and dist < best_dist:
                    best_idx, best_dist = idx, dist
            if best_idx >= 0:
                groups[best_idx].append((center, area))
            else:
                groups.append([(center, area)])

        return np.array([
            sum((c * a for c, a in group), np.zeros(2)) / sum(a for _, a in group)
            for group in groups
        ], dtype=float).reshape(-1, 2)

    def _fit_axis(self, centers: np.ndarray, image_shape, axis_hint):
        """RANSAC 圆拟合求机关轴心；亮靶不足时回退到标定位置或画面中心。"""
        height, width = image_shape[:2]
        fallback = np.array(
            axis_hint if axis_hint is not None else (width / 2, height / 2), dtype=float)
        if len(centers) == 0:
            return fallback, 0.0
        if len(centers) < 3:
            r = float(np.mean(np.linalg.norm(centers - fallback, axis=1)))
            return fallback, max(r, 1.0)

        best_circle, best_inliers = None, None
        n = len(centers)
        for i in range(n):
            for j in range(i + 1, n):
                for k in range(j + 1, n):
                    circle = _circle_from_3(centers[i], centers[j], centers[k])
                    if circle is None:
                        continue
                    cx, cy, r = circle
                    if not (0 <= cx <= width * 1.5 and 0 <= cy <= height * 1.5):
                        continue
                    if r < 20 or r > max(width, height):
                        continue
                    dist = np.linalg.norm(centers - np.array([cx, cy]), axis=1)
                    inliers = np.abs(dist - r) <= max(18.0, 0.25 * r)
                    if best_inliers is None or inliers.sum() > best_inliers.sum():
                        best_circle, best_inliers = circle, inliers

        if best_circle is not None and best_inliers is not None:
            need = max(3, math.ceil(n * self.cfg.axis_inlier_ratio))
            if best_inliers.sum() >= need:
                refined = _least_squares_circle(centers[best_inliers])
                if refined is not None:
                    return np.array(refined[:2]), refined[2]
                return np.array(best_circle[:2]), best_circle[2]

        r = float(np.mean(np.linalg.norm(centers - fallback, axis=1)))
        return fallback, max(r, 1.0)

    @staticmethod
    def _best_phase(centers: np.ndarray, axis: np.ndarray) -> float:
        """用检测到的靶心角度反推 5 靶等角分布的起始相位。"""
        if len(centers) == 0:
            return 0.0
        angles = np.degrees(np.arctan2(centers[:, 1] - axis[1],
                                       centers[:, 0] - axis[0])) % 360.0
        step = 360.0 / 5
        best_phase, best_cost = 0.0, float("inf")
        for k in range(int(step * 2)):
            phase = k * 0.5
            theory = (phase + np.arange(5) * step) % 360.0
            delta = np.abs(angles[:, None] - theory[None, :])
            delta = np.minimum(delta, 360.0 - delta)
            cost = float(np.sum(delta ** 2))
            if cost < best_cost:
                best_phase, best_cost = phase, cost
        return best_phase

    def _classify_at(self, tx: float, ty: float, xs: np.ndarray, ys: np.ndarray,
                     phi_deg: float, image_shape) -> Detection:
        """在靶位窗口内统计四个方向的亮条。"""
        h, w = image_shape[:2]
        dx, dy = xs - tx, ys - ty
        r2 = dx * dx + dy * dy
        sel = (r2 >= self.cfg.inner_radius ** 2) & (r2 <= self.cfg.window_radius ** 2)
        lit = [False, False, False, False]
        if not np.any(sel):
            return self._make_detection(tx, ty, None, "idle", 0.9, lit, 0.0, image_shape)

        point_angles = np.degrees(np.arctan2(dy[sel], dx[sel]))
        for k in range(4):
            direction = (phi_deg + k * 90.0) % 360.0
            diff = np.abs((point_angles - direction + 180.0) % 360.0 - 180.0)
            count = int(np.count_nonzero(diff <= self.cfg.direction_tolerance_deg))
            lit[k] = count >= self.cfg.min_lit_pixels

        radial = int(lit[0]) + int(lit[2])
        tangential = int(lit[1]) + int(lit[3])
        n_lit = radial + tangential
        if n_lit >= 4:
            state, conf = "active", 1.0
        elif n_lit == 3:
            state, conf = "active", 0.75
        elif n_lit == 2 and radial == 2:
            state, conf = "done", 0.95
        elif n_lit == 0:
            state, conf = "idle", 0.9
        else:
            state, conf = "unknown", 0.4

        return self._make_detection(tx, ty, (xs[sel], ys[sel]), state, conf, lit,
                                    float(np.mean([
                                        self._dir_error(point_angles, (phi_deg + k * 90.0) % 360.0)
                                        for k in range(4) if lit[k]
                                    ])) if n_lit else 0.0, image_shape)

    @staticmethod
    def _dir_error(angles: np.ndarray, direction: float) -> float:
        diff = np.abs((angles - direction + 180.0) % 360.0 - 180.0)
        return float(np.mean(diff[diff <= 20.0])) if np.any(diff <= 20.0) else 20.0

    def _make_detection(self, tx, ty, points, state, conf, lit, err, image_shape) -> Detection:
        h, w = image_shape[:2]
        pad = self.cfg.draw_padding
        if points is None:
            half = 60.0
            x1, y1 = int(np.clip(tx - half, 0, w - 1)), int(np.clip(ty - half, 0, h - 1))
            x2, y2 = int(np.clip(tx + half, 0, w - 1)), int(np.clip(ty + half, 0, h - 1))
        else:
            px, py = points
            x1 = int(np.clip(px.min() - pad, 0, w - 1))
            y1 = int(np.clip(py.min() - pad, 0, h - 1))
            x2 = int(np.clip(px.max() + pad, 0, w - 1))
            y2 = int(np.clip(py.max() + pad, 0, h - 1))
        return Detection(
            center=(float(tx), float(ty)),
            bbox=(x1, y1, x2, y2),
            state=state,
            confidence=round(conf, 3),
            lit_directions=tuple(lit),
            radial_error_deg=round(err, 2),
        )

    def detect(self, image: np.ndarray, axis_hint=None) -> DetectionResult:
        """识别一帧图像中的机关灯效。

        Args:
            image: BGR 图像。
            axis_hint: 可选的机关轴心 (x, y)，来自标定或上一帧跟踪。
        """
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = self._color_mask(hsv)
        centers = self._target_centers(mask)
        axis, radius = self._fit_axis(centers, image.shape, axis_hint)
        phase = self._best_phase(centers, axis)

        ys, xs = np.nonzero(mask)
        detections = []
        step = 360.0 / self.cfg.target_count
        for i in range(self.cfg.target_count):
            angle = math.radians(phase + i * step)
            tx = axis[0] + radius * math.cos(angle)
            ty = axis[1] + radius * math.sin(angle)
            detections.append(self._classify_at(
                float(tx), float(ty), xs, ys, (phase + i * step) % 360.0, image.shape))

        return DetectionResult(
            detections=detections,
            axis=(float(axis[0]), float(axis[1])),
            radius=float(radius),
            color=self.cfg.color,
        )
