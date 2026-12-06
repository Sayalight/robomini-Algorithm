"""合成能量机关图像，用于在拿到仿真环境/实拍素材前自测识别算法。

按规则手册建模：
  - 5 个靶位绕轴心等角分布（72°），靶心轨迹半径 350 mm（按像素比例缩放）
  - 每个靶面是十字灯条，其中一条沿径向指向机关轴心
  - 未选中: 全灭；待激活: 4 条全亮；已激活: 径向 2 条亮、切向 2 条灭
  - 红蓝双方灯色不同，灯条组合相同；机关可带任意旋转角

生成的场景附带真值，tests/test_detector.py 直接用来验证检测正确性。
"""

from dataclasses import dataclass
from typing import List, Tuple

import cv2
import math
import numpy as np

TARGET_COUNT = 5
BAR_LENGTH_PX = 52
BAR_WIDTH_PX = 9
BAR_GAP_PX = 8

LIGHT_BGR = {
    "blue": (255, 0, 0),
    "red": (0, 0, 255),
}


@dataclass
class TargetTruth:
    index: int
    state: str  # idle | active | done
    center: Tuple[float, float]
    angle_deg: float


@dataclass
class Scene:
    image: np.ndarray
    center: Tuple[float, float]
    radius_px: float
    targets: List[TargetTruth]
    color: str
    rotation_deg: float


def render_scene(
    color: str = "blue",
    rotation_deg: float = 0.0,
    active_index: int = 0,
    done_indices: Tuple[int, ...] = (1, 2),
    radius_px: float = 180.0,
    center: Tuple[int, int] | None = None,
    size: Tuple[int, int] = (960, 540),
    noise_sigma: float = 4.0,
    brightness: float = 1.0,
    draw_structure: bool = True,
    seed: int = 0,
) -> Scene:
    """生成一张合成机关图，返回图像与目标真值。

    Args:
        color: 本方阵营灯色 blue/red。
        rotation_deg: 机关整体旋转角，模拟小/大能量机关转动。
        active_index: 当前待激活靶编号（唯一）。
        done_indices: 本轮已激活靶编号。
        radius_px: 靶心轨迹半径在图像中的像素长度。
        center: 机关轴心像素坐标，默认画面中心。
        size: (宽, 高)。
        noise_sigma: 高斯噪声标准差，0 表示无噪声。
        brightness: 灯条亮度系数（0.5~1.0），模拟曝光变化。
        draw_structure: 是否绘制暗色圆盘与支臂作为干扰。
        seed: 随机种子，保证可复现。
    """
    width, height = size
    if center is None:
        center = (width // 2, height // 2)
    rng = np.random.default_rng(seed)
    image = np.full((height, width, 3), 24, dtype=np.uint8)

    cx, cy = center
    if draw_structure:
        cv2.circle(image, (int(cx), int(cy)), int(radius_px + 55), (38, 38, 38), -1)

    light = tuple(int(c * brightness) for c in LIGHT_BGR[color])
    targets: List[TargetTruth] = []

    for i in range(TARGET_COUNT):
        angle = math.radians(rotation_deg + i * (360.0 / TARGET_COUNT))
        ux, uy = math.cos(angle), math.sin(angle)
        vx, vy = -uy, ux
        tx, ty = cx + radius_px * ux, cy + radius_px * uy

        if draw_structure:
            cv2.line(image, (int(cx), int(cy)), (int(tx), int(ty)), (55, 55, 55), 6)

        if i == active_index:
            state, directions = "active", ((ux, uy), (-ux, -uy), (vx, vy), (-vx, -vy))
        elif i in done_indices:
            state, directions = "done", ((ux, uy), (-ux, -uy))
        else:
            state, directions = "idle", ()

        if state != "idle":
            for dx, dy in directions:
                p1 = (int(tx + dx * BAR_GAP_PX), int(ty + dy * BAR_GAP_PX))
                p2 = (int(tx + dx * (BAR_GAP_PX + BAR_LENGTH_PX)),
                      int(ty + dy * (BAR_GAP_PX + BAR_LENGTH_PX)))
                cv2.line(image, p1, p2, light, BAR_WIDTH_PX, lineType=cv2.LINE_AA)

        targets.append(TargetTruth(
            index=i,
            state=state,
            center=(float(tx), float(ty)),
            angle_deg=(rotation_deg + i * 72.0) % 360.0,
        ))

    if noise_sigma > 0:
        noise = rng.normal(0, noise_sigma, image.shape).astype(np.int16)
        image = np.clip(image.astype(np.int16) + noise, 0, 255).astype(np.uint8)

    return Scene(
        image=image,
        center=(float(cx), float(cy)),
        radius_px=float(radius_px),
        targets=targets,
        color=color,
        rotation_deg=rotation_deg,
    )


def save_scene(scene: Scene, path: str) -> None:
    from imageio_compat import imwrite_unicode
    imwrite_unicode(path, scene.image)
