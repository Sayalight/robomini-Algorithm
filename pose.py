"""题3：待激活靶位姿解算 + 枪管瞄准转角（可标定参数化实现）。

坐标系（全文统一，务必按此标定）：
  世界系原点 = 机关轴心；Xw 水平向右；Yw 竖直向上；Zw 沿场地纵向由机关指向本方云台。
  机关旋转轴 = Zw（水平纵向），因此 5 个靶心在竖直的 Xw-Yw 平面内做圆周运动：
      target(θ) = (R cosθ, R sinθ, 0),  R = 350 mm
  枪口位置（世界系）= (muzzle_right, muzzle_height - axis_height, standoff + muzzle_forward)

枪管零位 = 枪口指向机关轴心（-Zw 方向）。输出：
  yaw   = atan2(Δx, -Δz)，向右为正
  pitch = atan2(Δy, hypot(Δx, Δz))，抬头为正

主路径（推荐，无需相机内参）：
  从已检测的靶心像素与机关轴心像素直接得到机关转角 θ = atan2(-(py-ay), px-ax)。
  图像 y 向下、世界 Y 向上，故取负号。角度量不受透视缩放影响，只依赖目标在
  竖直圆周上的方位，鲁棒且不需要内参。

增强路径（可选 PnP）：
  若已标定相机内参且知道靶面有效靶区物理尺寸，用 solvePnP 解靶面 3D 位置，
  再按世界系与相机系的相对位姿换算枪管转角。见 solve_with_pnp()。

【必须标定的占位参数】muzzle_height / axis_height / muzzle_forward 默认值为占位值，
  实际以《机器人制作规范》制作图为准；填错会直接影响 pitch 精度。
"""

import math
from dataclasses import dataclass, replace
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

Vector3 = Tuple[float, float, float]


@dataclass(frozen=True)
class GeometryConfig:
    """机关与枪口几何。长度单位 mm。"""
    target_radius_mm: float = 350.0          # 靶心轨迹半径（规则手册 4.5，确定值）
    standoff_mm: float = 1950.0              # 云台台面中心→靶面水平间隔（规则手册 4.5，确定值）
    target_count: int = 5                    # 靶数（规则手册，确定值）
    muzzle_height_mm: float = 460.0          # 枪口离地高度【待标定：制作图】
    axis_height_mm: float = 700.0            # 机关轴心离地高度【待标定：制作图】
    muzzle_forward_mm: float = 0.0           # 枪口相对台面中心前伸【待标定：制作图】
    muzzle_right_mm: float = 0.0             # 枪口相对台面中心右偏【待标定：制作图】

    @property
    def height_offset_mm(self) -> float:
        return self.muzzle_height_mm - self.axis_height_mm


@dataclass
class AimSolution:
    """解算结果，角度单位度。"""
    target_yaw_deg: float          # 目标绝对方位（枪口零位=指向机关轴心）
    target_pitch_deg: float        # 目标绝对俯仰（抬头为正）
    delta_yaw_deg: float           # 相对当前朝向的增量（当前朝向变化时）
    delta_pitch_deg: float
    mechanism_angle_deg: float     # 当前机关转角 θ
    target_world_mm: Vector3       # 靶心世界坐标
    muzzle_world_mm: Vector3       # 枪口世界坐标
    range_mm: float                # 枪口到靶心直线距离

    def as_dict(self) -> dict:
        return {
            "target_yaw_deg": round(self.target_yaw_deg, 3),
            "target_pitch_deg": round(self.target_pitch_deg, 3),
            "delta_yaw_deg": round(self.delta_yaw_deg, 3),
            "delta_pitch_deg": round(self.delta_pitch_deg, 3),
            "mechanism_angle_deg": round(self.mechanism_angle_deg, 3),
            "range_mm": round(self.range_mm, 1),
            "target_world_mm": tuple(round(v, 1) for v in self.target_world_mm),
        }


def angle_diff_deg(a: float, b: float) -> float:
    """把 (a-b) 归一到 (-180, 180]。"""
    d = (a - b + 180.0) % 360.0 - 180.0
    return d if d != -180.0 else 180.0


class PoseSolver:
    """靶位姿与枪管转角解算器。"""

    def __init__(self, geo: Optional[GeometryConfig] = None):
        self.geo = geo or GeometryConfig()

    # ---------- 几何基础 ----------

    def target_world_from_angle(self, theta_deg: float) -> Vector3:
        """机关转角 θ → 靶心世界坐标（mm）。"""
        t = math.radians(theta_deg)
        return (self.geo.target_radius_mm * math.cos(t),
                self.geo.target_radius_mm * math.sin(t), 0.0)

    def muzzle_world(self) -> Vector3:
        return (self.geo.muzzle_right_mm,
                self.geo.height_offset_mm,
                self.geo.standoff_mm + self.geo.muzzle_forward_mm)

    # ---------- 主路径：由像素求机关转角 ----------

    @staticmethod
    def mechanism_angle_from_pixels(axis_px: Tuple[float, float],
                                    target_px: Tuple[float, float]) -> float:
        """靶心相对轴心的像素方向 → 机关转角 θ（度）。

        相机正对机关平面时成立；目标在竖直圆周上，像素 y 向下故取负号。
        只需方向，不受相机距离/焦距缩放影响，也不需要内参。
        """
        dx = target_px[0] - axis_px[0]
        dy = target_px[1] - axis_px[1]
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return 0.0
        return math.degrees(math.atan2(-dy, dx)) % 360.0

    def solve(self, theta_deg: float,
              current_yaw_deg: float = 0.0,
              current_pitch_deg: float = 0.0) -> AimSolution:
        """给定机关转角 θ 与枪管当前朝向，求瞄准转角。"""
        target = self.target_world_from_angle(theta_deg)
        muzzle = self.muzzle_world()
        dx = target[0] - muzzle[0]
        dy = target[1] - muzzle[1]
        dz = target[2] - muzzle[2]
        horizontal = math.hypot(dx, dz)
        yaw = math.degrees(math.atan2(dx, -dz))
        pitch = math.degrees(math.atan2(dy, horizontal))
        return AimSolution(
            target_yaw_deg=yaw,
            target_pitch_deg=pitch,
            delta_yaw_deg=angle_diff_deg(yaw, current_yaw_deg),
            delta_pitch_deg=pitch - current_pitch_deg,
            mechanism_angle_deg=theta_deg % 360.0,
            target_world_mm=target,
            muzzle_world_mm=muzzle,
            range_mm=math.sqrt(dx * dx + dy * dy + dz * dz),
        )

    def solve_from_pixels(self, axis_px: Tuple[float, float],
                          target_px: Tuple[float, float],
                          current_yaw_deg: float = 0.0,
                          current_pitch_deg: float = 0.0) -> AimSolution:
        """一步到位：靶心像素 + 轴心像素 → 枪管转角。题3的核心调用。"""
        theta = self.mechanism_angle_from_pixels(axis_px, target_px)
        return self.solve(theta, current_yaw_deg, current_pitch_deg)

    # ---------- 增强路径：PnP ----------

    def solve_with_pnp(
        self,
        corners_3d: Sequence[Sequence[float]],
        corners_2d: Sequence[Sequence[float]],
        camera_matrix: np.ndarray,
        dist_coeffs: Optional[np.ndarray] = None,
        current_yaw_deg: float = 0.0,
        current_pitch_deg: float = 0.0,
        camera_offset_mm: Vector3 = (0.0, 0.0, 0.0),
        camera_rotation_deg: Vector3 = (0.0, 0.0, 0.0),
    ) -> Tuple[Optional[AimSolution], Optional[np.ndarray], Optional[np.ndarray]]:
        """用靶面四角点的 3D-2D 对应求靶心 3D 位置（可选增强）。

        corners_3d: 靶面有效靶区四角在靶面局部坐标下的点（mm，靶心为原点，
                    局部 X 沿径向、Y 沿切向、Z 为靶面法向）。
        corners_2d: 对应图像像素坐标。
        camera_matrix: 3x3 内参 [[fx,0,cx],[0,fy,cy],[0,0,1]]。
        camera_offset_mm / camera_rotation_deg: 相机相对枪口的安装偏置
            （平移 mm；欧拉角 deg，用于把相机系目标转到枪口系）。

        Returns: (解算结果, rvec, tvec)；PnP 失败返回 (None, None, None)。
        说明：本函数给出靶心在相机系的 3D 位置；要转成世界系枪管转角，
        需要相机-枪口外参已完成标定（camera_offset/rotation），否则用主路径。
        """
        obj = np.asarray(corners_3d, dtype=np.float64).reshape(-1, 3)
        img = np.asarray(corners_2d, dtype=np.float64).reshape(-1, 2)
        K = np.asarray(camera_matrix, dtype=np.float64).reshape(3, 3)
        if len(obj) < 4 or len(obj) != len(img):
            return None, None, None
        dist = None if dist_coeffs is None else np.asarray(dist_coeffs, dtype=np.float64)
        # 用 ITERATIVE：IPPE_SQUARE 对四角点顺序/朝向敏感，顺序不符会退化为 tvec=0
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok or tvec is None:
            return None, None, None

        # tvec 是靶心局部原点在相机系的位置：相机看向 +Z，X 右、Y 下。
        # 转到枪口系（枪口看向 -Zw、Y 向上），再叠加安装偏置。
        cx, cy, cz = float(tvec[0, 0]), float(tvec[1, 0]), float(tvec[2, 0])
        rx, ry, rz = (math.radians(v) for v in camera_rotation_deg)
        # 相机系 (X右, Y下, Z前) → 枪口系 (X右, Y上, Z前)：Y 取反
        px = cx + camera_offset_mm[0]
        py = -cy + camera_offset_mm[1]
        pz = cz + camera_offset_mm[2]
        # 安装俯仰/偏航旋转（小角度近似足够，标定残差远小于此）
        if rx or ry or rz:
            yaw_c, pitch_c = ry, rx
            px, pz = (px * math.cos(yaw_c) + pz * math.sin(yaw_c),
                      -px * math.sin(yaw_c) + pz * math.cos(yaw_c))
            py, pz = (py * math.cos(pitch_c) - pz * math.sin(pitch_c),
                      py * math.sin(pitch_c) + pz * math.cos(pitch_c))
        horizontal = math.hypot(px, pz)
        yaw = math.degrees(math.atan2(px, pz))
        pitch = math.degrees(math.atan2(py, horizontal))
        sol = AimSolution(
            target_yaw_deg=yaw,
            target_pitch_deg=pitch,
            delta_yaw_deg=angle_diff_deg(yaw, current_yaw_deg),
            delta_pitch_deg=pitch - current_pitch_deg,
            mechanism_angle_deg=math.degrees(math.atan2(py, px)) % 360.0,
            target_world_mm=(px, py, pz),
            muzzle_world_mm=(0.0, 0.0, 0.0),
            range_mm=math.sqrt(px * px + py * py + pz * pz),
        )
        return sol, rvec, tvec


def intrinsics_from_fov(width: int, height: int, fov_deg: float = 60.0) -> np.ndarray:
    """由水平视场角推算内参（无标定板时的近似，焦距按像素正方形）。"""
    fx = width / (2.0 * math.tan(math.radians(fov_deg) / 2.0))
    return np.array([[fx, 0.0, width / 2.0],
                     [0.0, fx, height / 2.0],
                     [0.0, 0.0, 1.0]], dtype=np.float64)


def target_corners_mm(half_width: float, half_height: float) -> np.ndarray:
    """靶面有效靶区四角（局部坐标：X 径向、Y 切向、Z 法向=0）。"""
    return np.array([
        [-half_width, -half_height, 0.0],
        [half_width, -half_height, 0.0],
        [half_width, half_height, 0.0],
        [-half_width, half_height, 0.0],
    ], dtype=np.float64)
