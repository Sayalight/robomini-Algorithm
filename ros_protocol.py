"""robomini_sim ROS2 接口 <-> 本算法模块 的协议映射（纯 Python，无 ROS 依赖）。

这样设计的目的：
  * 角度单位/零位/提前量符号全部集中在这里，可在 Windows 本机离线单测；
  * ROS 节点层只负责话题收发，把 msg 拆成普通 dict 传进来，不掺算法；
  * 真实车上没有 /rune/state 时，可换用视觉路径（detector 像素反解靶极角）。

关键约定（来自仿真源码，不要凭直觉改）：
  * /vision_to_gimbal.{yaw,pitch} 单位是 rad；yaw=0 蓝方指向 +Y、红方指向 -Y，
    绕 +Z 逆时针为正；pitch 抬头为正。本文件输出的就直接用这个约定。
  * /rune/state.target_angles[i] 是 X-Z 极角（rad），theta_i = theta0_i - hub_angle。
    所以机关转过 dHub 后，靶极角变化 = -dHub（符号相反！）。
  * 图像 y 向下；相机与枪管同轴。蓝方相机右 = 世界 +X，红方相机右 = 世界 -X。
  * /gimbal_to_vision.bullet_speed 是实测弹速（m/s），优先用它，不用占位值。
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Deque, Optional, Sequence, Tuple

import numpy as np

from ballistics import LargeMechanismFitter, LargeFitResult
from sim_geometry import (
    TEAM_BLUE, TEAM_RED, target_position, target_yaw_pitch,
    wrap_pi, default_muzzle,
)

__all__ = ["RuneSnapshot", "ProtocolMapper", "AimCommand", "STATE_OFF",
           "STATE_PENDING", "STATE_ACTIVE", "STAGE_NAMES", "pixel_to_target_angle_rad",
           "pixel_ray_target_angle_rad"]


STATE_OFF = 0
STATE_PENDING = 1
STATE_ACTIVE = 2
STAGE_NAMES = ("fixed", "random_fixed", "small", "big")

# 视觉反解靶极角时图像 x 轴的世界指向：蓝方 +X，红方 -X
_IMAGE_X_SIGN = {TEAM_BLUE: 1.0, TEAM_RED: -1.0}


@dataclass
class RuneSnapshot:
    """把 /rune/state + /gimbal_to_vision + /launcher/state 摊平后的快照。"""
    mode: str = "fixed"
    stage: int = 0
    round: int = 0
    hub_angle: float = 0.0
    mechanism_speed: float = 0.0       # /rune/state.speed，hub_angle 角速度 rad/s
    target_angles_rad: Tuple[float, ...] = ()
    target_states: Tuple[int, ...] = ()
    score: int = 0
    control_mode: str = "auto"
    # 云台反馈
    gimbal_yaw: float = 0.0
    gimbal_pitch: float = 0.0
    bullet_speed: float = 12.0
    bullet_count: int = 0
    # 枪口世界坐标（m），优先取 /launcher/<team>/state 的 muzzle
    muzzle: Optional[Tuple[float, float, float]] = None
    stamp: float = 0.0                 # 仿真时间 s

    @property
    def pending_index(self) -> int:
        try:
            return list(self.target_states).index(STATE_PENDING)
        except ValueError:
            return -1

    @property
    def active_count(self) -> int:
        return sum(1 for s in self.target_states if s == STATE_ACTIVE)


@dataclass
class AimCommand:
    """一次瞄准/射击指令，字段与 VisionToGimbal 一一对应。"""
    yaw_rad: float = 0.0
    pitch_rad: float = 0.0
    fire: bool = False
    target_angle_rad: float = 0.0      # 预测的靶极角（调试）
    predicted_hub_delta_rad: float = 0.0
    flight_time_s: float = 0.0
    source: str = "state"              # state | vision


@dataclass
class ProtocolMapper:
    """把仿真观察映射成瞄准指令。可单独实例化做离线测试。"""
    team: str = TEAM_BLUE
    use_lead: bool = True
    fit_min_samples: int = 8
    fit_window_s: float = 6.0
    _hub_history: Deque[Tuple[float, float]] = field(default_factory=lambda: __import__("collections").deque(maxlen=240))
    _fitter: LargeMechanismFitter = field(default_factory=LargeMechanismFitter)
    _last_fit: Optional[LargeFitResult] = None

    # ---------- 视觉路径 ----------
    def pixel_to_target_angle(self, axis_px: Tuple[float, float],
                              target_px: Tuple[float, float]) -> float:
        """靶心/轴心像素 → 靶 X-Z 极角（rad）。红方图像 x 轴反向。

        相机与枪管同轴，故像素方向即靶在竖直圆周上的方位；
        图像 y 向下、世界 Z 向上，所以取负号。角度量不需要内参。
        """
        sx = _IMAGE_X_SIGN[self.team]
        dx = sx * (float(target_px[0]) - float(axis_px[0]))
        dy = float(target_px[1]) - float(axis_px[1])
        if abs(dx) < 1e-9 and abs(dy) < 1e-9:
            return 0.0
        return wrap_pi(math.atan2(-dy, dx))

    # ---------- 机关运动预测 ----------
    def reset_history(self) -> None:
        self._hub_history.clear()
        self._last_fit = None

    def update_hub(self, stamp: float, hub_angle: float) -> None:
        """每个 /rune/state 回调都喂一次 hub_angle；大机关靠它在线拟合 a/ω。"""
        hist = self._hub_history
        if hist and abs(stamp - hist[-1][0]) < 1e-6:
            return
        hist.append((float(stamp), float(hub_angle)))
        cutoff = float(stamp) - self.fit_window_s
        while hist and hist[0][0] < cutoff:
            hist.popleft()

    def predict_hub_delta(self, snap: RuneSnapshot, t_fly: float) -> Tuple[float, str]:
        """预测未来 t_fly 秒内 hub_angle 的增量（rad）及其来源。

        大机关优先用规则积分式（拟合 a/ω），样本不足/拟合失败时退化为
        当前瞬时角速度线性外推（飞行时间只有 ~0.15 s，误差很小）。
        """
        if not self.use_lead or snap.mode not in ("small", "big"):
            return 0.0, "none"
        if snap.mode == "small":
            return snap.mechanism_speed * t_fly, "speed*dt"

        fit = None
        if len(self._hub_history) >= self.fit_min_samples:
            times = [t for t, _ in self._hub_history]
            angles = [math.degrees(a) for _, a in self._hub_history]
            fit = self._fitter.fit(times, angles)
        if fit is None:
            fit = self._last_fit
        elif fit is not None:
            self._last_fit = fit

        if fit is None:
            return snap.mechanism_speed * t_fly, "speed*dt"

        w, a, b = fit.omega_rad_s, fit.a, fit.b
        t0 = snap.stamp
        delta = -(a / w) * (math.cos(w * (t0 + t_fly)) - math.cos(w * t0)) + b * t_fly
        return delta, f"fit(a={a:.3f},w={w:.3f})"

    # ---------- 主入口 ----------
    def plan(self, snap: RuneSnapshot,
             vision_angle_rad: Optional[float] = None,
             current_yaw: Optional[float] = None,
             current_pitch: Optional[float] = None,
             fire: bool = True) -> Optional[AimCommand]:
        """由当前快照求瞄准指令。无 pending 靶时返回 None。"""
        idx = snap.pending_index
        if idx < 0 or idx >= len(snap.target_angles_rad):
            return None

        # 靶当前极角：优先视觉反解（题1链路），缺省用 /rune/state 真值
        theta_now = (vision_angle_rad if vision_angle_rad is not None
                     else float(snap.target_angles_rad[idx]))
        source = "vision" if vision_angle_rad is not None else "state"

        muzzle = snap.muzzle or default_muzzle(self.team)
        speed = snap.bullet_speed if snap.bullet_speed > 0 else 12.0

        # 飞行时间用当前靶位置估计（两轮迭代足够，提前量对距离影响很小）
        target_now = target_position(self.team, theta_now)
        horizontal = math.dist(target_now[:2], muzzle[:2])
        range_m = math.sqrt(horizontal ** 2 + (target_now[2] - muzzle[2]) ** 2)
        t_fly = range_m / speed
        for _ in range(2):
            d_hub, how = self.predict_hub_delta(snap, t_fly)
            theta_pred = wrap_pi(theta_now - d_hub)  # target = theta0 - hub
            tgt = target_position(self.team, theta_pred)
            horizontal = math.dist(tgt[:2], muzzle[:2])
            range_m = math.sqrt(horizontal ** 2 + (tgt[2] - muzzle[2]) ** 2)
            t_fly = range_m / speed

        d_hub, how = self.predict_hub_delta(snap, t_fly)
        theta_pred = wrap_pi(theta_now - d_hub)
        yaw, pitch = target_yaw_pitch(self.team, muzzle, theta_pred, speed=speed)

        return AimCommand(
            yaw_rad=yaw, pitch_rad=pitch, fire=fire,
            target_angle_rad=theta_pred, predicted_hub_delta_rad=d_hub,
            flight_time_s=t_fly, source=source,
        )


def pixel_to_target_angle_rad(team: str, axis_px: Tuple[float, float],
                              target_px: Tuple[float, float]) -> float:
    """模块级便捷函数（相机正对机关时的近似反解）。"""
    return ProtocolMapper(team=team).pixel_to_target_angle(axis_px, target_px)


def pixel_ray_target_angle_rad(
    team: str, target_px: Tuple[float, float], camera_matrix,
    gimbal_yaw_rad: float, gimbal_pitch_rad: float,
    muzzle: Tuple[float, float, float],
) -> Optional[float]:
    """精确视觉反解：像素射线 × 靶所在竖直圆平面 → 靶 X-Z 极角（rad）。

    相机与枪管同轴，相机光轴随云台转动；仅当 yaw≈0 时简单的像素差近似才成立。
    本函数用 /camera/camera_info 的内参和 /gimbal_to_vision 的实测云台角把
    像素反投影成世界射线，再与靶平面 y=axis_y 求交，任意云台姿态都成立。

    相机系 OpenCV 约定：x 右、y 下、z 前；世界系由 sim_geometry 定义。
    返回 None 表示射线与靶平面近乎平行或内参非法。
    """
    team = TEAM_BLUE if team == TEAM_BLUE else TEAM_RED
    K = np.asarray(camera_matrix, dtype=float).reshape(3, 3)
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    if fx <= 0 or fy <= 0:
        return None

    # 相机系射线（未归一化）
    v = np.array([(float(target_px[0]) - cx) / fx,
                  (float(target_px[1]) - cy) / fy, 1.0])
    n = np.linalg.norm(v)
    if n < 1e-9:
        return None
    v /= n

    # pitch_link 模型系里枪管轴 = +Y，相机也看 +Y；红方模型绕 Z 转 pi
    base_yaw = 0.0 if team == TEAM_BLUE else math.pi
    azimuth = base_yaw + float(gimbal_yaw_rad)
    ca, sa = math.cos(azimuth), math.sin(azimuth)
    cp, sp = math.cos(float(gimbal_pitch_rad)), math.sin(float(gimbal_pitch_rad))
    Rz = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, cp, -sp], [0.0, sp, cp]])
    R = Rz @ Rx
    right = R @ np.array([1.0, 0.0, 0.0])
    forward = R @ np.array([0.0, 1.0, 0.0])
    down = R @ np.array([0.0, 0.0, -1.0])
    ray = right * v[0] + down * v[1] + forward * v[2]

    axis = sg_axis(team)
    if abs(ray[1]) < 1e-6:
        return None
    t = (axis[1] - float(muzzle[1])) / ray[1]
    if t <= 0:
        return None
    px_world = float(muzzle[0]) + t * ray[0]
    pz_world = float(muzzle[2]) + t * ray[2]
    return wrap_pi(math.atan2(pz_world - axis[2], px_world - axis[0]))


def sg_axis(team: str) -> tuple:
    """靶圆周轴心世界坐标（m），从 sim_geometry.RUNES 读取。"""
    from sim_geometry import RUNES
    return RUNES[team]["axis"]
