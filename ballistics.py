"""题4支撑：弹丸飞行时间、重力补偿、旋转机关提前量预测。

四种机关的提前量（规则手册 5.5.2）：
  固定靶 / 随机固定靶：θ 不变，提前量 0。
  小能量机关：匀速 ω = π/3 rad/s，θ(t) = θ0 + ω·t。
  大能量机关：spd(t) = a·sin(ωt) + b，b = 2.090 − a
              积分 θ(t) = −(a/ω)·cos(ωt) + b·t + C
              θ(t+Δt) = θ(t) − (a/ω)[cos(ω(t+Δt)) − cos(ωt)] + b·Δt

大机关参数 a、ω 的取值只在范围内给定，实际值须从观测角度序列拟合。
把积分式改写为可线性最小二乘的形式：令 A = −a/ω，则 b = 2.090 − a = 2.090 + A·ω，
于是 θ(t) − 2.090·t = A·[cos(ωt) + ω·t] + C。
对每个候选 ω 做一元线性拟合，取残差最小者。见 LargeMechanismFitter。

角度输入输出约定：本模块内部一律用「弧度」，对外接口用「度」。
"""

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np

GRAVITY_M_S2 = 9.81


@dataclass(frozen=True)
class BallisticsConfig:
    """弹道参数。弹丸初速 v0 必须由实测标定（测速仪或高速摄像）。"""
    muzzle_speed_m_s: float = 18.0        # 弹丸初速【待标定】乒乓球发射典型 15~25 m/s
    gravity_m_s2: float = GRAVITY_M_S2
    drag_factor: float = 0.0              # 线性阻力系数（0=忽略空气阻力）
    small_omega_rad_s: float = math.pi / 3.0   # 小机关匀速（规则确定值）

    def validate(self) -> None:
        if self.muzzle_speed_m_s <= 0:
            raise ValueError("muzzle_speed_m_s must be positive")


def flight_time_s(range_mm: float, cfg: BallisticsConfig) -> float:
    """枪口到靶心的弹丸飞行时间（忽略阻力的一阶近似）。"""
    cfg.validate()
    return (range_mm / 1000.0) / cfg.muzzle_speed_m_s


def gravity_drop_mm(range_mm: float, cfg: BallisticsConfig) -> float:
    """飞行期内的重力下坠量（mm）。"""
    t = flight_time_s(range_mm, cfg)
    return 0.5 * cfg.gravity_m_s2 * t * t * 1000.0


def gravity_compensated_pitch_deg(pitch_deg: float, range_mm: float,
                                  cfg: BallisticsConfig) -> float:
    """抬高枪口补偿重力下坠。

    对给定的水平射程，解 atan(pitch) 使得落点回到目标高度：
        Δpitch ≈ atan(0.5·g·t / v0)，t 由射程与初速给出。
    """
    t = flight_time_s(range_mm, cfg)
    correction = math.degrees(math.atan2(0.5 * cfg.gravity_m_s2 * t,
                                         cfg.muzzle_speed_m_s))
    return pitch_deg + correction


@dataclass
class LeadConfig:
    """机关类型与当前估计参数。"""
    mode: str                              # fixed | random_fixed | small | large
    omega_rad_s: float = math.pi / 3.0     # 小机关恒定；大机关为拟合值
    a: float = 0.9                         # 大机关振幅【拟合得到】
    b: float = 1.19                        # 大机关偏置 = 2.090 - a


def leading_target_angle_deg(
    theta_now_deg: float,
    t_fly_s: float,
    cfg: LeadConfig,
    t_now_s: float = 0.0,
) -> float:
    """预测弹丸飞行 t_fly 后目标所在的机关转角（度）。"""
    if cfg.mode in ("fixed", "random_fixed"):
        return theta_now_deg % 360.0
    theta = math.radians(theta_now_deg)
    if cfg.mode == "small":
        predicted = theta + cfg.omega_rad_s * t_fly_s
    elif cfg.mode == "large":
        w = cfg.omega_rad_s
        predicted = (theta
                     - (cfg.a / w) * (math.cos(w * (t_now_s + t_fly_s))
                                      - math.cos(w * t_now_s))
                     + cfg.b * t_fly_s)
    else:
        raise ValueError(f"unknown mode: {cfg.mode}")
    return math.degrees(predicted) % 360.0


def unwrap_angles_deg(angles_deg: Sequence[float]) -> np.ndarray:
    """把 0~360 跳变的观测角度展开为连续角（弧度）。"""
    rad = np.deg2rad(np.asarray(angles_deg, dtype=float))
    return np.unwrap(rad)


@dataclass
class LargeFitResult:
    omega_rad_s: float
    a: float
    b: float
    C: float
    rms_error_rad: float
    samples: int

    def as_lead_config(self) -> LeadConfig:
        return LeadConfig(mode="large", omega_rad_s=self.omega_rad_s,
                          a=self.a, b=self.b)


class LargeMechanismFitter:
    """从 (时间, 机关角度) 观测序列拟合大机关速度函数参数。

    规则给定范围：a ∈ [0.780, 1.045]，ω ∈ [1.884, 2.000]，b = 2.090 − a。
    用展开后的角度做网格搜索 + 线性最小二乘，ω 取 1.884~2.000 步长 0.002。
    """

    A_RANGE = (0.780, 1.045)
    W_RANGE = (1.884, 2.000)
    W_STEP = 0.002

    def __init__(self, omega_step: float = W_STEP):
        self.omega_step = omega_step

    def fit(self, times_s: Sequence[float],
            angles_deg: Sequence[float]) -> Optional[LargeFitResult]:
        t = np.asarray(times_s, dtype=float)
        theta = unwrap_angles_deg(angles_deg)
        if len(t) < 5 or len(t) != len(theta):
            return None
        # θ(t) - 2.090t = A·[cos(ωt) + ωt] + C,  A = -a/ω
        y = theta - 2.090 * t
        best = None
        w = self.W_RANGE[0]
        while w <= self.W_RANGE[1] + 1e-9:
            x = np.cos(w * t) + w * t
            # 线性拟合 y = A x + C
            X = np.column_stack((x, np.ones_like(x)))
            sol, *_ = np.linalg.lstsq(X, y, rcond=None)
            A, C = float(sol[0]), float(sol[1])
            a = -A * w
            pred = X @ sol
            rms = float(np.sqrt(np.mean((y - pred) ** 2)))
            if self.A_RANGE[0] - 0.05 <= a <= self.A_RANGE[1] + 0.05:
                if best is None or rms < best[0]:
                    best = (rms, w, a, C)
            w += self.omega_step
        if best is None:
            # 放宽约束取全局最优，避免观测噪声导致无解
            w = self.W_RANGE[0]
            while w <= self.W_RANGE[1] + 1e-9:
                x = np.cos(w * t) + w * t
                X = np.column_stack((x, np.ones_like(x)))
                sol, *_ = np.linalg.lstsq(X, y, rcond=None)
                pred = X @ sol
                rms = float(np.sqrt(np.mean((y - pred) ** 2)))
                if best is None or rms < best[0]:
                    best = (rms, w, -float(sol[0]) * w, float(sol[1]))
                w += self.omega_step
        if best is None:
            return None
        rms, w, a, C = best
        return LargeFitResult(omega_rad_s=w, a=a, b=2.090 - a,
                              C=C, rms_error_rad=rms, samples=len(t))


def small_mechanism_fitter(times_s: Sequence[float],
                           angles_deg: Sequence[float]) -> Optional[float]:
    """从观测角度序列估计小机关角速度（rad/s），理论值 π/3。"""
    t = np.asarray(times_s, dtype=float)
    theta = unwrap_angles_deg(angles_deg)
    if len(t) < 2 or np.allclose(t, t[0]):
        return None
    slope = float(np.polyfit(t, theta, 1)[0])
    return abs(slope)
