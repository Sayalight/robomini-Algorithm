"""仿真环境适配接口 + 本地 mock 环境（题4）。

真实仿真 SDK 尚未提供。本模块定义最小接口 MechanismEnv，控制器只依赖这个接口，
SDK 到位后写一个子类把 SDK 的观察/动作映射过来即可，控制器代码不用改。

接口语义：
  reset(stage) -> Observation       重置到指定阶段
  observe()    -> Observation       获取当前观察（含图像与靶状态真值）
  fire(yaw_deg, pitch_deg) -> bool  按给定枪管绝对角发射，返回命中与否
  advance(dt_s) -> None             推进环境 dt 秒（机关转动、3 秒切换计时）

mock 环境按规则手册建模：
  - 5 靶 72° 等角，靶心轨迹半径 350 mm；
  - 四种模式：固定靶 / 随机固定靶 / 小机关(π/3) / 大机关(a·sin+b)；
  - 每次仅 1 个待激活靶；随机固定靶与小/大机关 3 秒未命中自动切换；
  - 命中判定用几何角度：瞄准绝对角与目标当前角误差在阈值内算命中。
"""

import math
import random
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

from synthetic import render_scene

STAGES = ("fixed", "random_fixed", "small", "large")


@dataclass
class StageState:
    """观察中的阶段信息。"""
    name: str
    target_count: int = 5
    activated: int = 0
    ammo: int = 999


@dataclass
class MechanismObservation:
    """一次观察。"""
    image: np.ndarray
    axis_px: Tuple[float, float]
    targets_px: Sequence[Tuple[float, float]]
    states: Sequence[str]                    # idle | active | done
    active_index: int                         # -1 表示本帧无待激活靶
    mechanism_angle_deg: float
    stage: StageState
    timestamp_s: float
    info: dict = field(default_factory=dict)


class MechanismEnv(ABC):
    """仿真环境抽象接口。真实 SDK 适配器继承此类。"""

    @abstractmethod
    def reset(self, stage: str = "fixed", seed: Optional[int] = None) -> MechanismObservation:
        ...

    @abstractmethod
    def observe(self) -> MechanismObservation:
        ...

    @abstractmethod
    def fire(self, yaw_deg: float, pitch_deg: float) -> bool:
        ...

    @abstractmethod
    def advance(self, dt_s: float) -> None:
        ...

    def close(self) -> None:
        pass


@dataclass
class MockConfig:
    """mock 环境参数。"""
    stage: str = "fixed"
    width: int = 960
    height: int = 540
    radius_px: float = 180.0
    center: Tuple[int, int] | None = None
    color: str = "blue"
    switch_seconds: float = 3.0
    hit_angle_tol_deg: float = 12.0          # 瞄准角误差容忍（简化命中判定）
    large_a: float = 0.9
    large_omega: float = 1.92
    small_omega: float = math.pi / 3.0
    ammo: int = 30
    noise_sigma: float = 3.0


class MockMechanismEnv(MechanismEnv):
    """本地 mock：用 synthetic 渲染图像，按规则推进阶段与灯效。"""

    def __init__(self, cfg: Optional[MockConfig] = None):
        self.cfg = cfg or MockConfig()
        self.rng = random.Random(0)
        self.t = 0.0
        self.theta_deg = 0.0
        self.activated: List[int] = []
        self.active_index = 0
        self.active_since = 0.0
        self.stage = self.cfg.stage
        self.ammo = self.cfg.ammo
        self.last_fire = None
        self._image = None
        self.reset(self.stage, seed=0)

    # ---- 机关运动 ----
    def _angular_speed(self) -> float:
        if self.stage in ("fixed", "random_fixed"):
            return 0.0
        if self.stage == "small":
            return math.degrees(self.cfg.small_omega)
        a, w = self.cfg.large_a, self.cfg.large_omega
        return math.degrees(a * math.sin(w * self.t) + (2.090 - a))

    # ---- 目标选择 ----
    def _choose_next(self, exclude: Optional[int] = None) -> None:
        remaining = [i for i in range(5) if i not in self.activated and i != exclude]
        if not remaining:
            remaining = [i for i in range(5) if i not in self.activated]
        self.active_index = self.rng.choice(remaining) if remaining else -1
        self.active_since = self.t

    def reset(self, stage: str = "fixed", seed: Optional[int] = None) -> MechanismObservation:
        if stage not in STAGES:
            raise ValueError(f"unknown stage: {stage}")
        if seed is not None:
            self.rng.seed(seed)
        self.stage = stage
        self.t = 0.0
        self.theta_deg = 0.0
        self.activated = []
        self.active_since = 0.0
        self.ammo = self.cfg.ammo
        self.active_index = 0
        return self.observe()

    def advance(self, dt_s: float) -> None:
        self.t += dt_s
        self.theta_deg = (self.theta_deg + self._angular_speed() * dt_s) % 360.0
        need_switch = self.stage in ("random_fixed", "small", "large")
        if need_switch and self.active_index >= 0:
            if self.t - self.active_since >= self.cfg.switch_seconds:
                self._choose_next(exclude=self.active_index)

    def observe(self) -> MechanismObservation:
        done = tuple(i for i in self.activated)
        active = self.active_index if self.active_index >= 0 else 0
        scene = render_scene(
            color=self.cfg.color,
            rotation_deg=self.theta_deg,
            active_index=active,
            done_indices=done,
            radius_px=self.cfg.radius_px,
            center=self.cfg.center,
            size=(self.cfg.width, self.cfg.height),
            noise_sigma=self.cfg.noise_sigma,
        )
        self._image = scene.image
        states = [t.state for t in scene.targets]
        targets_px = [t.center for t in scene.targets]
        return MechanismObservation(
            image=scene.image,
            axis_px=scene.center,
            targets_px=targets_px,
            states=states,
            active_index=self.active_index,
            mechanism_angle_deg=self.theta_deg,
            stage=StageState(name=self.stage, activated=len(self.activated),
                             ammo=self.ammo),
            timestamp_s=self.t,
            info={"a": self.cfg.large_a, "omega": self.cfg.large_omega,
                  "large_omega": self.cfg.large_omega},
        )

    def fire(self, yaw_deg: float, pitch_deg: float) -> bool:
        """命中判定：与 pose.py 共用几何，比较枪管绝对 yaw。

        靶心世界系 (R cosφ, R sinφ, 0)，枪口 (0, Δh, 1950)，
        期望 yaw = atan2(R cosφ, 1950)。控制器输出的 yaw 直接与之比较。
        """
        self.ammo -= 1
        if self.active_index < 0 or self.ammo < 0:
            return False
        from pose import GeometryConfig, PoseSolver
        geo = GeometryConfig()
        solver = PoseSolver(geo)
        phi = (self.theta_deg + self.active_index * 72.0) % 360.0
        expected = solver.solve(phi).target_yaw_deg
        err = abs(((yaw_deg - expected + 180) % 360) - 180)
        hit = err <= self.cfg.hit_angle_tol_deg
        self.last_fire = (yaw_deg, pitch_deg, hit)
        if hit:
            self.activated.append(self.active_index)
            if len(self.activated) >= 5:
                self.active_index = -1
            else:
                self._choose_next()
        return hit
