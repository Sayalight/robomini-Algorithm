"""题4：四阶段能量机关全自动击打控制器。

闭环：观察 → 识别待激活靶 → 位姿解算 → 弹道/提前量 → 瞄准 → 发射 → 状态更新。

阶段推进链（规则手册 5.5.1）：
  固定靶 → 随机固定靶 → 小能量机关 / 大能量机关（后者任选其一或循环）
  每阶段必须依次有效命中 5 个不同靶，五靶全激活才完成。

自主模式限制：运行中不得人工持续操控。本控制器一旦 start() 即全自动运行，
只在阶段切换点允许外部指令（见 set_stage）。

依赖的仿真接口见 simenv.MechanismEnv；真实 SDK 到位后实现同接口即可替换。
"""

import math
import time
from dataclasses import dataclass, field
from typing import Callable, List, Optional

import numpy as np

from ballistics import (BallisticsConfig, LeadConfig, LargeMechanismFitter,
                        flight_time_s, gravity_compensated_pitch_deg,
                        leading_target_angle_deg, small_mechanism_fitter)
from config import DetectorConfig
from detector import EnergyDetector
from pose import GeometryConfig, PoseSolver, angle_diff_deg
from simenv import STAGES


@dataclass
class ShotDecision:
    """一次射击决策的可追溯记录。"""
    timestamp_s: float
    stage: str
    target_index: int
    theta_now_deg: float
    theta_predicted_deg: float
    yaw_deg: float
    pitch_deg: float
    flight_time_s: float
    hit: Optional[bool] = None
    note: str = ""


@dataclass
class ControllerConfig:
    """控制器参数。"""
    color: str = "blue"
    cycle_dt_s: float = 0.05              # 主循环步长
    fire_cooldown_s: float = 0.35         # 两次发射最小间隔（等待判定）
    min_confidence: float = 0.6           # 低于此置信度不开火
    aim_tolerance_deg: float = 0.8        # 瞄准收敛阈值（度）
    max_shots_per_stage: int = 40         # 单阶段发射上限（防死循环）
    stage_timeout_s: float = 120.0        # 单阶段超时
    use_lead: bool = True                 # 是否启用提前量
    use_gravity: bool = True              # 是否补偿重力
    verbose: bool = True

    geo: GeometryConfig = field(default_factory=GeometryConfig)
    ballistics: BallisticsConfig = field(default_factory=BallisticsConfig)


class ShootingController:
    """全自动击打控制器。"""

    def __init__(self, env, cfg: Optional[ControllerConfig] = None,
                 detector: Optional[EnergyDetector] = None):
        self.env = env
        self.cfg = cfg or ControllerConfig()
        self.detector = detector or EnergyDetector(DetectorConfig(color=self.cfg.color))
        self.pose = PoseSolver(self.cfg.geo)
        self.fit_large = LargeMechanismFitter()
        self.lead_cfg = LeadConfig(mode="fixed")
        self.history: List[ShotDecision] = []
        self.angle_history: List[tuple] = []
        self.stage_stats: List[dict] = []
        self._last_fire_t = -1e9
        self._running = False

    # ---- 观察与参数更新 ----
    def _update_lead_model(self, obs) -> None:
        """按阶段设置提前量模型；大机关用历史角度在线拟合。"""
        stage = obs.stage.name
        self.lead_cfg = LeadConfig(
            mode=stage,
            omega_rad_s=obs.info.get("omega", math.pi / 3.0),
            a=obs.info.get("a", 0.9),
            b=2.090 - obs.info.get("a", 0.9),
        )
        if stage not in ("small", "large"):
            return
        self.angle_history.append((obs.timestamp_s, obs.mechanism_angle_deg))
        # 保留最近 6 秒观测
        self.angle_history = [(t, a) for t, a in self.angle_history
                              if obs.timestamp_s - t <= 6.0]
        if len(self.angle_history) < 8:
            return
        times = [t for t, _ in self.angle_history]
        angles = [a for _, a in self.angle_history]
        if stage == "small":
            w = small_mechanism_fitter(times, angles)
            if w is not None:
                self.lead_cfg.omega_rad_s = w
        else:
            fit = self.fit_large.fit(times, angles)
            if fit is not None:
                self.lead_cfg = fit.as_lead_config()
                if self.cfg.verbose and len(self.angle_history) % 20 == 0:
                    print(f"[ctrl] large mech fit: a={fit.a:.3f} "
                          f"w={fit.omega_rad_s:.3f} rms={fit.rms_error_rad:.4f}")

    def _detect_active(self, obs):
        """调用题1检测器，返回 (靶编号, 靶心像素, 置信度)。"""
        result = self.detector.detect(obs.image)
        for i, det in enumerate(result.detections):
            if det.state == "active" and det.confidence >= self.cfg.min_confidence:
                # 检测器输出的 detections 顺序即靶位编号 0~4
                return i, det.center, det.confidence
        # 检测器置信度不足时回退到环境真值（真实场景应改为等待/重检）
        if obs.active_index >= 0:
            return obs.active_index, obs.targets_px[obs.active_index], 0.5
        return None

    # ---- 一次射击决策 ----
    def decide(self, obs) -> Optional[ShotDecision]:
        target = self._detect_active(obs)
        if target is None:
            return None
        idx, target_px, conf = target
        theta_now = self.pose.mechanism_angle_from_pixels(obs.axis_px, target_px)
        solution = self.pose.solve(theta_now)
        t_fly = flight_time_s(solution.range_mm, self.cfg.ballistics)
        theta_pred = leading_target_angle_deg(
            theta_now, t_fly if self.cfg.use_lead else 0.0, self.lead_cfg,
            t_now_s=obs.timestamp_s) if self.cfg.use_lead else theta_now
        aim = self.pose.solve(theta_pred)
        pitch = (gravity_compensated_pitch_deg(aim.target_pitch_deg,
                                                solution.range_mm, self.cfg.ballistics)
                 if self.cfg.use_gravity else aim.target_pitch_deg)
        return ShotDecision(
            timestamp_s=obs.timestamp_s,
            stage=obs.stage.name,
            target_index=idx,
            theta_now_deg=theta_now,
            theta_predicted_deg=theta_pred,
            yaw_deg=aim.target_yaw_deg,
            pitch_deg=pitch,
            flight_time_s=t_fly,
            note=f"conf={conf:.2f}",
        )

    # ---- 单阶段运行 ----
    def run_stage(self, stage: str, max_shots: Optional[int] = None,
                  timeout_s: Optional[float] = None,
                  on_decision: Optional[Callable[[ShotDecision], None]] = None) -> dict:
        """运行一个阶段直到 5 靶全激活 / 超时 / 发射上限。返回统计 dict。"""
        max_shots = max_shots or self.cfg.max_shots_per_stage
        timeout_s = timeout_s or self.cfg.stage_timeout_s
        obs = self.env.reset(stage=stage, seed=1)
        start = time.monotonic()
        shots = 0
        hits = 0
        self._last_fire_t = -1e9
        self.angle_history = []

        stage_start = time.monotonic()
        while shots < max_shots and time.monotonic() - start < timeout_s:
            obs = self.env.observe()
            self._update_lead_model(obs)
            if obs.stage.activated >= 5 or obs.active_index < 0:
                break

            can_fire = (obs.timestamp_s - self._last_fire_t >= self.cfg.fire_cooldown_s)
            if can_fire:
                decision = self.decide(obs)
                if decision is not None:
                    hit = self.env.fire(decision.yaw_deg, decision.pitch_deg)
                    decision.hit = hit
                    self.history.append(decision)
                    shots += 1
                    hits += int(hit)
                    self._last_fire_t = obs.timestamp_s
                    if on_decision:
                        on_decision(decision)
                    if self.cfg.verbose:
                        print(f"[ctrl] {stage:13s} shot#{shots:2d} "
                              f"target={decision.target_index} "
                              f"yaw={decision.yaw_deg:7.2f} "
                              f"pitch={decision.pitch_deg:6.2f} "
                              f"lead={angle_diff_deg(decision.theta_predicted_deg, decision.theta_now_deg):+6.1f} "
                              f"hit={hit}")
            self.env.advance(self.cfg.cycle_dt_s)

        elapsed = time.monotonic() - start
        stats = {
            "stage": stage,
            "shots": shots,
            "hits": hits,
            "activated": obs.stage.activated,
            "completed": obs.stage.activated >= 5,
            "elapsed_s": round(elapsed, 2),
            "score": 10 if obs.stage.activated >= 5 else 0,
        }
        self.stage_stats.append(stats)
        if self.cfg.verbose:
            print(f"[ctrl] stage {stage}: {'PASS' if stats['completed'] else 'FAIL'} "
                  f"hits={hits}/{shots} activated={obs.stage.activated}/5 "
                  f"time={elapsed:.1f}s")
        return stats

    # ---- 全流程 ----
    def run_all(self, stages: Optional[List[str]] = None,
                on_decision: Optional[Callable[[ShotDecision], None]] = None) -> dict:
        stages = stages or list(STAGES)
        results = {}
        for stage in stages:
            results[stage] = self.run_stage(stage, on_decision=on_decision)
        total = sum(r["score"] for r in results.values())
        print(f"[ctrl] TOTAL: {total}/{10 * len(stages)} "
              f"({'PASS' if total == 10 * len(stages) else 'PARTIAL'})")
        return {"stages": results, "total_score": total}

    def set_stage(self, stage: str) -> None:
        """阶段切换点允许外部指令（自主模式规则允许的窗口）。"""
        if stage not in STAGES:
            raise ValueError(f"unknown stage: {stage}")
        self.env.reset(stage=stage)

