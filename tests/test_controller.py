"""题4 集成测试：识别→解算→弹道→发射→状态更新四阶段闭环（mock 环境）。"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from controller import ControllerConfig, ShootingController
from simenv import MockConfig, MockMechanismEnv

STAGES = ("fixed", "random_fixed", "small", "large")


def run_stage(stage, **overrides):
    cfg = MockConfig(stage=stage, ammo=30, **overrides)
    env = MockMechanismEnv(cfg)
    ctrl = ShootingController(env, ControllerConfig(verbose=False))
    return ctrl.run_stage(stage, max_shots=25, timeout_s=30)


def test_all_stages():
    results = {s: run_stage(s) for s in STAGES}
    for stage, r in results.items():
        assert r["completed"], f"{stage} not completed: {r}"
        assert r["hits"] == 5, f"{stage} hits={r['hits']}, expected 5"
        assert r["score"] == 10
        print(f"[PASS] {stage:13s} hits={r['hits']}/5 "
              f"shots={r['shots']} time={r['elapsed_s']}s -> {r['score']}pt")
    total = sum(r["score"] for r in results.values())
    print(f"[PASS] four stages: {total}/40")
    return results


def test_detection_pipeline():
    """验证控制器确实走检测器识别（不是直接读环境真值）。"""
    env = MockMechanismEnv(MockConfig(stage="fixed", ammo=10, noise_sigma=0))
    ctrl = ShootingController(env, ControllerConfig(verbose=False))
    obs = env.observe()
    decision = ctrl.decide(obs)
    assert decision is not None
    # 检测器识别出的靶编号应等于环境真值
    assert decision.target_index == obs.active_index, (decision.target_index,
                                                       obs.active_index)
    assert "conf=1.00" in decision.note, decision.note
    print(f"[PASS] detection pipeline: index={decision.target_index} "
          f"yaw={decision.yaw_deg:.2f} pitch={decision.pitch_deg:.2f} "
          f"t_fly={decision.flight_time_s:.4f}s")


def test_lead_disabled_still_works():
    """固定靶下关闭提前量与重力补偿仍应命中。"""
    env = MockMechanismEnv(MockConfig(stage="fixed", ammo=10))
    cfg = ControllerConfig(verbose=False, use_lead=False, use_gravity=False)
    ctrl = ShootingController(env, cfg)
    r = ctrl.run_stage("fixed", max_shots=15, timeout_s=20)
    assert r["completed"], r
    print(f"[PASS] no-lead fixed target: hits={r['hits']}/5")


def main():
    test_detection_pipeline()
    test_all_stages()
    test_lead_disabled_still_works()
    print("RESULT: ALL PASS")


if __name__ == "__main__":
    main()
