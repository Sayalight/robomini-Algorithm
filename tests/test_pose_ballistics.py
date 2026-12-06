"""题3/题4 单元测试：位姿解算精度、弹道提前量、大机关参数拟合。"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np

from ballistics import (BallisticsConfig, LeadConfig, LargeMechanismFitter,
                        flight_time_s, gravity_drop_mm,
                        gravity_compensated_pitch_deg, leading_target_angle_deg)
from pose import (GeometryConfig, PoseSolver, angle_diff_deg,
                  intrinsics_from_fov, target_corners_mm)


def test_geometry_and_angles():
    geo = GeometryConfig()
    solver = PoseSolver(geo)
    # 靶位角度 → 世界坐标：0° 在 +X，90° 在 +Y
    assert np.allclose(solver.target_world_from_angle(0), (350, 0, 0), atol=1e-6)
    assert np.allclose(solver.target_world_from_angle(90), (0, 350, 0), atol=1e-6)
    # 枪口零位：θ=0 时靶在 +X，枪口在 +Z 1950mm，yaw 应为 atan2(350,1950)
    sol = solver.solve(0)
    expected_yaw = math.degrees(math.atan2(350, 1950))
    assert abs(sol.target_yaw_deg - expected_yaw) < 1e-6
    # 枪口正前方（轴心，θ 无穷远近似）yaw≈0
    assert abs(solver.solve(0, current_yaw_deg=expected_yaw).delta_yaw_deg) < 1e-6
    print(f"[PASS] geometry: yaw@0={sol.target_yaw_deg:.3f}°, range={sol.range_mm:.1f}mm")


def test_pixels_to_angle():
    """像素方向 → 机关角：y 向下要取反。"""
    axis = (480, 270)
    cases = [((680, 270), 0.0), ((480, 70), 90.0),
             ((280, 270), 180.0), ((480, 470), 270.0)]
    for target, expected in cases:
        got = PoseSolver.mechanism_angle_from_pixels(axis, target)
        assert abs(angle_diff_deg(got, expected)) < 1e-6, (target, got, expected)
    # 缩放不影响角度：距离减半仍得同一角度
    got2 = PoseSolver.mechanism_angle_from_pixels(axis, (580, 170))
    assert abs(angle_diff_deg(got2, 45.0)) < 1e-6
    print("[PASS] pixels->angle: 4 directions + scale invariance")


def test_pnp_path():
    """PnP：已知四角点与内参，反解靶心距离应接近真值。"""
    K = np.array([[800, 0, 480], [0, 800, 270], [0, 0, 1]], float)
    corners = target_corners_mm(30, 30)
    # 靶面法向朝 +Z（相机方向），靶心在相机系 (0,0,1500)
    pts3d = corners.copy()
    ok, rvec, tvec = __import__("cv2").solvePnP(
        pts3d, np.array([[450, 240], [510, 240], [510, 300], [450, 300]], float),
        K, None)
    assert ok and tvec is not None
    solver = PoseSolver()
    sol, rvec2, tvec2 = solver.solve_with_pnp(
        corners, [[450, 240], [510, 240], [510, 300], [450, 300]], K)
    # 靶面 60mm 投影为 60px，fx=800 → 真值距离 800mm
    assert sol is not None and abs(sol.range_mm - 800) < 20
    print(f"[PASS] PnP: recovered range={sol.range_mm:.1f}mm (true 800)")

    K2 = intrinsics_from_fov(960, 540, 60.0)
    assert K2[0, 0] > 0 and abs(K2[0, 2] - 480) < 1e-6
    print("[PASS] intrinsics from FOV")


def test_ballistics():
    cfg = BallisticsConfig(muzzle_speed_m_s=18.0)
    tf = flight_time_s(2000, cfg)
    assert abs(tf - 2.0 / 18.0) < 1e-9
    drop = gravity_drop_mm(2000, cfg)
    assert 50 < drop < 70, drop
    pitch_c = gravity_compensated_pitch_deg(2.0, 2000, cfg)
    assert pitch_c > 2.0
    print(f"[PASS] ballistics: t={tf:.4f}s drop={drop:.1f}mm pitch 2.0->{pitch_c:.3f}°")


def test_lead_prediction():
    # 固定靶无提前量
    cfg = LeadConfig(mode="fixed")
    assert abs(leading_target_angle_deg(30, 0.5, cfg) - 30) < 1e-9
    # 小机关匀速 π/3，0.5s 转 30°
    cfg = LeadConfig(mode="small", omega_rad_s=math.pi / 3)
    predicted = leading_target_angle_deg(0, 0.5, cfg)
    assert abs(angle_diff_deg(predicted, 30.0)) < 1e-6
    print(f"[PASS] lead small: 0° + 0.5s -> {predicted:.2f}°")

    # 大机关：用解析积分公式独立验证
    a, w, b = 0.9, 1.92, 2.090 - 0.9
    cfg = LeadConfig(mode="large", omega_rad_s=w, a=a, b=b)
    t0, dt = 1.3, 0.25
    theta0 = 45.0
    expected = (theta0
                - math.degrees((a / w) * (math.cos(w * (t0 + dt)) - math.cos(w * t0)))
                + math.degrees(b * dt))
    got = leading_target_angle_deg(theta0, dt, cfg, t_now_s=t0)
    assert abs(angle_diff_deg(got, expected)) < 1e-6, (got, expected)
    print(f"[PASS] lead large: {theta0}° + {dt}s -> {got:.3f}° (analytic {expected:.3f}°)")


def test_large_fitter():
    """拟合：用已知 a/ω 生成观测，再反解，误差应在 2% 内。"""
    a_true, w_true = 0.92, 1.94
    C0 = 2.0
    t = np.linspace(0, 5.5, 60)
    # θ(t) = -(a/w)cos(wt) + b·t + C，b=2.090−a
    theta = -(a_true / w_true) * np.cos(w_true * t) + (2.090 - a_true) * t + C0
    fit = LargeMechanismFitter().fit(t, np.degrees(theta))
    assert fit is not None
    assert abs(fit.a - a_true) < 0.03, fit.a
    assert abs(fit.omega_rad_s - w_true) < 0.03, fit.omega_rad_s
    print(f"[PASS] large fit: a={fit.a:.3f} (true {a_true}), "
          f"w={fit.omega_rad_s:.3f} (true {w_true}), rms={fit.rms_error_rad:.5f}")


def main():
    tests = [test_geometry_and_angles, test_pixels_to_angle, test_pnp_path,
             test_ballistics, test_lead_prediction, test_large_fitter]
    for t in tests:
        t()
    print("RESULT: ALL PASS")


if __name__ == "__main__":
    main()
