"""仿真适配层离线测试（无 ROS2）。

基准直接加载仿真仓库的 geometry.py，验证本侧移植的角度约定、弹道、
提前量与像素反解符号全部一致 —— 避免上了 ROS 才发现 yaw 接反。
"""
import importlib.util
import math
import os
import sys

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import sim_geometry as sg                    # noqa: E402
from ros_protocol import (                   # noqa: E402
    ProtocolMapper, RuneSnapshot, STAGE_NAMES, STATE_OFF, STATE_PENDING, STATE_ACTIVE,
    pixel_ray_target_angle_rad,
)

ROOT = os.path.dirname(HERE)
SIM_GEO_PATH = os.path.join(
    ROOT, "_sim_ref", "robomini_sim-main", "ros2_ws", "src",
    "robomini_sim", "robomini_sim", "geometry.py")

spec = importlib.util.spec_from_file_location("sim_upstream_geometry", SIM_GEO_PATH)
up = importlib.util.module_from_spec(spec)
spec.loader.exec_module(up)


def test_geometry_matches_upstream():
    for team in ("blue", "red"):
        for hub in (0.0, 0.7, -1.3, 5.0):
            mine = sg.target_angles(team, hub)
            theirs = up.target_angles(team, hub)
            assert len(mine) == len(theirs) == 5
            for a, b in zip(mine, theirs):
                assert abs(sg.wrap_pi(a - b)) < 1e-9, (team, hub, a, b)

        muzzle = sg.default_muzzle(team)
        for p in sg.target_positions(team, 0.4):
            y1, p1 = sg.solve_ballistic(team, muzzle, p, speed=12.0)
            y2, p2 = up.solve_ballistic(team, muzzle, p, speed=12.0)
            assert abs(y1 - y2) < 1e-9, (team, y1, y2)
            assert abs(p1 - p2) < 1e-9, (team, p1, p2)
    print("[PASS] geometry matches upstream robomini_sim for both teams")


def test_pixel_angle_signs():
    # 蓝方：相机右 = 世界 +X，靶在轴心右上角 -> 极角第一象限
    blue = ProtocolMapper(team="blue")
    a = blue.pixel_to_target_angle((640, 360), (740, 260))
    assert 0 < a < math.pi / 2, math.degrees(a)
    # 红方：相机右 = 世界 -X，图像右上角对应世界左上方 -> 极角第二象限
    red = ProtocolMapper(team="red")
    a_red = red.pixel_to_target_angle((640, 360), (740, 260))
    assert math.pi / 2 < a_red < math.pi, math.degrees(a_red)
    # 同一个世界方位，在两方图像里应该互为镜像
    assert abs(sg.wrap_pi(a - a_red)) > 1e-6
    print("[PASS] pixel->target-angle mirror handled (blue +X / red -X)")


def test_plan_no_lead_matches_target_yaw_pitch():
    team = "blue"
    idx = 2
    theta = sg.target_angles(team, 0.35)[idx]
    snap = RuneSnapshot(
        mode="fixed", stage=0, hub_angle=0.35,
        target_angles_rad=sg.target_angles(team, 0.35),
        target_states=(STATE_ACTIVE, STATE_OFF, STATE_PENDING, STATE_ACTIVE, STATE_OFF),
        bullet_speed=12.0, muzzle=sg.default_muzzle(team), stamp=1.0,
    )
    mapper = ProtocolMapper(team=team, use_lead=False)
    cmd = mapper.plan(snap)
    assert cmd is not None
    assert snap.pending_index == idx
    y_ref, p_ref = sg.target_yaw_pitch(team, snap.muzzle, theta, speed=12.0)
    assert abs(cmd.yaw_rad - y_ref) < 1e-9
    assert abs(cmd.pitch_rad - p_ref) < 1e-9
    assert cmd.predicted_hub_delta_rad == 0.0
    print(f"[PASS] fixed-target plan: yaw={math.degrees(y_ref):.3f} pitch={math.degrees(p_ref):.3f}")


def test_small_lead_sign():
    """hub 正向旋转 -> 靶极角减小，提前量应把瞄准角往小推。"""
    team = "blue"
    hub = 0.2
    angles = sg.target_angles(team, hub)
    states = [STATE_OFF] * 5
    states[1] = STATE_PENDING
    snap = RuneSnapshot(
        mode="small", stage=2, hub_angle=hub, mechanism_speed=math.pi / 3,
        target_angles_rad=angles, target_states=tuple(states),
        bullet_speed=12.0, muzzle=sg.default_muzzle(team), stamp=3.0,
    )
    mapper = ProtocolMapper(team=team, use_lead=True)
    cmd = mapper.plan(snap)
    assert cmd is not None
    assert cmd.predicted_hub_delta_rad > 0, "hub 增量应为正"
    theta_now = angles[1]
    assert sg.wrap_pi(cmd.target_angle_rad - theta_now) < 0, "靶极角应减小"
    print(f"[PASS] small lead: dHub={math.degrees(cmd.predicted_hub_delta_rad):+.2f}deg "
          f"dTheta={math.degrees(sg.wrap_pi(cmd.target_angle_rad - theta_now)):+.2f}deg")


def test_large_lead_fit():
    """用规则积分式生成 hub 序列，验证在线拟合能还原 a/ω 与提前量。"""
    a, w = 0.92, 1.94
    b = 2.090 - a
    C = 0.4
    dt = 0.05
    n = 200
    times = [i * dt for i in range(n)]

    def hub(t):
        return -(a / w) * math.cos(w * t) + b * t + C

    mapper = ProtocolMapper(team="blue", use_lead=True)
    for t in times:
        mapper.update_hub(t, hub(t))

    t0 = times[-1]
    snap = RuneSnapshot(
        mode="big", stage=3, hub_angle=hub(t0),
        mechanism_speed=a * math.sin(w * t0) + b,
        target_angles_rad=sg.target_angles("blue", hub(t0)),
        target_states=(STATE_OFF, STATE_OFF, STATE_PENDING, STATE_OFF, STATE_OFF),
        bullet_speed=12.0, muzzle=sg.default_muzzle("blue"), stamp=t0,
    )
    cmd = mapper.plan(snap)
    assert cmd is not None
    t_fly = cmd.flight_time_s
    expected = -(a / w) * (math.cos(w * (t0 + t_fly)) - math.cos(w * t0)) + b * t_fly
    err = abs(cmd.predicted_hub_delta_rad - expected)
    assert err < 0.02, (cmd.predicted_hub_delta_rad, expected, err)
    assert mapper._last_fit is not None
    assert abs(mapper._last_fit.omega_rad_s - w) < 0.01
    assert abs(mapper._last_fit.a - a) < 0.02
    print(f"[PASS] big lead fit: a={mapper._last_fit.a:.3f} w={mapper._last_fit.omega_rad_s:.3f} "
          f"dHub err={err:.4f}rad")


def test_pixel_ray_inverse_any_gimbal_pose():
    """投影->反解往返：任意云台角下都应还原靶极角（这是精确视觉路径的核心）。"""
    import numpy as np
    import ros_protocol as rp

    K = np.array([[1108.5, 0, 640], [0, 1108.5, 360], [0, 0, 1]], float)
    for team in ("blue", "red"):
        muzzle = sg.default_muzzle(team)
        target_theta = sg.target_angles(team, 0.3)[1]
        target = sg.target_position(team, target_theta)
        for yaw in (0.0, 0.20, -0.15):
            for pitch in (0.0, 0.12):
                base_yaw = 0.0 if team == "blue" else math.pi
                az = base_yaw + yaw
                ca, sa = math.cos(az), math.sin(az)
                cp, sp = math.cos(pitch), math.sin(pitch)
                Rz = np.array([[ca, -sa, 0], [sa, ca, 0], [0, 0, 1]])
                Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
                R = Rz @ Rx
                right = R @ np.array([1., 0., 0.])
                forward = R @ np.array([0., 1., 0.])
                down = R @ np.array([0., 0., -1.])
                v = np.array(target) - np.array(muzzle)
                depth = float(np.dot(v, forward))
                assert depth > 0
                px = K[0, 2] + K[0, 0] * float(np.dot(v, right)) / depth
                py = K[1, 2] + K[1, 1] * float(np.dot(v, down)) / depth
                recovered = pixel_ray_target_angle_rad(
                    team, (px, py), K, yaw, pitch, muzzle)
                assert recovered is not None
                assert abs(sg.wrap_pi(recovered - target_theta)) < 1e-9, (
                    team, yaw, pitch, math.degrees(recovered), math.degrees(target_theta))
    print("[PASS] pixel ray inverse exact for both teams at yaw/pitch != 0")


def test_no_pending_returns_none():
    snap = RuneSnapshot(
        mode="fixed", target_states=(STATE_OFF,) * 5,
        target_angles_rad=sg.target_angles("blue", 0.0))
    assert ProtocolMapper(team="blue").plan(snap) is None
    print("[PASS] no pending target -> None")


if __name__ == "__main__":
    test_geometry_matches_upstream()
    test_pixel_angle_signs()
    test_plan_no_lead_matches_target_yaw_pitch()
    test_small_lead_sign()
    test_large_lead_fit()
    test_pixel_ray_inverse_any_gimbal_pose()
    test_no_pending_returns_none()
    print("ALL SIM BRIDGE TESTS PASSED")
