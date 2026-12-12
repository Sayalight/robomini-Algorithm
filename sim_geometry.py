"""仿真场地几何与弹道（与 robomini_sim/geometry.py 完全同一套约定）。

来源：https://github.com/tianze-dev/robomini_sim
  ros2_ws/src/robomini_sim/robomini_sim/geometry.py（MIT）

为什么单独复制一份：
  * 算法侧跑在独立的 ROS2 包里，不该 import 仿真内部包；
  * 本机（Windows，无 ROS2）也要能对同一套几何做离线单测；
  * 仿真给的 /gimbal_to_vision.yaw / .pitch 与 /vision_to_gimbal.yaw / .pitch
    用的就是这里的约定 —— 直接把本模块算出的角度下发即可，无需自行换算。

坐标系：世界系右手系，Z 向上，单位 m / rad。
  * 靶位置 p = axis + (R*cos(theta), 0, R*sin(theta))，theta = theta0 - hub_angle
  * yaw=0 时蓝方枪管指向 +Y、红方指向 -Y；逆时针（绕 +Z）为正
  * pitch 抬头为正
"""

from __future__ import annotations

import math
from dataclasses import dataclass

__all__ = [
    "TEAM_BLUE", "TEAM_RED", "TEAMS", "TARGET_COUNT", "TARGET_RADIUS",
    "AXIS_HEIGHT", "TARGET_PLATE_SIZE", "BALL_SPEED_DEFAULT", "GRAVITY",
    "YAW_LIMIT", "PITCH_MIN", "PITCH_MAX", "RUNES", "SimGeoConfig",
    "wrap_pi", "base_angles_deg", "target_angles", "target_position",
    "target_positions", "yaw_from_delta", "solve_ballistic", "target_yaw_pitch",
]

TEAM_BLUE = "blue"
TEAM_RED = "red"
TEAMS = (TEAM_BLUE, TEAM_RED)

TARGET_COUNT = 5
TARGET_RADIUS = 0.350          # m
AXIS_HEIGHT = 0.928            # m
TARGET_PLATE_SIZE = 0.195      # m，灯板方形边长
BALL_SPEED_DEFAULT = 12.0      # m/s，仿真缺省枪口速度
GRAVITY = 9.81

YAW_LIMIT = math.pi / 2.0
PITCH_MIN = math.radians(-10.0)
PITCH_MAX = math.radians(45.0)

TABLE_Z = 0.31

_BASE_ANGLES_DEG = {
    TEAM_BLUE: (-121.504, -49.504, 22.496, 94.496, 166.496),
    TEAM_RED: (-157.504, -85.504, -13.504, 58.496, 130.496),
}

RUNES = {
    TEAM_BLUE: {
        "axis": (0.0, -0.116, AXIS_HEIGHT),
        "base_angles_deg": _BASE_ANGLES_DEG[TEAM_BLUE],
        "launcher_xy": (0.0, -2.07),
        "forward_xy": (0.0, 1.0),
    },
    TEAM_RED: {
        "axis": (0.0, 0.116, AXIS_HEIGHT),
        "base_angles_deg": _BASE_ANGLES_DEG[TEAM_RED],
        "launcher_xy": (0.0, 2.07),
        "forward_xy": (0.0, -1.0),
    },
}


@dataclass(frozen=True)
class SimGeoConfig:
    """算法侧可覆盖的仿真几何（一般直接用仿真给定值，不需改）。"""
    team: str = TEAM_BLUE
    muzzle_speed_m_s: float = BALL_SPEED_DEFAULT
    gravity_m_s2: float = GRAVITY
    # 枪口世界坐标：None 时由 /launcher/<team>/state 的 muzzle 字段填充；
    # 未收到该话题时用下面的fallback（launcher_xy + 模型内 muzzle_link 偏移）
    muzzle_override: tuple | None = None


def check_team(team: str) -> str:
    if team not in TEAMS:
        raise ValueError(f"team must be one of {TEAMS}, got {team!r}")
    return team


def wrap_pi(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def base_angles_deg(team: str) -> tuple:
    return RUNES[check_team(team)]["base_angles_deg"]


def target_angles(team: str, hub_angle: float = 0.0) -> list:
    """5 靶当前 X-Z 极角（rad）：theta_i = theta0_i - hub_angle，归一到 (-pi, pi]。"""
    return [wrap_pi(math.radians(a) - float(hub_angle))
            for a in base_angles_deg(team)]


def target_position(team: str, angle_rad: float) -> tuple:
    """给定 X-Z 极角（rad），返回靶板中心世界坐标 (x, y, z)（m）。"""
    rune = RUNES[check_team(team)]
    axis = rune["axis"]
    return (axis[0] + TARGET_RADIUS * math.cos(angle_rad),
            axis[1],
            axis[2] + TARGET_RADIUS * math.sin(angle_rad))


def target_positions(team: str, hub_angle: float = 0.0) -> list:
    return [target_position(team, a) for a in target_angles(team, hub_angle)]


def yaw_from_delta(team: str, dx: float, dy: float) -> float:
    """由世界系水平位移 (dx, dy) 求接口 yaw（rad）。"""
    fx, fy = RUNES[check_team(team)]["forward_xy"]
    return math.atan2(fx * dy - fy * dx, fx * dx + fy * dy)


def solve_ballistic(team: str, muzzle: tuple, target: tuple,
                    speed: float = BALL_SPEED_DEFAULT,
                    gravity: float = GRAVITY) -> tuple:
    """枪口→靶心求 (yaw, pitch)，rad，含重力补偿，与 gz 插件物理模型一致。

    解 dz = d*tan(theta) - g*d^2/(2*v^2*cos^2(theta))，在俯仰限位内二分。
    """
    check_team(team)
    if speed <= 0:
        raise ValueError(f"speed must be positive, got {speed}")
    dx = float(target[0]) - float(muzzle[0])
    dy = float(target[1]) - float(muzzle[1])
    dz = float(target[2]) - float(muzzle[2])
    horizontal = math.hypot(dx, dy)
    yaw = yaw_from_delta(team, dx, dy)
    if horizontal < 1e-6:
        return yaw, PITCH_MAX if dz > 0 else PITCH_MIN

    def err(theta: float) -> float:
        c = math.cos(theta)
        return horizontal * math.tan(theta) - 0.5 * gravity * horizontal ** 2 / (speed * speed * c * c) - dz

    lo, hi = PITCH_MIN, PITCH_MAX
    if err(lo) > 0.0:
        return yaw, lo
    if err(hi) < 0.0:
        return yaw, hi
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if err(mid) < 0.0:
            lo = mid
        else:
            hi = mid
    return yaw, 0.5 * (lo + hi)


def target_yaw_pitch(team: str, muzzle: tuple, angle_rad: float,
                     speed: float = BALL_SPEED_DEFAULT,
                     gravity: float = GRAVITY) -> tuple:
    """一步到位：靶极角（rad）→ 可直接下发的 (yaw, pitch)（rad）。"""
    return solve_ballistic(team, muzzle, target_position(team, angle_rad),
                           speed=speed, gravity=gravity)


def default_muzzle(team: str) -> tuple:
    """未收到 /launcher/<team>/state 时的枪口坐标 fallback（m）。"""
    rune = RUNES[check_team(team)]
    x, y = rune["launcher_xy"]
    sign = 1.0 if team == TEAM_BLUE else -1.0
    return (x, y + sign * 0.095, TABLE_Z + 0.185 + 0.185)
