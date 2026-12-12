#!/usr/bin/env python3
"""robomini_sim 自瞄节点：题1识别 + 题3解算 + 题4提前量闭环，部署到真实仿真。

运行环境（Ubuntu 24.04 + ROS2 Jazzy，仿真仓库已 build/source）：
    source /opt/ros/jazzy/setup.bash
    source <robomini_sim>/ros2_ws/install/setup.bash
    export PYTHONPATH=<本目录>:$PYTHONPATH       # 让节点能 import detector/ros_protocol
    python3 ros_autoaim.py --ros-args -p side:=blue

话题：
    订阅 /camera/image_raw       sensor_msgs/Image        相机画面（题1/题2）
    订阅 /camera/camera_info     sensor_msgs/CameraInfo   内参（可用于 PnP 增强）
    订阅 /gimbal_to_vision       GimbalToVision           实测云台角/弹速/发弹数
    订阅 /rune/state             RuneState                机关角/靶态/阶段/得分
    订阅 /launcher/<side>/state  std_msgs/String          枪口世界坐标
    发布 /vision_to_gimbal       VisionToGimbal           mode=1 瞄准 / mode=2 开火

决策策略：
    * 待激活靶：优先用 detector 从图像识别（题1），低置信度时回退 /rune/state 真值；
    * 靶极角：主路径用图像像素反解（不依赖内参），可选 --use-state-angle 直接用真值；
    * 提前量：固定靶 0；小机关用实测 speed；大机关在线拟合 a/ω 用规则积分式；
    * 开火：瞄准误差收敛 + 冷却时间到 + 云台就绪，mode=2 单发（仿真侧 3 发/s 节流）。

自主模式合规：start 后全自动，不需要人工持续操控。
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

# 让本文件既能在 vision/ 目录直接运行，也能被 ROS2 包 import
HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from config import DetectorConfig           # noqa: E402
from detector import EnergyDetector         # noqa: E402
from sim_geometry import default_muzzle as sg_default_muzzle  # noqa: E402
from ros_protocol import (                  # noqa: E402
    ProtocolMapper, RuneSnapshot, pixel_ray_target_angle_rad,
)


def _import_ros():
    try:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import Image, CameraInfo
        from std_msgs.msg import String
        from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
        from robomini_interfaces.srv import SetRuneMode
        from std_srvs.srv import Trigger
    except ImportError as exc:
        raise SystemExit(
            "[ros_autoaim] 缺少 ROS2 依赖。请在 Ubuntu 24.04 + ROS2 Jazzy 环境运行，"
            "并先 source /opt/ros/jazzy/setup.bash 与仿真的 install/setup.bash。\n"
            f"原始错误: {exc}"
        ) from exc
    return locals()


def _image_to_bgr(msg) -> np.ndarray:
    """sensor_msgs/Image -> cv2 BGR，不依赖 cv_bridge。"""
    arr = np.frombuffer(msg.data, dtype=np.uint8)
    enc = (msg.encoding or "rgb8").lower()
    if enc.startswith("rgba"):
        img = arr.reshape(msg.height, msg.width, 4)[:, :, :3]
        import cv2
        return cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR)
    if enc.startswith("bgra"):
        return arr.reshape(msg.height, msg.width, 4)[:, :, :3].copy()
    if enc.startswith("rgb") or enc.startswith("bgr"):
        img = arr.reshape(msg.height, msg.width, 3)
        if enc.startswith("rgb"):
            import cv2
            return cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR)
        return img.copy()
    if enc in ("mono8", "8uc1"):
        import cv2
        return cv2.cvtColor(arr.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported image encoding: {msg.encoding}")


def _parse_muzzle(payload: str):
    """解析 /launcher/<team>/state JSON 中的 muzzle 字段（避免依赖仿真内部包）。"""
    import json
    try:
        data = json.loads(payload)
        m = data.get("muzzle")
        if m and len(m) == 3:
            return tuple(float(v) for v in m)
    except (ValueError, TypeError, AttributeError):
        pass
    return None


def build_node_class():
    R = _import_ros()
    rclpy = R["rclpy"]
    Node = R["Node"]
    Image, CameraInfo = R["Image"], R["CameraInfo"]
    String = R["String"]
    GimbalToVision, VisionToGimbal = R["GimbalToVision"], R["VisionToGimbal"]
    SetRuneMode, Trigger = R["SetRuneMode"], R["Trigger"]

    class AutoAimNode(Node):
        def __init__(self, args):
            super().__init__("robomini_autoaim")

            def _declare(name, default):
                # rclpy 会自动声明 use_sim_time；重复声明会抛
                # ParameterAlreadyDeclaredException，这里统一做幂等处理。
                if not self.has_parameter(name):
                    self.declare_parameter(name, default)
                return self.get_parameter(name).value

            _declare("side", args.side)
            _declare("use_sim_time", True)
            _declare("fire_cooldown_s", args.fire_cooldown)
            _declare("aim_tol_deg", args.aim_tol_deg)
            _declare("min_confidence", args.min_confidence)
            _declare("use_lead", not args.no_lead)
            _declare("use_vision", not args.use_state_angle)
            _declare("no_fire", args.no_fire)
            _declare("loop_hz", args.loop_hz)

            g = lambda k: self.get_parameter(k).value  # noqa: E731
            self.side = str(g("side"))
            if self.side not in ("blue", "red"):
                raise RuntimeError(f"side must be blue/red, got {self.side!r}")
            self.cooldown = float(g("fire_cooldown_s"))
            self.aim_tol = math.radians(float(g("aim_tol_deg")))
            self.min_conf = float(g("min_confidence"))
            self.use_vision = bool(g("use_vision"))
            self.no_fire = bool(g("no_fire"))
            self.loop_hz = max(1.0, float(g("loop_hz")))

            self.mapper = ProtocolMapper(team=self.side, use_lead=bool(g("use_lead")))
            self.detector = EnergyDetector(DetectorConfig(color=self.side))

            # 最新话题缓存
            self.snap = RuneSnapshot()
            self._image = None
            self._camera_info = None
            self._last_stage = None
            self._last_fire_t = -1e9
            self._last_fire_count = -1  # 哨兵：首帧再与仿真侧 bullet_count 对齐
            self._shots = 0
            self._hits = 0
            self._last_log_t = -1e9

            # 订阅
            self.create_subscription(Image, "/camera/image_raw", self._on_image, 5)
            self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, 5)
            self.create_subscription(GimbalToVision, "/gimbal_to_vision", self._on_gimbal, 10)
            from robomini_interfaces.msg import RuneState
            self.create_subscription(RuneState, "/rune/state", self._on_rune_state, 10)
            self.create_subscription(String, f"/launcher/{self.side}/state", self._on_launcher_state, 10)
            # 发布
            self.pub_cmd = self.create_publisher(VisionToGimbal, "/vision_to_gimbal", 10)
            # 服务客户端（可选，用于演示指定阶段）
            self.cli_set_mode = self.create_client(SetRuneMode, "/rune/set_mode")
            self.cli_reset = self.create_client(Trigger, "/rune/reset")

            self.create_timer(1.0 / self.loop_hz, self._tick)
            self.get_logger().info(
                f"[autoaim] side={self.side} use_vision={self.use_vision} "
                f"use_lead={self.mapper.use_lead} no_fire={self.no_fire} "
                f"loop={self.loop_hz:.0f}Hz — 节点就绪")

        # ---- 回调：只更新缓存，不做重活 ----
        def _on_image(self, msg):
            try:
                self._image = _image_to_bgr(msg)
            except Exception as exc:
                self.get_logger().warn(f"[autoaim] image decode failed: {exc}", once=True)

        def _on_camera_info(self, msg):
            self._camera_info = np.asarray(msg.k, dtype=float).reshape(3, 3)

        def _on_gimbal(self, msg):
            s = self.snap
            s.gimbal_yaw = float(msg.yaw)
            s.gimbal_pitch = float(msg.pitch)
            s.bullet_speed = float(msg.bullet_speed)
            s.bullet_count = int(msg.bullet_count)

        def _on_launcher_state(self, msg):
            muzzle = _parse_muzzle(msg.data)
            if muzzle is not None:
                self.snap.muzzle = muzzle

        def _on_rune_state(self, msg):
            s = self.snap
            s.mode = str(msg.mode)
            s.stage = int(msg.stage)
            s.round = int(msg.round)
            s.hub_angle = float(msg.hub_angle)
            s.mechanism_speed = float(msg.speed)
            s.target_angles_rad = tuple(float(v) for v in msg.target_angles)
            s.target_states = tuple(int(v) for v in msg.target_states)
            s.score = int(msg.score)
            s.control_mode = str(msg.control_mode)
            s.stamp = (msg.stamp.sec + msg.stamp.nanosec * 1e-9)
            self.mapper.update_hub(s.stamp, s.hub_angle)

            if self._last_stage is None:
                self._last_stage = (s.mode, s.round)
                self.get_logger().info(f"[autoaim] 初始阶段 {s.mode} round={s.round}")
            elif (s.mode, s.round) != self._last_stage:
                self.get_logger().info(
                    f"[autoaim] 阶段推进 {self._last_stage[0]} -> {s.mode} "
                    f"round={s.round} score={s.score}")
                self._last_stage = (s.mode, s.round)
                self.mapper.reset_history()
                self._last_fire_t = -1e9

        # ---- 主循环 ----
        def _tick(self):
            s = self.snap
            if s.pending_index < 0:
                self._publish(0.0, 0.0, fire=False)
                return

            # 题1：从相机画面识别待激活靶；失败回退 /rune/state 真值
            vision_angle = None
            if self.use_vision and self._image is not None:
                try:
                    result = self.detector.detect(self._image)
                    if result.axis is not None:
                        for det in result.detections:
                            if det.state == "active" and det.confidence >= self.min_conf:
                                # 内参到位时用像素射线×靶平面求交（任意云台姿态成立）；
                                # 否则退化为图像中心差近似（要求云台接近零位）。
                                if self._camera_info is not None:
                                    vision_angle = pixel_ray_target_angle_rad(
                                        self.side, det.center, self._camera_info,
                                        s.gimbal_yaw, s.gimbal_pitch,
                                        s.muzzle or sg_default_muzzle(self.side))
                                if vision_angle is None:
                                    vision_angle = self.mapper.pixel_to_target_angle(
                                        result.axis, det.center)
                                break
                except Exception as exc:
                    self.get_logger().warn(f"[autoaim] detect failed: {exc}", once=True)

            cmd = self.mapper.plan(s, vision_angle_rad=vision_angle)
            if cmd is None:
                self._publish(0.0, 0.0, fire=False)
                return

            # 瞄准误差（rad）—— 等云台转到位再开火，避免移动中发射
            err_yaw = abs(self.mapper_wrap(s.gimbal_yaw - cmd.yaw_rad))
            err_pitch = abs(s.gimbal_pitch - cmd.pitch_rad)
            converged = err_yaw <= self.aim_tol and err_pitch <= self.aim_tol
            now = self._now()
            cooled = (now - self._last_fire_t) >= self.cooldown
            if self._last_fire_count < 0:
                # 首次收到反馈：对齐仿真侧计数，避免历史发弹数导致永不发射
                self._last_fire_count = s.bullet_count
            count_stable = s.bullet_count == self._last_fire_count
            if not count_stable and (now - self._last_fire_t) > 3.0 * self.cooldown:
                # 发射被仿真拒绝 / 球池暂时耗尽时计数不会增加。此处超时解锁，
                # 否则乐观 +1 的计数会让节点永久卡在“等待上一发登记”状态。
                self._last_fire_count = s.bullet_count
                count_stable = True

            fire = bool(converged and cooled and count_stable and not self.no_fire)
            if fire:
                self._last_fire_t = now
                self._last_fire_count = s.bullet_count + 1
                self._shots += 1

            self._publish(cmd.yaw_rad, cmd.pitch_rad, fire=fire)

            # 命中统计：bullet_count 增加且 pending 靶变了
            if s.bullet_count > self._last_fire_count:
                self._last_fire_count = s.bullet_count
            if now - self._last_log_t >= 5.0:
                self._last_log_t = now
                self.get_logger().info(
                    f"[autoaim] {s.mode:12s} pending={s.pending_index} "
                    f"yaw={math.degrees(cmd.yaw_rad):+6.2f} pitch={math.degrees(cmd.pitch_rad):+5.2f} "
                    f"src={cmd.source} dHub={math.degrees(cmd.predicted_hub_delta_rad):+.2f}deg "
                    f"tfly={cmd.flight_time_s:.3f}s shots={self._shots} score={s.score}")

        @staticmethod
        def mapper_wrap(a: float) -> float:
            return math.atan2(math.sin(a), math.cos(a))

        def _now(self) -> float:
            return float(self.get_clock().now().nanoseconds) * 1e-9

        def _publish(self, yaw: float, pitch: float, fire: bool) -> None:
            msg = VisionToGimbal()
            msg.mode = 2 if fire else 1
            msg.yaw = float(yaw)
            msg.pitch = float(pitch)
            msg.yaw_vel = 0.0
            msg.yaw_acc = 0.0
            msg.pitch_vel = 0.0
            msg.pitch_acc = 0.0
            self.pub_cmd.publish(msg)

        # ---- 可选外部指令（阶段切换窗口内允许） ----
        def set_stage(self, mode: str, a: float = 0.0, omega: float = 0.0):
            if not self.cli_set_mode.wait_for_service(timeout_sec=2.0):
                self.get_logger().warn("[autoaim] /rune/set_mode 不可用")
                return
            req = SetRuneMode.Request()
            req.mode = mode
            req.a = float(a)
            req.omega = float(omega)
            return self.cli_set_mode.call_async(req)

        def reset(self):
            if self.cli_reset.wait_for_service(timeout_sec=2.0):
                return self.cli_reset.call_async(Trigger.Request())

    return AutoAimNode, rclpy


def parse_args(argv=None):
    p = argparse.ArgumentParser(description="robomini_sim 自瞄节点")
    p.add_argument("--side", default="blue", choices=["blue", "red"])
    p.add_argument("--fire-cooldown", type=float, default=0.45)
    p.add_argument("--aim-tol-deg", type=float, default=1.0)
    p.add_argument("--min-confidence", type=float, default=0.6)
    p.add_argument("--loop-hz", type=float, default=20.0)
    p.add_argument("--no-lead", action="store_true", help="关闭提前量（对照实验）")
    p.add_argument("--use-state-angle", action="store_true",
                   help="直接用 /rune/state.target_angles 真值（跳过视觉反解）")
    p.add_argument("--no-fire", action="store_true", help="只瞄准不开火（调试）")
    # ROS2 参数也可覆盖，这里只收集非 ros 参数
    args, unknown = p.parse_known_args(argv)
    return args, unknown


def main(argv=None):
    args, unknown = parse_args(argv)
    NodeCls, rclpy = build_node_class()
    rclpy.init(args=unknown if unknown else None)
    node = None
    try:
        node = NodeCls(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
