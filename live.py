"""持续调用摄像头的实时灯效检测 —— 稳定运行版。

与 main.py 的分工：
  main.py  多功能演示入口（合成图 / 图片 / 视频 / 相机），用于快速验证算法；
  live.py  只做一件事：持续调用摄像头并实时检测，做到能长时间无人值守运行。

稳定性特性：
  1. 无限循环，直到 q / Esc / Ctrl+C 才退出（不会跑固定帧数自己停）；
  2. 摄像头读失败自动重连，指数退避，掉线不会让程序退出；
  3. 单帧检测异常被隔离，画面继续，不中断整体循环；
  4. 录像先写系统临时目录，正常退出才移动到 captures/，强杀不留半成品；
  5. headless OpenCV 自动降级为无窗口模式（仍持续运行并录像）；
  6. 每 10 秒打印一次运行摘要，识别到 ACTIVE 靶时即时提示；
  7. 可选 CSV 状态日志，逐帧记录轴心、半径、目标靶与耗时。

用法：
  python live.py --index 0 --color blue                       # 持续检测
  python live.py --index 0 --color blue --record               # 持续检测 + 录像
  python live.py --index 0 --color blue --no-display --record --log
  python live.py --frames 300                                 # 测试用：跑 300 帧自动停
"""

import argparse
import csv
import os
import shutil
import signal
import tempfile
import time
from datetime import datetime
from pathlib import Path

import cv2

from config import DetectorConfig
from detector import EnergyDetector
from draw import draw_detections
from imageio_compat import imwrite_unicode

ROOT = Path(__file__).resolve().parent
WINDOW = "RoboMini | LIVE detection"


def gui_available() -> bool:
    """判断 OpenCV 是否带窗口支持（headless 版 imshow 会直接抛异常）。"""
    for line in cv2.getBuildInformation().splitlines():
        if line.strip().startswith("GUI:"):
            return line.split(":", 1)[1].strip().upper() != "NONE"
    return True


class StopFlag:
    """Ctrl+C / SIGTERM 优雅退出标志。"""

    def __init__(self):
        self.stop = False

    def __call__(self, signum, frame):
        self.stop = True
        print(f"\n[live] shutdown requested (signal {signum})")


class CameraLink:
    """带自动重连的摄像头链路。

    连续 read_fail_limit 次读失败后释放并重新 open，重连间隔指数退避，
    上限 reconnect_max_delay 秒。重新连上后重置退避。
    """

    def __init__(self, index, width=None, height=None, fps=None,
                 read_fail_limit=10, reconnect_max_delay=8.0):
        self.index = index
        self.width = width
        self.height = height
        self.fps_request = fps
        self.read_fail_limit = read_fail_limit
        self.reconnect_max_delay = reconnect_max_delay
        self.cap = None
        self.fail_count = 0
        self.delay = 0.5
        self.reconnects = 0

    def open(self) -> bool:
        self.release()
        cap = cv2.VideoCapture(self.index)
        if not cap.isOpened():
            cap.release()
            return False
        if self.width:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height:
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if self.fps_request:
            cap.set(cv2.CAP_PROP_FPS, self.fps_request)
        self.cap = cap
        self.fail_count = 0
        return True

    def read(self):
        """返回 (ok, frame)；内部处理断连重试，不向上抛异常。"""
        if self.cap is None:
            if not self.open():
                time.sleep(self.delay)
                self.delay = min(self.delay * 2, self.reconnect_max_delay)
                return False, None
            print(f"[live] camera connected: {self.describe()}")
            self.delay = 0.5

        try:
            ok, frame = self.cap.read()
        except cv2.error:
            ok, frame = False, None

        if ok and frame is not None and frame.size:
            self.fail_count = 0
            self.delay = 0.5
            return True, frame

        self.fail_count += 1
        if self.fail_count >= self.read_fail_limit:
            print(f"[live] camera stalled ({self.fail_count} failed reads), reconnecting...")
            self.release()
            self.reconnects += 1
            time.sleep(self.delay)
            self.delay = min(self.delay * 2, self.reconnect_max_delay)
            self.fail_count = 0
        return False, None

    def describe(self) -> str:
        if self.cap is None:
            return f"camera index {self.index} (disconnected)"
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        return f"camera index {self.index} ({w}x{h})"

    def release(self) -> None:
        if self.cap is not None:
            try:
                self.cap.release()
            except cv2.error:
                pass
            self.cap = None


class Recorder:
    """持续录像：先写临时文件，正常结束才移动到目标路径。"""

    def __init__(self, out_path: Path, fps: float, enabled: bool):
        self.out_path = out_path
        self.fps = fps
        self.enabled = enabled
        self.writer = None
        self.temp_path = None
        self.frames = 0
        self.shape = None

    def write(self, frame) -> None:
        if not self.enabled:
            return
        h, w = frame.shape[:2]
        if self.writer is None:
            self._open(w, h)
        elif (h, w) != self.shape:
            # 重连后分辨率可能变化，重建 writer
            self.writer.release()
            self._open(w, h)
        self.writer.write(frame)
        self.frames += 1

    def _open(self, w: int, h: int) -> None:
        fd, self.temp_path = tempfile.mkstemp(suffix=".mp4", prefix="robomini_live_")
        os.close(fd)
        self.writer = cv2.VideoWriter(
            self.temp_path, cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (w, h))
        if not self.writer.isOpened():
            raise RuntimeError("cannot open video writer")
        self.shape = (h, w)
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        print(f"[live] recording -> {self.out_path}")

    def close(self) -> None:
        if self.writer is not None:
            self.writer.release()
            self.writer = None
        if self.temp_path and os.path.exists(self.temp_path):
            self.out_path.parent.mkdir(parents=True, exist_ok=True)
            shutil.move(self.temp_path, self.out_path)
            print(f"[live] video saved: {self.out_path} "
                  f"({self.frames} frames, {self.out_path.stat().st_size} bytes)")
            self.temp_path = None


class StateLogger:
    """逐帧状态日志（CSV）；关闭时为空操作。"""

    HEADER = ["frame", "ts", "elapsed_ms", "fps", "axis_x", "axis_y",
              "radius", "active_idx", "active_conf", "states"]

    def __init__(self, enabled: bool, path: Path | None):
        self.enabled = enabled
        self.path = path
        self.file = None
        self.writer = None
        if enabled and path is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            self.file = open(path, "w", newline="", encoding="utf-8-sig")
            self.writer = csv.writer(self.file)
            self.writer.writerow(self.HEADER)
            print(f"[live] state log -> {path}")

    def log(self, frame_idx, elapsed, fps_avg, result) -> None:
        if not self.enabled or self.writer is None:
            return
        active_idx, active_conf, states = -1, 0.0, ""
        if result is not None:
            states = "|".join(d.state for d in result.detections)
            for i, det in enumerate(result.detections):
                if det.state == "active":
                    active_idx, active_conf = i, det.confidence
                    break
            ax = "" if result.axis is None else f"{result.axis[0]:.1f}"
            ay = "" if result.axis is None else f"{result.axis[1]:.1f}"
            radius = f"{result.radius:.1f}"
        else:
            ax = ay = radius = ""
        self.writer.writerow([
            frame_idx, datetime.now().isoformat(timespec="milliseconds"),
            f"{elapsed * 1000:.2f}", f"{fps_avg:.1f}", ax, ay, radius,
            active_idx, active_conf, states,
        ])
        self.file.flush()

    def close(self) -> None:
        if self.file is not None:
            self.file.close()
            self.file = None


def overlay_status(img, lines, color=(30, 30, 30)):
    """在画面底部叠半透明状态条，不修改原图。"""
    out = img.copy()
    y = out.shape[0] - 12 - 18 * (len(lines) - 1)
    for line in lines:
        (tw, th), _ = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(out, (8, y - th - 6), (16 + tw, y + 4), (235, 235, 235), -1)
        cv2.putText(out, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, color, 1, cv2.LINE_AA)
        y += 18
    return out


def parse_args():
    p = argparse.ArgumentParser(description="持续调用摄像头的实时灯效检测")
    p.add_argument("--index", type=int, default=0, help="相机索引")
    p.add_argument("--color", choices=["blue", "red"], default="blue", help="本方阵营灯色")
    p.add_argument("--width", type=int, default=None)
    p.add_argument("--height", type=int, default=None)
    p.add_argument("--camera-fps", type=float, default=None, help="请求相机采集帧率")
    p.add_argument("--no-display", action="store_true", help="不弹窗（无人值守用）")
    p.add_argument("--record", action="store_true", help="持续录像")
    p.add_argument("--record-path", type=str, default=None)
    p.add_argument("--fps", type=float, default=20.0, help="录像帧率")
    p.add_argument("--frames", type=int, default=None, help="测试用：处理 N 帧后自动退出")
    p.add_argument("--max-seconds", type=float, default=None,
                   help="可选：运行 N 秒后自动退出（不设则无限运行）")
    p.add_argument("--log", action="store_true", help="写逐帧状态 CSV")
    p.add_argument("--log-path", type=str, default=None)
    p.add_argument("--no-axis", action="store_true", help="不画机关轴心与半径")
    p.add_argument("--quiet", action="store_true", help="不打印 10 秒摘要")
    p.add_argument("--target-fps", type=float, default=30.0,
                   help="无窗口模式的循环节流帧率（0=不节流）")
    return p.parse_args()


def main():
    args = parse_args()
    stop = StopFlag()
    signal.signal(signal.SIGINT, stop)
    if hasattr(signal, "SIGTERM"):
        try:
            signal.signal(signal.SIGTERM, stop)
        except (ValueError, OSError):
            pass

    no_display = args.no_display
    if not no_display and not gui_available():
        print("[live] WARNING: OpenCV has no GUI support; switching to no-window mode.")
        print("[live] Use --record to keep the result on disk.")
        no_display = True

    cfg = DetectorConfig(color=args.color)
    detector = EnergyDetector(cfg)
    camera = CameraLink(args.index, args.width, args.height, args.camera_fps)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    record_path = (Path(args.record_path) if args.record_path
                   else ROOT / "captures" / f"live_{stamp}.mp4")
    log_path = (Path(args.log_path) if args.log_path
                else ROOT / "captures" / f"states_{stamp}.csv")
    recorder = Recorder(record_path, args.fps, args.record)
    logger = StateLogger(args.log, log_path)

    print(f"[live] starting: color={args.color}, target={camera.describe()}")
    print("[live] press q / Esc or Ctrl+C to stop; s saves a screenshot")

    frame_idx = 0
    detect_errors = 0
    fps_avg = 0.0
    started_at = time.monotonic()
    last_report = started_at
    last_active_notice = 0.0
    last_active_idx = -1

    try:
        while not stop.stop:
            if args.frames and frame_idx >= args.frames:
                print(f"[live] reached {args.frames} frames, stopping")
                break
            if args.max_seconds and time.monotonic() - started_at >= args.max_seconds:
                print(f"[live] reached {args.max_seconds}s time limit, stopping")
                break

            ok, frame = camera.read()
            if not ok:
                time.sleep(0.05)
                continue

            started = time.perf_counter()
            result, annotated = None, frame.copy()
            try:
                result = detector.detect(frame)
                annotated = draw_detections(frame, result, show_axis=not args.no_axis)
            except Exception as exc:  # 单帧异常隔离：不能让持续循环崩掉
                detect_errors += 1
                if detect_errors <= 3:
                    print(f"[live] detection error on frame {frame_idx}: {exc}")

            elapsed = time.perf_counter() - started
            inst_fps = 1.0 / elapsed if elapsed > 0 else 0.0
            fps_avg = inst_fps if frame_idx == 0 else 0.9 * fps_avg + 0.1 * inst_fps
            frame_idx += 1

            active_idx = -1
            states = ""
            if result is not None:
                states = "|".join(d.state for d in result.detections)
                for i, det in enumerate(result.detections):
                    if det.state == "active":
                        active_idx = i
                        break
            now = time.monotonic()
            if (active_idx >= 0 and active_idx != last_active_idx
                    and now - last_active_notice > 1.0):
                conf = result.detections[active_idx].confidence
                print(f"[live] ACTIVE target: index {active_idx}, confidence {conf:.2f}")
                last_active_notice = now
            last_active_idx = active_idx

            status = [
                f"FPS {fps_avg:.1f} | frame {frame_idx} | reconnects {camera.reconnects}",
                f"color={args.color} | active={active_idx} | states={states}",
            ]
            if detect_errors:
                status.append(f"detection errors: {detect_errors}")
            annotated = overlay_status(annotated, status)

            try:
                recorder.write(annotated)
            except Exception as exc:
                print(f"[live] recorder error: {exc}; stopping recording")
                recorder.close()
                recorder.enabled = False

            logger.log(frame_idx, elapsed, fps_avg, result)

            if not no_display:
                cv2.imshow(WINDOW, annotated)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    print("[live] quit key pressed")
                    break
                if key == ord("s"):
                    out = ROOT / "captures" / f"capture_{datetime.now():%Y%m%d_%H%M%S}.png"
                    out.parent.mkdir(parents=True, exist_ok=True)
                    if imwrite_unicode(out, annotated):
                        print(f"[live] screenshot saved: {out}")
            elif args.target_fps > 0:
                time.sleep(max(0.0, 1.0 / args.target_fps - elapsed))

            if not args.quiet and now - last_report >= 10.0:
                print(f"[live] summary: {frame_idx} frames, {fps_avg:.1f} fps, "
                      f"reconnects={camera.reconnects}, errors={detect_errors}")
                last_report = now
    except KeyboardInterrupt:
        stop.stop = True
    finally:
        camera.release()
        recorder.close()
        logger.close()
        if not no_display:
            try:
                cv2.destroyAllWindows()
            except cv2.error:
                pass
        print(f"[live] stopped. total frames={frame_idx}, "
              f"reconnects={camera.reconnects}, errors={detect_errors}")


if __name__ == "__main__":
    main()
