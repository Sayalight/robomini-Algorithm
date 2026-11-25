"""题1 + 题2 演示入口：调用相机/视频/图片，实时识别并标注灯效。

用法：
  # 合成图（无相机/素材时验证算法）
  python main.py --source synthetic --color blue --rotation 30 --active 0 --done 1,2
  # 本机相机实时显示（题2）
  python main.py --source camera --index 0 --color blue
  # 相机实时显示 + 持续录像到 captures/record_*.mp4
  python main.py --source camera --index 0 --color blue --record
  # 无人值守录 120 帧（不弹窗，用于自动测试/批量采集）
  python main.py --source camera --color blue --record --no-display --frames 120

按键：q / Esc 退出并结束录像，s 保存当前标注帧到 captures/
"""

import argparse
import os
import shutil
import tempfile
import time
from datetime import datetime
from pathlib import Path

import cv2

from camera import VideoSource
from config import DetectorConfig
from detector import EnergyDetector
from draw import draw_detections
from imageio_compat import imwrite_unicode
from synthetic import render_scene

ROOT = Path(__file__).resolve().parent


def gui_available() -> bool:
    """判断当前 OpenCV 是否带窗口支持（headless 版 imshow 会直接抛异常）。"""
    for line in cv2.getBuildInformation().splitlines():
        if line.strip().startswith("GUI:"):
            return line.split(":", 1)[1].strip().upper() != "NONE"
    return True


def parse_args():
    p = argparse.ArgumentParser(description="能量机关灯效识别（题1+题2）")
    p.add_argument("--source", choices=["camera", "video", "image", "synthetic"],
                   default="synthetic")
    p.add_argument("--index", type=int, default=0, help="相机索引")
    p.add_argument("--path", type=str, default=None, help="图片或视频路径")
    p.add_argument("--color", choices=["blue", "red"], default="blue", help="本方阵营灯色")
    p.add_argument("--rotation", type=float, default=0.0, help="合成机关旋转角（度）")
    p.add_argument("--active", type=int, default=0, help="合成图待激活靶编号")
    p.add_argument("--done", type=str, default="1,2", help="合成图已激活靶编号，逗号分隔")
    p.add_argument("--width", type=int, default=None)
    p.add_argument("--height", type=int, default=None)
    p.add_argument("--axis-x", type=float, default=None, help="机关轴心标定 x（可选）")
    p.add_argument("--axis-y", type=float, default=None, help="机关轴心标定 y（可选）")
    p.add_argument("--no-axis", action="store_true", help="不绘制机关轴心与半径")
    p.add_argument("--save", type=str, default=None, help="合成模式下直接保存结果图并退出")
    p.add_argument("--no-display", action="store_true", help="不打开显示窗口（服务器/批处理用）")
    p.add_argument("--record", action="store_true", help="持续录像，输出到 captures/record_*.mp4")
    p.add_argument("--record-path", type=str, default=None, help="自定义录像输出路径")
    p.add_argument("--frames", type=int, default=None, help="录/读满指定帧数后自动退出")
    p.add_argument("--fps", type=float, default=20.0, help="录像帧率")
    return p.parse_args()


def make_scene(args):
    done = tuple(int(x) for x in args.done.split(",") if x.strip())
    return render_scene(
        color=args.color,
        rotation_deg=args.rotation,
        active_index=args.active,
        done_indices=done,
    )


def main():
    args = parse_args()
    if not args.no_display and not gui_available():
        print("WARNING: this OpenCV build has no GUI support (headless).")
        print("Falling back to no-window mode; use --record to save video to disk.")
        args.no_display = True
    cfg = DetectorConfig(color=args.color)
    detector = EnergyDetector(cfg)
    axis_hint = (args.axis_x, args.axis_y) if args.axis_x is not None and args.axis_y is not None else None

    if args.source == "synthetic":
        scene = make_scene(args)
        result = detector.detect(scene.image, axis_hint=axis_hint)
        annotated = draw_detections(scene.image, result, show_axis=not args.no_axis)
        if args.save:
            out = Path(args.save)
            if not out.is_absolute():
                out = ROOT / out
            out.parent.mkdir(parents=True, exist_ok=True)
            if imwrite_unicode(out, annotated):
                print(f"saved: {out}")
            else:
                print(f"failed to save: {out}")
        if args.no_display:
            return
        cv2.imshow("Energy mechanism - synthetic", annotated)
        print("press q or Esc to quit")
        while True:
            key = cv2.waitKey(30) & 0xFF
            if key in (ord("q"), 27):
                break
        cv2.destroyAllWindows()
        return

    source = args.source
    if source == "camera":
        source = args.index
    elif source in ("image", "video"):
        if not args.path:
            raise SystemExit("--source image/video requires --path")
        source = str(Path(args.path).resolve())

    cap = VideoSource(source, args.width, args.height)
    if not cap.open():
        raise SystemExit(f"cannot open source: {source}")

    if args.record_path:
        final_video = Path(args.record_path)
    else:
        final_video = ROOT / "captures" / f"record_{datetime.now():%Y%m%d_%H%M%S}.mp4"
    final_video.parent.mkdir(parents=True, exist_ok=True)

    writer = None
    temp_video = None
    max_frames = args.frames or (150 if args.no_display else None)
    print(f"source opened: {cap.describe()} | press q/Esc to quit, s to capture")
    if args.record:
        print(f"recording to: {final_video}")
    if max_frames:
        print(f"auto stop after {max_frames} frames")

    fps_avg = 0.0
    frame_idx = 0
    try:
        while True:
            if max_frames and frame_idx >= max_frames:
                print("reached frame limit")
                break
            ok, frame = cap.read()
            if not ok or frame is None:
                print("end of stream")
                break
            started = time.perf_counter()
            result = detector.detect(frame, axis_hint=axis_hint)
            elapsed = time.perf_counter() - started
            fps_avg = 1.0 / elapsed if frame_idx == 0 else 0.8 * fps_avg + 0.2 / elapsed
            frame_idx += 1
            annotated = draw_detections(frame, result, show_axis=not args.no_axis, fps=fps_avg)

            if args.record:
                if writer is None:
                    fd, temp_video = tempfile.mkstemp(suffix=".mp4", prefix="robomini_rec_")
                    os.close(fd)
                    h, w = annotated.shape[:2]
                    writer = cv2.VideoWriter(
                        temp_video, cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (w, h))
                    if not writer.isOpened():
                        raise SystemExit("cannot open video writer")
                writer.write(annotated)

            if not args.no_display:
                cv2.imshow("Energy mechanism detection", annotated)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("s"):
                    out = ROOT / "captures" / f"capture_{int(time.time())}.png"
                    imwrite_unicode(out, annotated)
                    print(f"saved: {out}")
    finally:
        cap.release()
        if writer is not None:
            writer.release()
        if temp_video and os.path.exists(temp_video):
            shutil.move(temp_video, final_video)
            print(f"video saved: {final_video} ({final_video.stat().st_size} bytes)")
        if not args.no_display:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
