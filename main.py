"""题1 + 题2 演示入口：调用相机/视频/图片，实时识别并标注灯效。

用法：
  # 合成图（无相机/素材时验证算法）
  python main.py --source synthetic --color blue --rotation 30 --active 0 --done 1,2
  # 本机相机实时显示（题2）
  python main.py --source camera --index 0 --color blue
  # 已有图片或视频
  python main.py --source image --path samples/demo.png --color red
  python main.py --source video --path match.mp4 --color blue

按键：q / Esc 退出，s 保存当前标注帧到 captures/
"""

import argparse
import time
from pathlib import Path

import cv2

from camera import VideoSource
from config import DetectorConfig
from detector import EnergyDetector
from draw import draw_detections
from imageio_compat import imwrite_unicode
from synthetic import render_scene

ROOT = Path(__file__).resolve().parent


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
    print(f"source opened: {cap.describe()} | press q/Esc to quit, s to capture")

    fps_avg = 0.0
    frame_idx = 0
    try:
        while True:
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
            cv2.imshow("Energy mechanism detection", annotated)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("s"):
                out_dir = ROOT / "captures"
                out_dir.mkdir(exist_ok=True)
                out = out_dir / f"capture_{int(time.time())}.png"
                imwrite_unicode(out, annotated)
                print(f"saved: {out}")
    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
