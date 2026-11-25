"""用合成场景验证灯效检测：靶位状态、数量与机关轴心。

运行：
    python tests/test_detector.py
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from config import DetectorConfig
from detector import EnergyDetector
from synthetic import render_scene


def match_state(scene, result):
    """把每个真值靶匹配到最近的检测框，返回 (hit_count, correct_count, misses)。"""
    correct, misses = 0, []
    for truth in scene.targets:
        tx, ty = truth.center
        candidates = sorted(
            result.detections,
            key=lambda d: math.hypot(d.center[0] - tx, d.center[1] - ty),
        )
        if not candidates:
            misses.append((truth.index, truth.state, "no detection"))
            continue
        best = candidates[0]
        dist = math.hypot(best.center[0] - tx, best.center[1] - ty)
        if dist > max(35.0, 0.25 * scene.radius_px):
            misses.append((truth.index, truth.state, f"nearest {dist:.1f}px"))
        elif best.state == truth.state:
            correct += 1
        else:
            misses.append((truth.index, truth.state, f"got {best.state}"))
    return len(scene.targets), correct, misses


def main():
    cases = []
    for color in ("blue", "red"):
        for rotation in (0.0, 17.0, 36.0, 54.0, 71.0, 143.0):
            for active, done in ((0, (1, 2)), (3, (0, 4))):
                for brightness, noise in ((1.0, 4.0), (0.8, 6.0)):
                    cases.append(dict(
                        color=color,
                        rotation_deg=rotation,
                        active_index=active,
                        done_indices=done,
                        brightness=brightness,
                        noise_sigma=noise,
                    ))

    total_targets, total_correct, axis_errors = 0, 0, []
    failures = []
    for case in cases:
        scene = render_scene(**case)
        detector = EnergyDetector(DetectorConfig(color=case["color"]))
        result = detector.detect(scene.image)
        n, correct, misses = match_state(scene, result)
        total_targets += n
        total_correct += correct
        err = math.hypot(result.axis[0] - scene.center[0], result.axis[1] - scene.center[1])
        axis_errors.append(err)
        if misses or err > 25:
            failures.append((case, misses, round(err, 1),
                             [(d.state, sum(d.lit_directions)) for d in result.detections]))

    print(f"scenes: {len(cases)}")
    print(f"state accuracy: {total_correct}/{total_targets} = {total_correct / total_targets:.1%}")
    print(f"axis error: mean {sum(axis_errors) / len(axis_errors):.1f}px, "
          f"max {max(axis_errors):.1f}px")
    print(f"failed scenes: {len(failures)}")
    for case, misses, err, detections in failures[:6]:
        print(f"  {case['color']} rot={case['rotation_deg']} active={case['active_index']} "
              f"bright={case['brightness']} axis_err={err}px misses={misses} dets={detections}")

    ok = total_correct / total_targets >= 0.9 and sum(axis_errors) / len(axis_errors) <= 20
    print("RESULT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
