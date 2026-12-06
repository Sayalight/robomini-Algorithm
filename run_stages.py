"""题4 演示入口：在 mock 仿真环境跑通四阶段击打闭环。

用法：
  python run_stages.py                    # 全部四阶段，打印成绩单
  python run_stages.py --stage large      # 只跑大能量机关
  python run_stages.py --no-lead          # 对照：关闭提前量
  python run_stages.py --json result.json # 导出成绩单 JSON

说明：当前使用本地 mock 环境（simenv.MockMechanismEnv）。
真实仿真 SDK 到位后，实现 simenv.MechanismEnv 接口并在 main() 中替换 env 即可，
控制器 controller.ShootingController 无需改动。
"""

import argparse
import json
import sys
from pathlib import Path

from controller import ControllerConfig, ShootingController
from simenv import MockConfig, MockMechanismEnv, STAGES


def parse_args():
    p = argparse.ArgumentParser(description="题4 四阶段击打闭环（mock 仿真）")
    p.add_argument("--stage", choices=STAGES, default=None, help="只跑单个阶段")
    p.add_argument("--no-lead", action="store_true", help="关闭提前量（对照组）")
    p.add_argument("--no-gravity", action="store_true", help="关闭重力补偿")
    p.add_argument("--speed", type=float, default=18.0, help="弹丸初速 m/s【待标定】")
    p.add_argument("--large-a", type=float, default=0.9, help="大机关振幅 a")
    p.add_argument("--large-omega", type=float, default=1.92, help="大机关角频率 ω")
    p.add_argument("--json", type=str, default=None, help="导出成绩单 JSON")
    p.add_argument("--quiet", action="store_true", help="不打印逐发射击日志")
    return p.parse_args()


def main():
    args = parse_args()
    from ballistics import BallisticsConfig
    cc = ControllerConfig(
        verbose=not args.quiet,
        use_lead=not args.no_lead,
        use_gravity=not args.no_gravity,
        ballistics=BallisticsConfig(muzzle_speed_m_s=args.speed),
    )
    mc = MockConfig(large_a=args.large_a, large_omega=args.large_omega)
    env = MockMechanismEnv(mc)
    ctrl = ShootingController(env, cc)

    stages = [args.stage] if args.stage else list(STAGES)
    print("=" * 62)
    print("题4 四阶段击打闭环 | mock 仿真环境")
    print(f"弹丸初速 {args.speed} m/s | 提前量 {'ON' if cc.use_lead else 'OFF'} "
          f"| 重力补偿 {'ON' if cc.use_gravity else 'OFF'}")
    print("=" * 62)
    result = ctrl.run_all(stages)

    if args.json:
        out = Path(args.json)
        if not out.is_absolute():
            out = Path(__file__).resolve().parent / out
        out.parent.mkdir(parents=True, exist_ok=True)
        with open(out, "w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        print(f"[done] 成绩单已导出: {out}")


if __name__ == "__main__":
    main()
