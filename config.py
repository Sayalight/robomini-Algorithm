"""题1/题2 视觉模块的全局参数。

灯效规则（规则手册 5.5.4）：
  未选中（未激活）: 上、下、左、右 4 条灯条全部熄灭
  待激活          : 4 条灯条全部点亮，当前唯一有效目标
  已激活          : 仅左、右 2 条灯条点亮（径向两侧），上下熄灭

关键几何：十字灯条中一条沿径向指向机关轴心，因此"左/右"是径向两侧，
"上/下"是切向两侧。判定状态时必须把灯条方向投影到"靶心→轴心"的径向上，
不能按屏幕水平/竖直方向判断。
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class DetectorConfig:
    """灯条检测与状态判定参数。阈值按 960x540 量级图像标定，换分辨率需重调。"""

    color: str = "blue"                 # blue | red，对应本方阵营灯色
    min_saturation: int = 90            # HSV 饱和度下限
    min_value: int = 120                # HSV 明度下限，滤掉熄灭灯条与结构件
    red_hue_max: int = 12               # 红色 H 上界（低段）
    red_hue_min: int = 168              # 红色 H 下界（高段）
    blue_hue_lo: int = 90               # 蓝色 H 下界
    blue_hue_hi: int = 135              # 蓝色 H 上界
    morph_open_ksize: int = 3           # 去小噪点
    morph_close_ksize: int = 5          # 连接灯条断口
    min_component_area: float = 60.0    # 亮条连通域最小面积（滤噪点）
    merge_distance: float = 100.0       # 同一靶的亮条连通域合并距离（像素）
    window_radius: float = 78.0         # 靶位亮像素统计窗口半径
    inner_radius: float = 10.0          # 排除灯条交叉中心的半径
    direction_tolerance_deg: float = 18.0  # 方向判定容差
    min_lit_pixels: int = 12            # 判为"该方向有亮条"的最少像素数
    target_count: int = 5               # 每套机关靶位数
    axis_inlier_ratio: float = 0.5      # 接受圆模型的内点比例
    draw_padding: int = 10              # bbox 外扩像素


STATE_LABELS = {
    "active": "待激活 ACTIVE",
    "done": "已激活 DONE",
    "idle": "未选中 IDLE",
    "unknown": "未知 UNKNOWN",
}

STATE_COLORS = {  # BGR
    "active": (0, 220, 255),
    "done": (80, 200, 80),
    "idle": (150, 150, 150),
    "unknown": (0, 100, 220),
}
