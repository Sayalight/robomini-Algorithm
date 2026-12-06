# 机甲杯算法组 · 视觉识别模块（题1 + 题2）

对应中期考核算法题：

| 题目 | 内容 | 分值 | 本仓库实现 |
|---|---|---|---|
| 1 | 识别能量机关"待激活 / 已激活"灯效并在图中标注 | 10 | `detector.py` + `draw.py` |
| 2 | 调用相机并实时显示相机画面 | 10 | `camera.py` + `live.py`（持续运行）/ `main.py`（单次演示） |

要求：代码使用 Git 管理，提交视频、技术文档与仓库地址。

## 快速开始

```bash
pip install -r requirements.txt

# 注意：必须是带 GUI 的 opencv-python，不要装 opencv-python-headless。
# headless 版没有窗口支持，imshow 会报 "function is not implemented" 并崩溃。
# 检查方法：python -c "import cv2; print([l for l in cv2.getBuildInformation().splitlines() if 'GUI:' in l])"
# 正确输出应含 WIN32UI；若为 NONE，执行：
# pip install --force-reinstall opencv-python==4.10.0.84

# 无相机/素材时：生成合成机关图并验证识别效果
python main.py --source synthetic --color blue --rotation 30 --save samples/demo.png
python main.py --source synthetic --color red --rotation 55 --active 3 --done 0,4

# 题2：调用本机相机实时显示 + 题1实时标注（持续运行，推荐）
python live.py --index 0 --color blue
python live.py --index 0 --color blue --record --log   # 持续检测 + 录像 + 状态日志

# 单次演示入口（合成图/图片/视频/相机都能跑）
python main.py --source camera --index 0 --color blue

# 图片 / 视频
python main.py --source image --path samples/demo.png --color blue
python main.py --source video --path match.mp4 --color red

# 自测（48 组合成场景：双阵营 × 6 旋转角 × 2 激活组合 × 2 曝光）
python tests/test_detector.py
```

按键：`q` / `Esc` 退出，`s` 保存当前标注帧到 `captures/`。

## 怎么测这两个题

**最简单：双击 `run_test.bat`**，菜单对应如下：

| 选项 | 测什么 | 预期结果 |
|---|---|---|
| 1 | 题1算法自测，48 组合成场景 | `state accuracy: 240/240`、`RESULT: PASS` |
| 2 / 3 | 生成蓝方 / 红方标注样图并自动打开 | 待激活靶黄框、已激活靶绿框、未选中靶灰框 |
| 4 | 题2正式演示：相机实时画面 + 识别标注 | 窗口实时显示 FPS，按 `q` 退出、`s` 截图 |
| 5 | 相机链路自测（不弹窗，读 10 帧） | 逐帧打印耗时，保存 `samples/camera_capture.png` |
| 6 | 相机实时 + **持续录像**（单次演示入口） | 实时窗口 + 录像，按 `q` 结束，视频存到 `captures/record_*.mp4` |
| 7 | **持续检测**（稳定版，推荐） | 无限运行到 `q`/`Ctrl+C`，摄像头掉线自动重连，单帧异常不影响整体 |
| 8 | **持续检测 + 录像 + 状态日志** | 选项 7 全部功能，另存 `captures/live_*.mp4` 与 `captures/states_*.csv` |

命令行等价写法：

```bash
python tests/test_detector.py                 # 选项 1
python tests/test_camera_smoke.py             # 选项 5
python main.py --source camera --index 0 --color blue   # 选项 4
python main.py --source camera --index 0 --color blue --record   # 选项 6：持续录像
python main.py --source camera --color blue --record --no-display --frames 120 --fps 20

python live.py --index 0 --color blue                       # 选项 7：持续检测，q/Ctrl+C 退出
python live.py --index 0 --color blue --record --log        # 选项 8：持续检测 + 录像 + CSV
python live.py --index 0 --no-display --max-seconds 60 --record  # 无人值守跑 60 秒
python live.py --index 0 --no-display --frames 300          # 跑 300 帧自动停
```

**输出文件位置**：

| 内容 | 路径 |
|---|---|
| 持续录像（选项 6 / `--record`） | `captures/record_YYYYMMDD_HHMMSS.mp4` |
| 持续录像（选项 7/8 / `live.py --record`） | `captures/live_YYYYMMDD_HHMMSS.mp4` |
| 状态日志（`live.py --log`） | `captures/states_YYYYMMDD_HHMMSS.csv`（逐帧轴心/半径/目标靶/耗时） |
| 单帧截图（实时窗口按 `s`） | `captures/capture_<时间戳>.png` |
| 相机链路自测截图（选项 5） | `samples/camera_capture.png` |

录像先写到系统临时目录（绕开 Windows 中文路径问题），按 `q` / `Esc` 或
达到 `--frames` 帧数后正常退出才会移动到 `captures/`；强杀进程不会留下半成品。
自定义输出位置用 `--record-path`。实测 12 帧 / 10 fps 的录像可被 OpenCV 正常回放。

本机已实测：摄像头 index 0 可用（640×480），独立窗口实时检测正常，
相机→检测→标注链路平均 7.3 ms/帧。若 OpenCV 是 headless 构建，
`main.py` 会打印警告并自动转为无窗口模式（此时必须加 `--record` 才能保存结果）。
**注意**：相机没有对着能量机关时（如拍到桌面、衣物），
出现 `UNKNOWN` 或 `IDLE` 框是正常现象；识别正确性由合成场景自测保证，
拿到真实的机关图像后再按实拍调整 `config.py` 阈值。

正式提交视频建议用选项 **8**：`live.py` 一边持续识别一边自动录像，
窗口里对着真实机关（或仿真画面）显示实时标注，识别到待激活靶时终端会即时提示；
按 `q` 结束即得到 `captures/live_*.mp4`，同一段视频覆盖题 1 和题 2，
另外还有 CSV 日志可作为技术文档里的数据支撑。

### live.py 的稳定性设计（为什么它适合长时间跑）

| 机制 | 行为 |
|---|---|
| 无限循环 | 不设 `--frames` / `--max-seconds` 时一直运行，直到 `q` / `Esc` / `Ctrl+C` |
| 断连重连 | 连续 10 次读帧失败自动释放并重新打开相机，间隔 0.5→1→2→…→8 秒退避，重连计数显示在画面与退出摘要 |
| 异常隔离 | 单帧检测抛异常只记数、不退出；连续异常最多打印 3 次避免刷屏 |
| 录像安全 | 写系统临时目录，正常退出才移入 `captures/`；强杀进程不留下半成品 |
| 分辨率变化 | 重连后画面尺寸变了会自动重建录像 writer |
| 无人值守 | `--no-display` 弹不出窗口时照常运行；`--max-seconds` / `--frames` 可定时自动停 |
| 运行反馈 | 每 10 秒打印帧数/FPS/重连次数/异常数，识别到 ACTIVE 靶即时提示靶编号 |
| 信号退出 | `Ctrl+C`（SIGINT）与 SIGTERM 都会置停止标志，走完整清理流程 |

实测：`--frames 30` 带录像+日志，30 帧录像 183 KB 可回放，CSV 31 行完整；
相机索引 99（不存在）跑 3 秒持续重试后正常退出，无异常；算法回归仍 240/240。

## 识别原理

规则手册 5.5.4 定义三种灯效：

- **未选中**：上下左右 4 条灯条全灭；
- **待激活**：4 条灯条全亮，是当前唯一有效目标；
- **已激活**：仅左右 2 条亮，上下灭。

关键点：十字灯条中一条沿径向指向机关轴心，所以"左 / 右"是**径向两侧**，
不是屏幕水平方向。机关旋转或靶位不同，亮条在画面里的朝向都会变。
本实现因此以"靶心 → 机关轴心"为径向基准判定灯条方向，而不是按屏幕坐标轴判断。

流水线：

1. HSV 按阵营灯色分割亮灯条，开/闭运算去噪；
2. 取亮条连通域并按距离合并成靶：待激活的十字是一个连通域，已激活的两条
   径向灯条中间有间隔会被拆成两块，合并后取面积加权中心即靶心；
3. 对靶心 RANSAC 圆拟合得到机关轴心与半径（轴心可外部标定传入）；
4. 用检测到的靶心角度反推 5 靶 72° 等角分布的起始相位；
5. 在每个理论靶位的小窗口内，统计亮像素相对"轴心→靶心"径向的四个方向：
   径向两侧和切向两侧。4 向全亮 → 待激活；仅径向 2 向亮 → 已激活；
   无亮 → 未选中；输出全部 bbox 与置信度。

**为什么不筛细长轮廓**：待激活靶的十字灯条在图像里连成近似正方形的连通域，
按长宽比筛选会把它漏掉。直接在靶位上做极坐标方向统计不受连通形状影响，
也天然对机关旋转不敏感。

## 参数与标定

- `config.py` 集中管理颜色阈值、灯条长宽比、方向容差、圆拟合参数。
- 默认阈值按 960×540 量级图像标定；换相机/分辨率后需重跑 `tests/test_detector.py`
  并根据实拍图调整 `min_value`、`merge_distance`、`window_radius`、
  `direction_tolerance_deg`。
- Windows 中文路径下的图像读写走 `imageio_compat.py`（`cv2.imread/imwrite`
  对非 ASCII 路径会静默失败）。
- 若已知机关轴心，可用 `--axis-x` / `--axis-y` 传入标定值，灯条不足时更稳定。
- `synthetic.py` 按规则建模（5 靶 × 72°、靶心轨迹半径 350 mm、径向灯条、
  红蓝阵营、旋转角、亮度与噪声），拿到真实素材前用来回归测试算法。

## 待补齐

- 题 3：靶位姿解算与枪管转角（需相机内参、靶面真实尺寸、相机-枪管安装标定）。
- 题 4：仿真环境接口、旋转机关提前量预测。
- 实拍素材到位后替换合成测试集，补灯效识别演示视频与技术文档。
