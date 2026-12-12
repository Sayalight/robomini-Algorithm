# 机甲杯算法组 · 视觉识别与击打控制（题1 ~ 题4）

仿真平台：[tianze-dev/robomini_sim](https://github.com/tianze-dev/robomini_sim)
（Gazebo Harmonic + ROS2 Jazzy，其 `geometry.py` 的几何约定被本仓库
`sim_geometry.py` 完整移植，已做逐位对齐测试）。

对应中期考核算法题（满分 70）：

| 题目 | 内容 | 分值 | 本仓库实现 |
|---|---|---|---|
| 1 | 识别能量机关"待激活 / 已激活"灯效并在图中标注 | 10 | `detector.py` + `draw.py` |
| 2 | 调用相机并实时显示相机画面 | 10 | `camera.py` + `live.py`（持续运行）/ `main.py`（单次演示） |
| 3 | 解算待激活靶位姿，计算枪管瞄准所需转角 | 10 | `pose.py` + `ballistics.py` |
| 4 | 部署仿真环境，实现各阶段击打（每阶段 10 分） | 40 | `ros_autoaim.py`（**真实仿真** ROS2 节点）+ `controller.py`/`simenv.py`/`run_stages.py`（本地 mock 闭环 40/40） |

要求：代码使用 Git 管理，提交视频、技术文档与仓库地址。

> **题4 已对接真实仿真**：`https://github.com/tianze-dev/robomini_sim`
> （Gazebo Harmonic + ROS2 Jazzy）。`ros_autoaim.py` 直接订阅仿真的话题完成
> 识别→解算→提前量→瞄准→开火闭环；协议映射集中在 `ros_protocol.py`，
> `sim_geometry.py` 与仿真几何逐位对齐（离线测试已验证）。详见"真实仿真部署"。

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
| 9 | 题3单元测试 | 几何/像素反解/PnP/弹道/提前量/大机关拟合 全 PASS |
| A | 题4四阶段击打（mock 仿真） | 四阶段 5/5 命中，总分 40/40 PASS |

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

## 题3：位姿解算与枪管转角

```bash
python tests/test_pose_ballistics.py    # 几何/像素反解/PnP/弹道/提前量/大机关拟合 全通过
```

**坐标系**（全文统一）：原点=机关轴心，Xw 水平向右，Yw 竖直向上，
Zw 沿场地纵向由机关指向本方云台。靶心轨迹 `(R cosθ, R sinθ, 0)`，R=350 mm；
枪口在 `(枪口右偏, 枪口高−轴心高, 1950+枪口前伸)`。枪管零位=指向机关轴心，
输出 `yaw=atan2(Δx,−Δz)`、`pitch=atan2(Δy, 水平距离)`。

**主路径（无需内参）**：从检测到的靶心像素和轴心像素直接求机关转角
`θ=atan2(−(py−ay), px−ax)`（图像 y 向下故取负），再由几何算 yaw/pitch。
角度量不受相机距离/焦距缩放影响，鲁棒性好——这是题3的实际方案。

**增强路径（可选 PnP）**：`PoseSolver.solve_with_pnp()` 用靶面四角点 3D-2D 对应
解靶心位置，需相机内参 + 靶面有效靶区尺寸 + 相机-枪口外参。
`intrinsics_from_fov(960,540,60)` 可在无标定板时由视场角近似推算内参。

**已验证**：4 方向像素→角度零误差、缩放不变性、PnP 距离反解 800/800 mm、
大机关 a/ω 拟合误差 <0.001、弹道提前量与解析积分逐位一致。

## 题4：四阶段击打闭环

```bash
python run_stages.py                      # 四阶段全流程，打印成绩单
python run_stages.py --stage large        # 只跑大能量机关
python run_stages.py --no-lead            # 对照组：关闭提前量
python run_stages.py --json result.json   # 导出成绩单
python tests/test_controller.py           # 集成测试
```

闭环链路：**观察 → 题1识别待激活靶 → 题3解算 → 弹道/提前量 → 瞄准 → 发射 → 状态更新**，
全自动运行，只在阶段切换点允许外部指令（符合自主模式规则）。

四阶段推进链（规则手册 5.5.1）：
固定靶 → 随机固定靶 → 小能量机关 / 大能量机关，每阶段依次命中 5 个不同靶。
随机固定靶、小/大机关 3 秒未命中自动换靶。

**提前量**：固定靶不提前；小机关 `θ += (π/3)·t_fly`；大机关用解析积分
`θ(t+Δt)=θ(t) − (a/ω)[cos ω(t+Δt) − cos ωt] + b·Δt`，其中 a、ω 由连续观测
角度序列在线拟合（网格搜索 + 线性最小二乘，a∈[0.780,1.045]、ω∈[1.884,2.000]）。
弹丸飞行时间 `t_fly = 射程/v0`，pitch 自动补偿重力下坠。

**本地 mock 实测**（弹丸初速 18 m/s）：

| 阶段 | 命中 | 发射 | 用时 | 得分 |
|---|---|---|---|---|
| 固定靶 | 5/5 | 5 | 0.9 s | 10 |
| 随机固定靶 | 5/5 | 5 | 0.9 s | 10 |
| 小能量机关 | 5/5 | 5 | 0.9 s | 10 |
| 大能量机关 | 5/5 | 5 | 1.0 s | 10 |
| **合计** | | | | **40/40** |

### 本地 mock 与真实仿真的分工

`simenv.MechanismEnv` 是本地 mock 控制器唯一依赖的接口（`reset/observe/fire/advance`）。
真实仿真不走这条同步循环——它是异步实时的，所以单独用 `ros_autoaim.py` 做 ROS2 节点，
但**复用同一套识别/解算/提前量算法**：

| | 本地 mock | 真实仿真 |
|---|---|---|
| 入口 | `run_stages.py` / `ShootingController` | `ros_autoaim.py` |
| 环境 | `MockMechanismEnv`（渲染合成图） | Gazebo + `robomini_sim` |
| 时间 | 同步 `advance(dt)` | 异步话题 + `use_sim_time` |
| 识别 | `detector.py` | 同一个 `detector.py`（真相机画面） |
| 解算/提前量 | `pose.py` + `ballistics.py` | `sim_geometry.py` + `ros_protocol.py` |
| 用途 | 算法回归、离线 40/40 验证 | 题4 实际部署得分 |

## 真实仿真部署（题4）

仓库：`https://github.com/tianze-dev/robomini_sim`，按它 README 构建
（`scripts/build.sh`，Ubuntu 24.04 + ROS2 Jazzy + Gazebo Harmonic）。

**1. 启动仿真**（终端 A）：

```bash
source /opt/ros/jazzy/setup.bash
source <robomini_sim>/ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py side:=blue control_mode:=auto
# 有显示器可加 gui:=true；无头服务器默认 false
```

**2. 启动自瞄节点**（终端 B）：

```bash
source /opt/ros/jazzy/setup.bash
source <robomini_sim>/ros2_ws/install/setup.bash
export PYTHONPATH="<本 vision 目录>:$PYTHONPATH"
python3 ros_autoaim.py --side blue
```

常用参数：`--use-state-angle`（跳过视觉反解直接用真值，先验证闭环）、
`--no-fire`（只瞄准不发射，调参用）、`--no-lead`（关闭提前量做对照）、
`--aim-tol-deg 1.0`、`--fire-cooldown 0.45`。ROS2 参数也可覆盖：
`--ros-args -p side:=red -p use_vision:=false`。

**话题映射**（`ros_autoaim.py` 内部完成）：

| 订阅 | 用途 | 发布 | 用途 |
|---|---|---|---|
| `/camera/image_raw` | 题1识别画面 | `/vision_to_gimbal` | `mode=1` 瞄准 / `mode=2` 开火 |
| `/camera/camera_info` | 内参（精确视觉反解） | | |
| `/gimbal_to_vision` | 实测云台角、`bullet_speed`、发弹数 | | |
| `/rune/state` | 靶态/机关角/阶段/得分 | | |
| `/launcher/<side>/state` | 枪口世界坐标 | | |

**关键换算（都在 `ros_protocol.py`，已离线验证）**：

- 下发角度单位 **rad**；yaw=0 蓝方指向 +Y / 红方 -Y，逆时针为正，pitch 抬头为正。
  `sim_geometry.py` 与仿真 `geometry.py` 同约定，算出的 yaw/pitch 直接下发。
- `/rune/state` 的 `target_angles[i] = theta0_i − hub_angle`：机关转过 `dHub`，
  靶极角变化 **−dHub**，提前量按此符号预测。
- 相机与枪管同轴；yaw≠0 时用内参 + 实测云台角把像素反投影成世界射线，
  与靶平面 `y=axis_y` 求交得到靶极角（`pixel_ray_target_angle_rad`），
  任意云台姿态都成立；内参缺失才退化为图像中心差近似。
- 弹速优先取 `/gimbal_to_vision.bullet_speed`（仿真默认 12 m/s），
  枪口坐标优先取 `/launcher/<side>/state.muzzle`，不再依赖占位标定值。

离线验证（无需 ROS2）：

```bash
python tests/test_sim_bridge.py     # 与仿真 geometry 逐位对齐 + 视觉反解往返 + 提前量
```

包含：双阵营几何对齐、像素镜像符号、固定靶解算、小机关提前量符号、
大机关 a/ω 拟合还原、任意 yaw/pitch 下像素→极角往返、无目标返回 None。

### 实机验证记录（2026-12-12，Ubuntu 24.04 + Gazebo Harmonic 8.16）

在虚拟机（4 vCPU / 8 GB，无 GPU）里从零搭起官方仿真并跑通闭环：

1. `apt install ros-jazzy-ros-gz`（只有 ros_gz 桥接，不含 Gazebo 本体）；
2. 加 OSRF 源后 `apt install gz-harmonic`（得到 `gz sim` 8.16）；
3. `scripts/build.sh` 构建插件 + `ros2_ws`；
4. `ros2 launch robomini_sim sim.launch.py`（无头）+ `python3 ros_autoaim.py`。

**实测结果**（`--use-state-angle`，`fixed → random_fixed → small → big`）：

| 阶段推进 | 累计得分 |
|---|---|
| fixed → random_fixed | 150 |
| random_fixed → small | 350 |
| small → big | 600 |
| big → small（round=3） | 900 |

四阶段全部自主清靶，之后继续进入 round 3/4 循环累计到 1150 分，
大机关阶段实时拟合出 `dHub≈+17°` 的提前量。

**在真实 ROS2 上才暴露、已修复的两个 bug**（commit `f564434`）：

- `declare_parameter("use_sim_time", True)` 与 rclpy 自动声明冲突，
  抛 `ParameterAlreadyDeclaredException` 直接启动失败；改为幂等声明。
- 开火后乐观地把 `_last_fire_count` 置为 `bullet_count+1`，一旦仿真侧
  计数没跟上（发射被拒 / 球池耗尽），`count_stable` 永远为假，
  节点**永久锁死不再开火**；改为首帧对齐 + 3 倍冷却超时解锁。

**已知环境限制**：无 GPU 的软件渲染（Mesa llvmpipe）下，插件通过
`components::VisualCmd` 更新的灯条材质没有进入相机图像——5 个靶面在
`/camera/image_raw` 里全是熄灭状态，识别不到 `pending` 靶，
`ros_autoaim.py` 会回退到 `/rune/state` 真值（日志 `src=state`）。
这不是算法问题：`/rune/state` 的灯效状态与插件日志
（`lights applied: off off off pending off`）都正确。
要用视觉模式跑真仿真，需要 GPU 渲染或带桌面的 GUI 环境；
另外 VirtualBox 里必须先 `sudo modprobe -r vmwgfx` 让 `/dev/dri` 消失，
EGL 才会回落到 llvmpipe，否则相机输出全黑。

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

## 上机前必须标定的参数

离线骨架 `pose.py` / `ballistics.py` 里保留占位值供无仿真环境时回归；
**接真实仿真时这些值由话题实时给出，不需要手工标定**（标"仿真已解决"的项）：

| 参数 | 离线占位值 | 仿真对接后 | 真机获取方式 |
|---|---|---|---|
| 枪口世界坐标 | `muzzle_height=460` / `axis_height=700` | **仿真已解决**：`/launcher/<side>/state.muzzle` | 制作图 + 装车实测 |
| 弹丸初速 v0 | 18 m/s | **仿真已解决**：`/gimbal_to_vision.bullet_speed`（默认 12） | 测速仪或高速摄像；**最关键** |
| 相机内参 | FOV 60° 近似 | **仿真已解决**：`/camera/camera_info` | 棋盘格标定 `cv2.calibrateCamera` |
| 靶面尺寸 | ±30 mm | 仿真为 195 mm 方形板 | 制作图 |
| 相机-枪口外参 | 0 | 仿真中相机与枪管同轴，外参为单位阵 | 联合标定 |
| 机关几何（350 mm / 72° / 1950 mm / π/3） | 已写死 | 与 `sim_geometry.py` 一致 | 规则确定值 |

规则已确定、无需标定的值：靶心轨迹半径 350 mm、5 靶 72°、云台到靶面 1950 mm、
小机关 ω=π/3、大机关 b=2.090−a（a∈[0.780,1.045]、ω∈[1.884,2.000]）。

## 待补齐

- `ros_autoaim.py` 的视觉识别阈值仍是按合成图标定的，拿到仿真相机实拍帧后按
  `config.py` 调整 `min_value` / `merge_distance` / `direction_tolerance_deg`；
  临时可先用 `--use-state-angle` 走真值角度打通闭环。
- 真机部署时把 `/camera/camera_info` 换成实拍标定内参，枪口坐标从制作图/实测填入。
- 提交视频：题1/2 用 `run_test.bat` 选项 8；题3/4 用仿真 Gazebo 画面录屏 +
  `ros_autoaim.py` 终端日志（阶段推进 / 瞄准角 / 得分），或 `run_stages.py` 成绩单 JSON。
