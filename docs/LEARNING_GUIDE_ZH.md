# FR5 三维分拣项目学习手册

想直接看最新版本，请跳到[第 20 节的工作台](#20-启动分拣工作台)。想重做训练，先读第 13 节，再读第 19 节。第 16 至 21 节分别对应本轮六项优化。

本轮开发分支为 `feature/fr5-adaptive-sorting`。前文保留各功能最初开发时的分支名，在本分支可以运行所有示例。

## 1. 先知道交付了什么

本仓库基于 [XiaoMa-77/conveyor-vision-sorter](https://github.com/XiaoMa-77/conveyor-vision-sorter) 扩展。
原项目提供二维水果分拣、检测/跟踪、预测与双向传送带状态机。本次新增 FR5 V6 三维模型、教学夹爪、逆运动学、实际关节伺服、静态和动态抓放、落箱确认、异常恢复、报告及媒体导出。

当前完成的是**离线三维分拣闭环**。默认没有连接真实相机、GPIO 或机械臂，没有调用 YOLO。原来的 `python main.py` 继续用于二维演示；新的三维入口是 `python -m sorting.fr5_sorting`。

| 模块 | 当前采用的模型 | 不能据此证明的能力 |
|---|---|---|
| FR5 | 官方标准 FR5 V6 URDF/STL，关节物理伺服 | 具体实物已标定、真实电机控制性能 |
| 相机 | 默认使用合成观测，可切换到 RGB、YOLO 或 ROS 2 联合仿真 | 真实相机识别精度 |
| 传送带 | 按指定速度搬运物体的无滑移运动学模型 | 皮带惯性、摩擦、滚动与打滑 |
| 夹爪 | 自建平行夹爪，支持辅助约束与双指接触两种模式 | 靠摩擦力稳定夹住真实水果 |
| 放置 | 解除约束后通过重力/接触落箱，位置与速度满足条件才计数 | 所有箱位、所有形状都可可靠放置 |

MuJoCo 负责关节和释放后物体的物理计算。控制器负责“接近哪个点、何时闭爪、何时释放”。不要把“有物理引擎”等同于每个环节都是真实物理。

## 2. 在当前电脑上启动

在 VS Code 打开仓库文件夹，并新建终端：

```bash
cd ~/project_6/conveyor-vision-sorter
source .venv/bin/activate
python -m sorting.fr5_sorting --software-rendering
```

程序自动开始。先点击三维窗口，再使用按键：

| 按键 | 行为 |
|---|---|
| `P` | 暂停/继续整个仿真时钟 |
| `V` | 手动请求传送带换向，仍遵守关闭互锁 |
| `E` | 急停保持，冻结离线场景，不能靠 `P` 恢复 |
| `R` | 重建当前种子对应的初始场景，清空统计并重新开始 |
| 鼠标左键拖动、滚轮 | 改变视角、缩放 |
| 关闭窗口 | 退出，并保存 JSON 报告 |

阶段与统计显示在启动程序的终端中，英文阶段名的含义见第 5 节；导出视频附有中文状态栏。完成后窗口保留结果，可按 `R` 再次运行。报告默认在 `.runtime/fr5/sorting_report.json`。

`--software-rendering` 对当前进程启用 Mesa 软件渲染，适配本机 NVIDIA/Wayland 环境，不会修改系统驱动。在 OpenGL 正常的其他电脑上可以不加。

## 3. 在另一台 Linux 电脑上重建

```bash
git clone https://github.com/fengrirui0512-cpu/conveyor-vision-sorter.git
cd conveyor-vision-sorter
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e ".[animation]"
python -m pip install -r requirements-mujoco.txt
python scripts/prepare_fr5.py
python -m sorting.fr5_sorting --software-rendering
```

三维分拣已合并到 `main`。接触夹持实验的开发分支和命令见 [夹持实验记录](FR5_CONTACT_GRASP.md)。

需要 Python 3.10+。模型下载需要访问 GitHub 的原始文件服务。MuJoCo 从官方 Python 包安装，不需要单独安装 ROS2。若系统 Python 不含 `venv` 或 Tkinter，按操作系统和 Python 来源安装对应组件；纯三维无窗口验收不依赖 Tkinter。

不要把 `.venv` 上传 GitHub：它是本机环境，其他电脑应按依赖文件重新安装。

### 解释器是什么

`.venv/bin/python` 是这个项目的 Python 解释器。`source .venv/bin/activate` 让当前终端优先使用它。VS Code 的“Python: 选择解释器”则让编辑器、调试器和代码检查也使用它。两处设置相关，但彼此独立。

检查当前环境：

```bash
python -c "import sys; print(sys.executable)"
python -c "import mujoco; print(mujoco.__version__)"
```

## 4. 建议先试的五个实验

每条命令都在仓库根目录、已激活的环境中执行。

### 实验 A：只观察关节

```bash
python -m sorting.fr5_sim --demo --software-rendering
```

按 `1`～`6` 选关节，按 `=`/`-` 改变目标角，`R` 回初始姿态，`D` 自动演示，`P` 暂停。理解“关节角”控制以后，再看笛卡尔坐标。

### 实验 B：抓静止水果

```bash
python -m sorting.fr5_sorting --static --count 2 --software-rendering
```

验收：苹果和橙子分别入箱，机械臂复位。此时传送带不动，可以专注看抓放顺序。

### 实验 C：抓运动水果

```bash
python -m sorting.fr5_sorting --seed 7 --count 5 --speed 0.025 --software-rendering
```

`speed` 的单位为米/秒：0.025 m/s 等于 25 mm/s。`seed` 控制布局和噪声；同样参数应得到可重复结果。当前支持 2～6 个物体、`0 < speed <= 0.06`，该参数范围不代表所有连续参数组合都已经穷举验收。

### 实验 D：不打开窗口自动验收

```bash
python -m sorting.fr5_sorting --headless --seconds 120 --report .runtime/fr5/my-report.json
python scripts/validate_fr5.py
```

第一条运行一个场景，提前完成就结束。120 秒指仿真时间，不是必须等待 120 秒。未完成或异常时程序返回非零退出码，便于自动化发现问题。

### 实验 E：导出演示视频

```bash
python scripts/export_fr5_demo.py --software-rendering
```

输出目录 `.runtime/fr5/demo/` 中有 MP4、开始/抓取/放置/结束截图和报告。视频为 960×720、20 FPS，结尾保留 3 秒。

## 5. 一次抓取怎样发生

```mermaid
flowchart LR
    A[合成观测或相机检测] --> B[关联目标并估计速度]
    B --> C[安全高度跟随]
    C --> D[检查换向时间窗口]
    D --> E[下降并闭爪]
    E --> F[确认距离和夹爪位置]
    F --> G[接触夹持或辅助约束并抬升]
    G --> H[搬运到分类箱]
    H --> I[张爪释放]
    I --> J[确认实际落箱]
    J --> K[撤离和复位或衔接下一目标]
```

| 代码阶段 | 含义 | 进入下一阶段的主要条件 |
|---|---|---|
| `idle` | 等待合格目标 | 预测类别为苹果或橙子，观测足够新且连续命中 |
| `approach` | 高处跟随 | 末端对齐，运动状态稳定，换向窗口足够 |
| `descend` | 下降 | 实际 TCP 接近目标，且运动版本未失效 |
| `close` | 闭爪确认 | 实际夹爪位置满足条件，水果距离 TCP ≤12 mm |
| `lift` | 抬升并向内收 | 避免远端垂直抬升超出可达范围 |
| `transfer` / `lower` | 搬运并下降到箱口 | 实际 TCP 到达阶段目标附近 |
| `release` | 张爪释放 | 夹爪已张开，辅助模式下解除约束 |
| `retreat` / `return` | 抬升撤离、复位 | 回到待机位置 |
| `handoff` | 连续模式空手移动到候选位置上方 | 到达后重新选择目标和计算拦截点 |
| `recover` | 抓取取消后的恢复 | 先安全抬升，再回待机位置重新选择 |

任务被选中不代表一定抓取。若下降/闭爪过程中传送带换向，原预测失效，应取消；已经夹住并抬起的水果继续搬运。

## 6. 三个最关键的技术概念

### 坐标、单位和 TCP

三维场景以 FR5 基座为参考，使用米、弧度和仿真秒。旧跟踪器使用毫米，因此新入口在合成观测处乘 1000，机械臂命令处除 1000。

TCP 是夹爪工具的工作参考点，本项目位于夹爪两指之间。腕部参考原点与 TCP 不相同；本次先根据模型给教学夹爪加固定偏移，没有做真实工具标定。

### 逆运动学与实际执行

正运动学：给六个关节角，计算 TCP 在哪里。逆运动学：给 TCP 目标位置，寻找六个关节角。

`fr5_ik.py` 使用雅可比和阻尼最小二乘：

```text
Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
```

其中 `e` 包含位置和姿态误差，`J` 描述关节变化怎样影响末端。阻尼减轻奇异位置附近数值不稳定。计算使用独立的临时数据，不会为了求解而把正在运行的机械臂瞬移。

求得的关节角被送给位置伺服，目标变化率限制为 1 rad/s；MuJoCo 再计算真实模拟关节如何运动。代码判断阶段完成时检查实际 TCP，不能只看命令已发出。

### 时间戳与 epoch

检测约每 40 ms 产生一次，再延迟 40 ms 交给跟踪器；预测使用采集时间戳，不能把旧图像当作当前状态。

传送带启动、停止或换向会改变 `epoch`，相当于运动条件的版本号。抓取计划记录它；执行前发现版本不同，就说明原预测已经过期。

## 7. 从哪里读代码

| 推荐顺序 | 文件 | 重点 |
|---|---|---|
| 1 | `sorting/fr5_scene.py` | 物体、箱位、夹爪结构，理解场景尺度 |
| 2 | `sorting/fr5_sorting.py` | `step`、`_control`、`_attach`、`_check_bins` |
| 3 | `sorting/tracking.py` | `Detection`、`Track.predict`、关联与速度估计 |
| 4 | `sorting/belt.py` | 双向状态机、互锁、故障保持 |
| 5 | `sorting/fr5_ik.py` | 雅可比、位置/姿态误差与关节限位 |
| 6 | `scripts/prepare_fr5.py` | 官方模型来源、固定版本与转换 |
| 7 | `tests/test_fr5_sorting.py` | 正常流程与失败情形怎样验收 |
| 8 | `scripts/validate_fr5.py` | 参数矩阵和机器可读报告 |

完整历史和实际遇到的问题见 [操作与开发记录](FR5_WORKLOG.md)。

## 8. Git 和 GitHub：这次操作对应什么

| 概念 | 含义 | 对本项目的作用 |
|---|---|---|
| Fork | GitHub 上复制并保留来源关系 | 你的仓库基于朋友的项目 |
| clone | 下载仓库与历史到本机 | 在电脑上修改和运行 |
| branch | 独立开发路线 | 本轮使用 `feature/fr5-adaptive-sorting` |
| add | 选择哪些改动进入下一次存档 | 只选择本次功能文件 |
| commit | 在本机保存一个版本 | 便于回看、比较和恢复 |
| push | 将已有提交上传 GitHub | 备份并让朋友看到 |
| PR | 提议合并分支，并展示差异与测试 | 双方共同检查成果 |

提交署名与邮箱是版本记录的作者信息，不是登录密码。当前仓库使用你的 GitHub 署名与隐私邮箱，仅对本仓库生效。

常用的只读检查：

```bash
git status
git diff
git log --oneline -8
git remote -v
```

做完一个小功能后的正常流程（将文件名替换为本次实际修改）：

```bash
git add sorting/fr5_sorting.py
git diff --cached
git commit -m "说明本次修改"
git push -u origin feature/fr5-adaptive-sorting
```

不要直接使用 `git add .` 收入不明修改，也不要随意执行 `git reset --hard`。本轮 PR 在你的 Fork 内，目标为上一阶段的 `feature/fr5-moveit`。两个分支的差异就是这轮工作。按依赖先后检查各个 PR，需要时再合并。

## 9. 两个人怎样继续合作

你主要维护机械臂、三维世界、IK 与执行反馈；朋友主要维护检测、跟踪、传送带与目标调度。两人共同维护接口和验收。

后续接真实视觉时，朋友提供“类别、位置、置信度、采集时间”，转换成现有 `Detection`。先统一基座坐标、毫米/米转换、相机外参和仿真/真实时钟；不要直接把像素坐标送进机械臂。

建议各开功能分支，小功能完成后提交 PR，让另一人看差异和测试；保持 `main` 可运行。不要两个人同时重写同一个大文件。若要把视觉线程与仿真进程分开，再增加消息适配层。

原来二维渲染生成的水果权重只证明在对应二维图像域的效果，不能假定在 MuJoCo 三维画面上仍准确。接 YOLO 时需要三维截图数据、独立验证集及识别失败测试。

## 10. 两周回顾学习计划

每天约 45～90 分钟，以能亲自复现为标准。

| 天数 | 内容 | 你应独立完成的练习 |
|---|---|---|
| 1 | 环境、解释器、目录 | 关闭终端后重新激活并启动三维演示 |
| 2 | Git 基础 | 找到字体修复提交，解释 commit 与 push 的差别 |
| 3 | FR5 关节 | 单独运动六个关节，说出限位的作用 |
| 4 | 场景坐标 | 找到箱位配置，画出基座、传送带和箱子的位置 |
| 5 | 正/逆运动学 | 解释“输入目标坐标”和“输入关节角”的区别 |
| 6 | 静态抓放 | 用两个水果复现，列出每个阶段 |
| 7 | 时间与预测 | 将 25 mm/s 换算成 m/s，计算 100 ms 的位移 |
| 8 | 跟踪 | 找到 track ID 的产生位置，解释它不是物体真值 ID |
| 9 | 换向 | 在下降时按 V，观察取消和恢复 |
| 10 | 急停 | 按 E，确认 P 不能解除；再用 R 重建 |
| 11 | 报告 | 读取 sorted、picks、epoch、warnings 等字段 |
| 12 | 自动测试 | 跑一个测试文件，解释每个断言验证什么 |
| 13 | 小修改与 PR | 在新分支修改一个文档，提交后创建 PR |
| 14 | 项目说明 | 不看源码，向朋友讲清数据流、分工和简化边界 |

## 11. 故障排查

| 现象 | 首先检查 |
|---|---|
| `No module named mujoco` | 激活 `.venv`，在同一解释器安装 `requirements-mujoco.txt` |
| 模型尚未准备 | 执行 `python scripts/prepare_fr5.py`，检查网络 |
| GLX / Wayland 窗口错误 | 加 `--software-rendering`；服务器先跑 `--headless` |
| 中文变方框 | 安装中文字体；Linux 代码优先寻找文泉驿/Noto CJK |
| 程序完成却看不到 GitHub 新文件 | 检查网页分支是否为 `feature/fr5-adaptive-sorting`，以及是否已 push |
| 测试中 FR5 项跳过 | 检查 MuJoCo 是否安装、模型是否已准备；跳过不等于通过 |
| 分拣没有完成 | 查看报告的 stage、events、IK 失败、取消原因与 lost 物体，不能仅延长时长掩盖问题 |

## 12. MuJoCo 相机检测

### 打开三维窗口

在仓库根目录执行。此功能在 `feature/fr5-camera-vision` 分支开发。已准备好 FR5 模型和虚拟环境的电脑可直接运行。

```bash
source .venv/bin/activate
python -m sorting.fr5_sorting --vision rgb --grasp-mode contact --software-rendering \
  --camera-preview .runtime/fr5/rgb-preview.png \
  --report .runtime/fr5/rgb-report.json
```

先点击三维画面，按 `P` 暂停或继续，按 `V` 请求换向，按 `R` 重跑。关闭窗口后，`rgb-preview.png` 保存观测数量最多的一帧及其识别框。报告的 `camera_metrics` 包含采集帧数、空帧数、按类别统计的检测次数和平均处理时间。同一水果可被多帧重复检测，所以入箱数量要看 `sorted`。

### 在 Linux 上运行无窗口验收

```bash
MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 python -m sorting.fr5_sorting \
  --headless --vision rgb --grasp-mode contact \
  --report .runtime/fr5/rgb-report.json --camera-preview .runtime/fr5/rgb-preview.png

FR5_RGB_TEST=1 MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 \
  python -m unittest discover -s tests -p test_fr5_vision.py -v
```

无窗口模式仍需要 OpenGL 来渲染相机画面。Ubuntu 可以安装 `libegl1` 和 `libgl1-mesa-dri` 提供 Mesa EGL。在本机有桌面的情况下，也可去掉两个 EGL 环境变量并使用 `--headless --software-rendering`。要先观察静态抓放，可加 `--static --count 2`。

### 从像素到抓取

1. `fr5_scene.py` 在传送带外侧放置一台斜视相机。
2. `fr5_vision.py` 渲染 480×272 的 RGB 图像，用红色、橙色和蓝色像素的连通区域分别识别苹果、橙子及杂物。像素射线与标定平面求交得到位置，平面高度使用带面和模型水果半径。 [MuJoCo 相机文档](https://mujoco.readthedocs.io/en/stable/XMLreference.html#body-camera)
3. `fr5_sorting.py` 把检测延迟 40 ms 后送入原跟踪器。夹爪下降遮挡目标前，控制器保存最新视觉位置，在至多 1.4 个仿真秒的抓取窗口内用仿真带速沿带轴外推。换向使运动版本失效，控制器取消当前抓取。抓取和落箱在 MuJoCo 世界中校验。

练习时先打开带识别框的图像，再对照 JSON 的 `picks` 和 `sorted`。可以改变种子与带速，看看识别和执行是否都能完成。这个检测器针对当前颜色与几何设计，适合学习坐标换算和闭环集成。第 13 节用同一机位的三维数据训练 YOLO。

| 相机验收场景 | 入箱结果 | 仿真耗时 |
|---|---|---:|
| 默认动态，种子 7，0.025 m/s，接触夹持 | 2 个苹果、2 个橙子，5 次换向 | 42.522 秒 |
| 动态，种子 12，0.035 m/s，接触夹持 | 2 个苹果、2 个橙子，6 次换向 | 36.322 秒 |
| 静态，种子 7，2 个水果，辅助夹持 | 1 个苹果、1 个橙子 | 17.962 秒 |

## 13. 用三维相机训练 YOLO 并分拣

### 在这台电脑直接看效果

在 VS Code 终端运行下列命令。已有 `.venv-fr5`、三维场景和训练好的 `models/fr5-yolo11n.pt` 时可以跳过安装和训练。

```bash
cd ~/project_6/conveyor-vision-sorter
source .venv-fr5/bin/activate
python -m sorting.fr5_sorting --vision yolo --yolo-device 0 --grasp-mode contact \
  --software-rendering --camera-preview .runtime/fr5/yolo-preview.png \
  --report .runtime/fr5/yolo-report.json
```

按 `P` 暂停或继续，按 `R` 重置。窗口展示机械臂动作，关闭后打开 `.runtime/fr5/yolo-preview.png` 看相机检测框。使用 CPU 时把 `--yolo-device 0` 改为 `--yolo-device cpu`。软件渲染控制三维画面的生成，YOLO 仍可用显卡推理。

### 首次安装与准备

在仓库根目录、包含本节代码的分支上执行。开发分支为 `feature/fr5-yolo-vision`。模型、数据和训练目录按仓库惯例保留在本机。新克隆需要从这里开始。以下示例使用 Linux、Python 3.11 和 NVIDIA 显卡。

```bash
python3.11 -m venv .venv-fr5
source .venv-fr5/bin/activate
python -m pip install torch==2.9.0 torchvision==0.24.0 --index-url https://download.pytorch.org/whl/cu128
python -m pip install -e ".[animation]" -r requirements-fr5-yolo.txt
python -c "import torch; print(torch.__version__, torch.cuda.is_available())"
python scripts/prepare_fr5.py
mkdir -p models
curl -fL --retry 2 -o models/yolo11n.pt https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt
echo '0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1  models/yolo11n.pt' | sha256sum -c -
```

无 NVIDIA 显卡可将安装地址末尾的 `cu128` 换成 `cpu`，训练和推理的设备参数都改为 `cpu`。本机使用 uv 创建环境，向已有的 uv 环境补装包可用 `uv pip install`。参考 [PyTorch 安装组合](https://pytorch.org/get-started/previous-versions/) 与 [Ultralytics 初始权重](https://github.com/ultralytics/assets/releases/tag/v8.3.0)。

### 生成数据与训练

```bash
MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 python scripts/gen_fr5_yolo_dataset.py
cat datasets/fr5/summary.json
python scripts/train_fr5_yolo.py --device 0 --epochs 20 --batch 16
```

1. 生成器每隔 0.48 仿真秒采样一次，同一个相机姿态先渲染 RGB，再渲染几何体编号。用仍在带上的物体可见像素求外接框，小于 48 像素的目标忽略。物体离开带面后不再标注。对 RGB 内容做 SHA-256 去重。
2. 查看同名的 `datasets/fr5/images/train/104_000.png` 和 `datasets/fr5/labels/train/104_000.txt`。每行依次为类别、中心 x、中心 y、宽、高，坐标和尺寸按图像宽高归一化。0 为苹果，1 为橙子，2 为杂物。空标签表示没有符合条件的目标。[YOLO 检测数据格式](https://docs.ultralytics.com/datasets/detect/)
3. 使用 416 像素输入微调 YOLO11n。验证集选出最佳轮次，测试集单独评估。查看 `runs/fr5/train*/results.csv`、`weights/best.pt` 和同一训练目录下的 `test.json`。脚本把最佳权重复制到 `models/fr5-yolo11n.pt`。[训练参数说明](https://docs.ultralytics.com/modes/train/)
4. 重做实验时指定新目录，例如生成时加 `--output datasets/fr5-v2`，训练时加 `--data datasets/fr5-v2/dataset.yaml --output models/fr5-v2.pt`，运行时加 `--weights models/fr5-v2.pt`。生成的 YAML 记录绝对路径，移动数据后需更新其中的 path。显存不足可以降低 batch。

| 用途 | 场景种子 | 图片 | 苹果框 | 橙子框 | 杂物框 |
|---|---|---:|---:|---:|---:|
| 训练 | 100–115 | 718 | 572 | 540 | 697 |
| 验证 | 200–203 | 182 | 175 | 76 | 144 |
| 测试 | 300–303 | 183 | 168 | 83 | 143 |

### 无窗口验收

```bash
MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 python -m sorting.fr5_sorting \
  --headless --vision yolo --yolo-device 0 --grasp-mode contact \
  --seed 12 --speed 0.035 --report .runtime/fr5/yolo-fast.json \
  --camera-preview .runtime/fr5/yolo-fast.png
FR5_YOLO_TEST=1 FR5_DEVICE=0 MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 \
  python -m unittest discover -s tests -p test_fr5_yolo.py -v
```

`YoloBeltVision` 只将相机图像送入检测器，使用置信度阈值 0.60。检测框中心投影到标定平面后，带面外的结果被过滤。跟踪、换向和遮挡期间的位置预测沿用第 12 节。仿真仍用已知带速、物体真值和接触信息分别完成运动外推、抓取校验和落箱判定。查看 JSON 中的 `vision`、`sorted`、`missed_picks`、`warnings` 和 `items`。杂物应留在传送带上。

### 本次实测

在独立测试集的 394 个标注框上，精确率 97.55%，召回率 98.63%，mAP@50 为 98.84%，mAP@50–95 为 96.89%。这些是 Ultralytics 测试集评估值。在线分拣还会做跨类别重叠框抑制，并过滤短边小于 18 像素的遮挡碎片。改变相机、分辨率或水果尺寸后应重新检查这个阈值。

| 接触夹持场景 | 苹果入箱 | 橙子入箱 | 杂物留带 | 换向 | 仿真秒 |
|---|---:|---:|---:|---:|---:|
| 种子 7，0.025 m/s | 2 | 2 | 1 | 5 | 42.562 |
| 种子 12，0.035 m/s | 2 | 2 | 1 | 6 | 36.322 |
| 种子 7，`--static --count 2` | 1 | 1 | 无杂物 | 0 | 17.962 |

三组均无抓空、掉落或求解器警告。详见[训练与分拣验收记录](fr5_yolo_results.json)。场景均使用固定机位、相同材质、球形水果和蓝色方块，结果只说明当前仿真条件下的表现。真实相机需要独立采集、标定和验证。

## 14. ROS 2 联合仿真

### 本机启动

在 VS Code 新开一个终端。已有上一章训练好的权重时，直接执行下面三行。启动文件会选择两个 Python 环境，无需手动激活。

```bash
cd ~/project_6/conveyor-vision-sorter
source /opt/ros/lyrical/setup.bash
ros2 launch ros2/fr5.launch.py device:=0
```

`device:=0` 使用第一张 NVIDIA 显卡，省略时默认使用 CPU。等待六个节点发现彼此并加载模型。点击三维画面后按 `P` 暂停或继续，`V` 换向，`E` 急停保持，`R` 重建场景。结束后关闭窗口，查看 `.runtime/fr5/ros2.json`。任一节点退出都会触发整组关闭。

### 一边看机械臂，一边看检测框

保持第一个终端运行，在第二个终端执行。两个终端要使用相同的 ROS 域。可在第一轮结束后按 `R` 重新播放。

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=47 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list --no-daemon --spin-time 1
ros2 topic list -t --no-daemon --spin-time 1
ros2 run rqt_image_view rqt_image_view
```

在下拉菜单选择 `/fr5/image_detected` 看 YOLO 框，选择 `/fr5/image_raw` 对照原图。带框图只在有订阅者时绘制，展示投影和尺寸筛选前的检测结果。若已暂停，按 `P` 恢复出图。新终端需要重新执行上面的 source 和 export。

关闭图像工具后，也可以逐条查看消息。为了看见规划请求，可在启动后或重置时执行。

```bash
ros2 topic echo /fr5/tracks --once --no-daemon
ros2 topic echo /fr5/pick_plan --once --no-daemon
ros2 topic echo /fr5/joint_states --once --no-daemon
ros2 topic echo /clock --once --no-daemon
```

### 六个节点如何协作

| 节点 | 接收 | 工作和输出 |
|---|---|---|
| `/fr5/simulation` | 检测、轨迹、计划和关节目标 | 唯一推进物理时间的节点，维护夹爪、换向与分拣状态，发布场景、实际关节状态及仿真时钟 |
| `/fr5/camera` | `scene` | 按场景关节位置重建相机视图，发布 480×272 的 `image_raw` |
| `/fr5/yolo` | `image_raw` | 用第 13 节的模型识别三类物体，发布 `detections` 和可选的 `image_detected` |
| `/fr5/tracker` | `observations` | 将框中心投影至带面，按类别和位置关联，发布 `tracks`，位置单位为毫米 |
| `/fr5/planner` | `planning_request` | 选择可抓取的水果，预测接触时刻与位置，发布 `pick_plan` |
| `/fr5/controller` | `tcp_target` | 接收以米表示的末端目标，计算逆运动学，发布六轴 `joint_target`，单位为弧度 |

表中相对话题名都加 `/fr5/` 前缀。图像使用 `sensor_msgs/Image`，`/fr5/joint_states` 使用 `sensor_msgs/JointState`，包括六个旋转关节和两个夹爪滑动关节。`/clock` 使用 `rosgraph_msgs/Clock`。其余消息用 `std_msgs/String` 承载 JSON，便于用终端读出。相机接收场景姿态来渲染，YOLO 只接收像素。

仿真每 40 毫秒采一帧，每 20 毫秒更新控制，均按仿真时间计算。仿真节点等待话题和序号都匹配的回复，再推进物理。检测延迟 40 毫秒后送给跟踪器，换向后丢弃旧运动状态下拍摄的帧。因此报告中的 `processed` 可以小于 `frames`。首次请求最多等 30 秒，后续最多 5 秒，超时停止。推理耗时会影响实际播放速度。这个实验验证离线协作，未连接真机，也未验证实时控制性能。

### 新电脑准备

本机实测 Ubuntu 26.04、ROS 2 Lyrical 桌面环境。ROS 节点使用系统 Python 3.14 创建的 `.venv`，需能加载 `rclpy`、`std_msgs`、`sensor_msgs` 和 `rosgraph_msgs`。同一仓库的 `.venv-fr5` 使用 Python 3.11，独立运行 PyTorch 推理，通过本地管道向 YOLO 节点返回框。开发分支为 `feature/fr5-ros2`。启动文件直接从源码运行，不需要 colcon 编译。

1. 准备 ROS 2 Lyrical、Mesa EGL 和第 3 节的三维环境。用系统解释器执行 `/usr/bin/python3 -m venv .venv`，再用 `.venv/bin/python -m pip install -e ".[animation]" -r requirements-mujoco.txt` 和 `.venv/bin/python scripts/prepare_fr5.py` 准备场景。
2. 按第 13 节创建 `.venv-fr5` 并生成 `models/fr5-yolo11n.pt`。新克隆不包含数据集、权重或官方机械臂网格。已有这些文件时无需重新训练。
3. 在仓库根目录新开终端，执行本节开头的命令。若 `rclpy` 无法导入，检查 ROS 环境是否已加载以及 `.venv/bin/python -V` 和 `/usr/bin/python3 -V` 是否一致。遇到同名节点冲突，可给启动命令加 `domain:=48` 并在观察终端改用 `ROS_DOMAIN_ID=48`。

### 无窗口验收

在已加载 ROS 2 的仓库根目录逐条运行。测试默认用独立域 49。无显卡时将设备参数和 `FR5_DEVICE` 都改为 `cpu`。

```bash
ros2 launch ros2/fr5.launch.py headless:=true device:=0 report:=.runtime/fr5/ros2-default.json
ros2 launch ros2/fr5.launch.py headless:=true device:=0 seed:=12 speed:=0.035 report:=.runtime/fr5/ros2-fast.json
ros2 launch ros2/fr5.launch.py headless:=true device:=0 static:=true count:=2 report:=.runtime/fr5/ros2-static.json
FR5_ROS_TEST=1 FR5_DEVICE=0 .venv/bin/python -m unittest discover -s tests -p test_fr5_ros.py -v
```

查看本次新生成的 JSON，确认 `vision` 为 `ros2-yolo`、`complete` 为 true、`camera_metrics.ros_replies` 四类计数均大于零。用 `sorted` 核对入箱数，检查杂物的 `state` 仍为 `belt`。示例数据见[联合仿真验收记录](fr5_ros2_results.json)。

| 场景 | 相机帧数 | 换向 | 苹果和橙子入箱 | 仿真秒 |
|---|---:|---:|---:|---:|
| 默认动态 | 1,065 | 5 | 2 + 2 | 42.562 |
| 加速动态 | 909 | 6 | 2 + 2 | 36.322 |
| 静态 | 450 | 0 | 1 + 1 | 17.962 |

建议先读 [启动文件](../ros2/fr5.launch.py)，再对照 [节点实现](../sorting/fr5_ros.py) 中的 `CHANNELS` 看每一次请求和回复，最后读 [抓取状态机](../sorting/fr5_sorting.py) 的 `_observe` 与 `_control`。

## 15. MoveIt 2 规划与 RViz2 可视化

### 在这台电脑上看演示

在 VS Code 新建一个终端。先关闭第 14 节的演示，避免同一 ROS 域中有两套仿真。启动文件会选择对应的 Python 环境。

```bash
cd ~/project_6/conveyor-vision-sorter
source /opt/ros/lyrical/setup.bash
ros2 launch ros2/moveit.launch.py device:=0
```

1. 在 MuJoCo 窗口看夹取、移动和落箱。点击画面后按 `P` 暂停，按 `R` 从头开始，按 `V` 请求换向。
2. 在 RViz2 看 FR5 的关节反馈、传送带、箱壁和水果。第一次抬起水果后会出现青绿色线，表示本次规划的工具中心点（TCP）路径。回位时会更新为回位路径。旋转视角观察夹爪和箱壁的间距。
3. 结束后关闭 MuJoCo，查看 `.runtime/fr5/moveit.json`。每个水果正常对应一段 `transfer` 和一段 `return`。把 `moveit.plans` 的阶段、轨迹点数、时长与 `events` 对照，最后用 `sorted` 确认实际落箱数量。

只想看 MuJoCo 时加 `rviz:=false`。只想看 RViz2 时加 `headless:=true`。没有 NVIDIA 显卡时改用 `device:=cpu`。域号默认是 47，新开一套实例需设置不同的 `domain` 和 `report`。

### 新电脑首次准备

开发分支为 `feature/fr5-moveit`。先按第 13、14 节准备环境、场景和 YOLO 权重，确认六节点演示正常。本次验证环境为 Ubuntu 26.04 x86-64、ROS 2 Lyrical 桌面环境和 MoveIt 2.15.2，需有 RViz2、robot_state_publisher 和可用的 ROS 软件源。

```bash
source /opt/ros/lyrical/setup.bash
bash scripts/prepare_moveit.sh
ros2 launch ros2/moveit.launch.py device:=0
```

准备脚本使用 apt 查询、下载缺少的依赖，并用 dpkg-deb 解压到 `.runtime/moveit/`，不会执行系统安装。启动文件给子进程添加本地库路径。已安装相应系统包的电脑也可直接使用系统包。URDF、网格、权重与二进制依赖都保留在本地。

### 跟着一次抓取读代码

- [模型配置](../sorting/fr5_description.py) 从本地 FR5 URDF 引用网格，补齐掌部、两根手指和滑动关节。SRDF 定义六轴规划组 `arm`，仅排除相邻连杆之间的自碰撞。
- [规划客户端](../sorting/fr5_moveit.py) 通过 `/apply_planning_scene` 同步传送带及两只箱子的底板和四壁。每 20 毫秒仿真时间通过 `/check_state_validity` 检查实测和目标关节状态。夹指比 TCP 低 25 毫米，水果半径为 24 毫米，抓取点上调 4 毫米以保留名义间隙。
- [状态机](../sorting/fr5_sorting.py) 沿用视觉跟踪和逆运动学处理跟随、下探、夹持、抬升、放下与撤离。搬运和回位时先检查目标，再调用 `/plan_kinematic_path`。MoveIt 用 OMPL 的 RRTConnect 求解六轴路径并进行时间参数化。MuJoCo 按轨迹时间插值执行，规划失败或状态无效就停止。搬运和下降放置时以附着球体表示被夹水果。
- [启动文件](../ros2/moveit.launch.py) 启动原六节点、move_group、robot_state_publisher 和 RViz2。[RViz2 配置](../ros2/fr5.rviz) 使用 `base_link` 固定坐标系，机器人位姿来自 `/fr5/joint_states` 转换的 TF，场景和规划线来自 `/fr5/workcell`。动态水果与杂物的位置只用于显示和物理仿真，未作为实时更新的避障地图。

### 复现实验

在仓库根目录、已加载 ROS 环境的终端逐条执行。最后一条故意挡住箱子上方的目标位置，预期会报错并停止。

```bash
ros2 launch ros2/moveit.launch.py device:=0 headless:=true rviz:=false report:=.runtime/fr5/moveit-default.json
ros2 launch ros2/moveit.launch.py device:=0 headless:=true rviz:=false seed:=12 speed:=0.035 report:=.runtime/fr5/moveit-fast.json
ros2 launch ros2/moveit.launch.py device:=0 headless:=true rviz:=false static:=true count:=2 report:=.runtime/fr5/moveit-static.json
ros2 launch ros2/moveit.launch.py device:=0 headless:=true rviz:=false blocked:=true report:=.runtime/fr5/moveit-blocked.json
```

| 场景 | 完成轨迹 | 检查次数 | 水果入箱 | 仿真秒 |
|---|---:|---:|---:|---:|
| 默认动态 | 8 | 3,260 | 4/4 | 32.502 |
| 加速动态 | 8 | 3,532 | 4/4 | 35.222 |
| 静态 | 4 | 1,636 | 2/2 | 16.302 |
| 放置目标被占用 | 0 | 273 | 0，已拦截 | 2.720 |

对照[实测记录](fr5_moveit_results.json)。前三组均无抓空、掉落和 MuJoCo 数值警告。阻挡测试中 `complete` 为 false，`moveit.collisions` 中有 `test_barrier`，`plans` 为空。这个例子演示目标不可达时的拒绝行为。规划有随机性，重复实验的耗时和轨迹点数可能变化。

运行自动验收，包括模型、正常分拣和阻挡用例。使用 ROS 域 52。

```bash
FR5_MOVEIT_TEST=1 FR5_DEVICE=0 .venv/bin/python -m unittest discover -s tests -p test_fr5_moveit.py -v
```

### 如何读启动日志

本机 move_group 会输出 `No 3D sensor plugin(s) defined` 和 `No controller_names specified`。该配置使用已知几何体构建静态场景，由 MuJoCo 执行关节轨迹，未启用深度传感器 OctoMap 或硬件控制器。遇到 `Missing MoveIt service` 或 `MoveIt planning failed` 时，检查启动日志和报告，不能把这类错误当作正常完成。碰撞检测按离散状态采样，结果仅适用于当前仿真。

延伸阅读可看 [MoveIt 规划流程](https://moveit.picknik.ai/main/doc/examples/motion_planning_pipeline/motion_planning_pipeline_tutorial.html)与[规划场景和碰撞检查](https://moveit.picknik.ai/main/doc/examples/planning_scene/planning_scene_tutorial.html)。

## 16. 抓取和分拣怎样评分

在 [fr5_sorting.py](../sorting/fr5_sorting.py) 找到 `_attach` 和 `_check_bins`，再读 [fr5_metrics.py](../sorting/fr5_metrics.py)。把一次动作分成三次判断。

1. **看到了什么**。相机帧与评估用的物体位置按同一仿真时刻保存。按三维距离从小到大进行一对一匹配，超过 25 mm 不匹配。匹配不要求类别相同。真值快照只用于打分。查看 `metrics.perception.confusion` 可以发现苹果被识别成橙子的次数。
2. **夹到了什么**。先看工具中心点 12 mm 内最近的带上物体是否满足夹爪位置要求。接触模式下，还要确认两指法向力，再检查是否稳定抬升了至少 60 mm。预测类别决定目标箱。打开 `picks` 比较 `label`、`actual`、`item`、`lift_verified` 和 `max_relative_slip_mm`。
3. **实际落到哪里**。水果松开后自由下落，至少经过 0.6 秒，还要检查箱内位置和速度。查看 `items[].actual_bin` 和 `metrics.sorting`。正确入箱、错分、抓到杂物、丢失分别统计。落箱超时记为丢失。一次夹持滑落还会增加 `grip_losses`，这些指标存在重叠。

`finished` 表示所有水果都有最终结果，机械臂已经空手回到待机位。`complete` 还要求每个水果都入对箱、杂物留在传送带上。下列测试故意对调两个水果的识别标签。预期两次抬升都成功、两个都错分，`finished` 为真，`complete` 为假。

```bash
.venv/bin/python -m unittest discover -s tests -p test_fr5_adaptive.py -k mislabelling -v
```

注意两个指标的分母。运行报告中的召回率用类别正确且在距离门限内的匹配数除以带上物体出现总次数，包括被手臂遮挡的物体。定位 RMSE 是匹配成功的物体中心三维误差的均方根，单位为毫米。第 19 节的 mAP 单独评价二维检测框，两者不能直接比较。

## 17. 动态挡板与重新规划

在已完成第 15 节准备的仓库根目录执行。

```bash
source /opt/ros/lyrical/setup.bash
ros2 launch ros2/moveit.launch.py device:=0 dynamic:=true report:=.runtime/fr5/gate-demo.json
```

- 第一次带载搬运开始约 0.12 仿真秒后，脚本在旧轨迹前方升起一块可碰撞的挡板。它用 0.32 秒上升 18 cm，放置阶段收回。
- [MoveIt 客户端](../sorting/fr5_moveit.py) 把挡板扫过的空间和每侧 12 mm 余量加入规划场景，检查旧轨迹的剩余点。发现冲突时暂停推进仿真时间，从当前实测关节位置经抬高的途经点绕行，两段都带着水果规划。若规划或状态检查失败，程序会停止并记录原因。
- 在报告内搜索 `moveit.gate.predicted_contacts` 和 `superseded`，分别查看预计碰撞的物体和被替换的轨迹。再看 `replans`、`gate_contacts` 和 `collisions`，区分预判、MuJoCo 实际接触与执行阶段被拒绝的状态。

`blocked:=true` 仍可单独测试目标箱被堵住的拒绝逻辑。两种障碍测试不能同时开。这个实验使用已知运动的脚本挡板和离散碰撞检查，未实现从任意点云识别移动障碍物，也没有验证实机响应时间。

## 18. 连续分拣和节拍

```bash
source /opt/ros/lyrical/setup.bash
ros2 launch ros2/moveit.launch.py device:=0 continuous:=true report:=.runtime/fr5/continuous-demo.json
```

连续模式缩短局部动作等待时间，抬升、下放和撤离采用五次多项式插值，并为 MoveIt 调整仿真的关节速度及加速度限制。上一件放下后，如果有足够新且连续命中的候选，空手直接移动到下一目标附近的上方。到达后重新观察、重新选择、重新判断换向时间窗口。没有合适目标时仍回待机位。

用 `events` 追踪 `retreat → handoff → idle → approach → descend`，用 `stage_seconds` 查看各环节累计时间。相同种子 7、带速 0.025 m/s、4 个水果和 1 个杂物，默认模式用了 32.502 秒，连续模式用了 24.982 秒，完成了两次直接衔接。节拍指仿真时间，包含最后回位。实际等待时长还受渲染、推理和规划耗时影响。

## 19. YOLO 泛化训练与跟踪

已在这台电脑训练好 `models/fr5-varied.pt`，可直接进入第 20 节。新电脑先完成第 13 节基础训练，保留 `datasets/fr5` 和 `models/fr5-yolo11n.pt`。下面的命令使用独立的 Python 3.11 环境。已有数据目录或目标权重时，生成和训练脚本会拒绝覆盖。

```bash
cd ~/project_6/conveyor-vision-sorter
export YOLO_CONFIG_DIR="$PWD/.runtime/yolo"
MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 .venv-fr5/bin/python scripts/gen_fr5_yolo_dataset.py \
  --randomized --output datasets/fr5-varied
.venv-fr5/bin/python scripts/train_fr5_yolo.py --device 0 --epochs 18 \
  --base models/fr5-yolo11n.pt --data datasets/fr5-varied/dataset.yaml \
  --output models/fr5-varied.pt
.venv-fr5/bin/python scripts/eval_fr5_variants.py --device 0
cat .runtime/fr5/comparison.json
```

[画面变化代码](../sorting/fr5_randomize.py) 改变相机位置、视场角、物体颜色和光照，为 RGB 帧增加阴影、亮度变化及噪声。渲染的几何体编号用于自动生成标签。训练、验证和测试按场景种子隔离。

| 用途 | 种子 | 图像数 | 苹果框 | 橙子框 | 杂物框 |
|---|---|---:|---:|---:|---:|
| 训练 | 400–419 | 888 | 803 | 621 | 922 |
| 验证 | 500–504 | 231 | 225 | 147 | 238 |
| 测试 | 600–605 | 271 | 181 | 206 | 240 |

用验证集选择权重，再交叉测试两份权重。对照[原始评估数字](fr5_yolo_varied.json)，表中各项均为百分数。

| 测试画面 | 权重 | 精确率 | 召回率 | mAP50 | mAP50–95 |
|---|---|---:|---:|---:|---:|
| 原始 | 基础 | 97.55 | 98.63 | 98.84 | 96.89 |
| 原始 | 增强 | 97.39 | 98.47 | 98.66 | 96.95 |
| 随机变化 | 基础 | 98.75 | 97.24 | 98.92 | 91.39 |
| 随机变化 | 增强 | 98.44 | 97.64 | 98.99 | 94.27 |

增强模型在变化测试集上的 mAP50–95 提高约 2.88 个百分点，精确率略降。原始测试集也有部分指标略降。两组数据都来自 MuJoCo，真实水果、反光和新背景尚未测试。

跟踪节点加 `kalman:=true` 后，用[卡尔曼滤波器](../sorting/fr5_filter.py)平滑 X、Y 位置和速度。漏检、换向或目标离场时清理旧估计，重新累积连续命中次数。拦截仍会利用已知带速。用 `variation:=701` 单独切换画面扰动，用 `weights:=models/fr5-varied.pt` 单独切换权重。这样可以保持相同场景，逐项观察效果。

## 20. 启动分拣工作台

在这台电脑打开 VS Code 终端，执行以下三行。最后的 `--start` 会自动开始分拣。

```bash
cd ~/project_6/conveyor-vision-sorter
source /opt/ros/lyrical/setup.bash
.venv/bin/python -m sorting.fr5_panel --device 0 --start
```

![工作台实际运行画面](fr5_panel.png)

首次在新电脑上使用，请按第 13 至 15 节准备环境，另执行 `.venv/bin/python -m pip install -r requirements-fr5-panel.txt`。本机用 PySide6 Essentials 6.11.3 测试。使用 CPU 时把 `--device 0` 改为 `--device cpu`。中文显示为方框时，检查系统是否有 Noto Sans CJK SC 字体。

| 想做什么 | 操作和观察 |
|---|---|
| 同时看 RViz2 | 去掉 `--start`，先勾选 RViz2，再点「启动仿真」。启动前还可开关动态挡板和增强模型。缺少增强权重时默认使用基础权重 |
| 看分拣过程 | 左边是 MuJoCo 总览，右边下拉切换 YOLO 检测和深度图。底部显示近 10 仿真秒的六关节角度与工具中心速度 |
| 看换向怎样影响抓取 | 在下降时点「传送带换向」。旧预测失效后机械臂会撤离，重新寻找机会 |
| 暂停并恢复 | 点击「暂停」和「继续」。暂停时仿真时间冻结，界面仍会收到状态 |
| 测试急停 | 点「仿真急停」，普通继续无法解除。点「重置」重建场景并开始新一轮 |
| 保存本轮 | 在重置或关窗前点「导出记录」。`reports/fr5-时间戳/` 下有完整状态 `report.json`、采样运动曲线 `motion.csv` 和截图 `panel.png` |
| 退出 | 关闭工作台，关联节点会退出。最后一轮自动报告在 `.runtime/fr5/panel-61.json`，启动日志在 `.runtime/panel-61.log` |

工作台使用本机 ROS 域 61，可用 `--domain 65` 换到未占用的域，相应的报告与日志文件名也会改变。只在一个域中运行一套仿真。界面通过 `/fr5/command` 发送命令，仿真线程在物理步之间处理，`/fr5/status` 返回统计和运动反馈。同步推理或规划请求正在等待时，按钮响应可能延迟。仿真急停仅冻结软件场景。

## 21. RGB-D 深度定位和点云

RGB 提供颜色，D 提供深度。相机节点同时发布彩色图像和单位为米的深度图。跟踪节点按仿真纳秒时间戳严格配对，缺帧时不借用别的时刻。下面可不打开工作台，单独运行所有增强选项。先完成第 19 节训练。

```bash
source /opt/ros/lyrical/setup.bash
ros2 launch ros2/moveit.launch.py device:=0 continuous:=true dynamic:=true \
  depth:=true kalman:=true variation:=701 weights:=models/fr5-varied.pt \
  report:=.runtime/fr5/rgbd-demo.json
```

1. 在 RViz2 的 Displays 面板勾选 **FR5 RGB-D points**，固定坐标系为 `base_link`。相机在有订阅者时按每 3 个像素采样一次，发布 `/fr5/points`，消息类型为 `sensor_msgs/PointCloud2`。点云用于观察，MoveIt 使用第 17 节同步的障碍几何体。
2. [定位代码](../sorting/fr5_depth.py) 利用相机标定和 `/fr5/depth` 的 `32FC1` 深度，把检测框中心 13×13 像素投影到三维。水果按已知 24 mm 半径拟合球心，方形杂物按已知尺寸估算中心。深度无效或拟合不可靠时丢弃对应检测。相机内外参来自仿真，尚未做真实相机手眼标定。
3. 用下列命令做高度实验。测试把水果抬高 18 mm，检查三维坐标各轴误差是否在 1 mm 内，再把深度全部设为无效值，确认不会返回假坐标。

```bash
FR5_RGB_TEST=1 MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 \
  .venv/bin/python -m unittest discover -s tests -p test_fr5_adaptive.py -k Depth -v
```

## 22. 复现六组验收

两个人可以先交换 [JSON 验收结果](fr5_adaptive_results.json)，逐行核对使用的参数和分拣结果。复现实验请在装好两个模型的电脑上运行。程序使用本机域 62，在无窗口模式下依次启动六次，默认输出到 `.runtime/fr5/adaptive.json`。

```bash
cd ~/project_6/conveyor-vision-sorter
source /opt/ros/lyrical/setup.bash
.venv/bin/python scripts/validate_fr5_adaptive.py --device 0
```

| 场景 | 正确入箱 | 仿真秒 | 直接衔接 | 挡板重规划 | 定位 RMSE / mm |
|---|---:|---:|---:|---:|---:|
| 原有 MoveIt 流程 | 4/4 | 32.502 | 0 | 0 | 1.063 |
| 仅开启连续模式 | 4/4 | 24.982 | 2 | 0 | 1.079 |
| 连续模式、增强权重、卡尔曼、扰动 701 | 4/4 | 25.002 | 2 | 0 | 1.637 |
| 上一行加 RGB-D 和动态挡板 | 4/4 | 24.962 | 2 | 1 | 1.526 |
| 联合模式，场景 12、带速 0.035 m/s、扰动 702 | 4/4 | 26.582 | 2 | 1 | 1.169 |
| 联合模式，静态两件、扰动 703 | 2/2 | 13.082 | 1 | 1 | 0.716 |

前两行仅改变连续模式，仿真时间缩短 23.14%。其余各行用于验证不同组合能否完成任务。不能从同时修改多个选项的结果推断单个功能的因果效果。所有行都要求没有抓空、滑落、错分、夹走杂物、挡板接触或数值警告。六次运行总计 22 个分拣目标，包含相同布局的重复运行。规划、推理和渲染环境可能影响复测数字。

复现完整测试时，先关闭手动启动的演示，保留测试用域 49、52 和 63。第一条测试命令包括工作台的离屏操作，YOLO 单环境测试则在第二个 Python 环境执行。

```bash
source /opt/ros/lyrical/setup.bash
FR5_MOVEIT_TEST=1 FR5_ROS_TEST=1 FR5_PANEL_TEST=1 FR5_RGB_TEST=1 \
  MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 FR5_DEVICE=0 \
  .venv/bin/python -m unittest discover -s tests -v
FR5_YOLO_TEST=1 FR5_DEVICE=0 MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 \
  .venv-fr5/bin/python -m unittest discover -s tests -p test_fr5_yolo.py -v
.venv/bin/python scripts/validate_fr5.py --output .runtime/fr5/validation-adaptive.json
```

### 两人复盘建议

| 顺序 | 机械臂侧 | 视觉侧 | 一起核对 |
|---|---|---|---|
| 1 | 在工作台重置、暂停、导出 | 对照检测框和物体位置 | 在 CSV 找到第一次抬升，在 JSON 找到对应的 `picks` |
| 2 | 复现挡板绕行，检查被替换的旧路径 | 观察遮挡造成的漏检，读混淆计数 | 区分识别错误、夹持失败、放错箱 |
| 3 | 比较连续模式开关 | 比较两份模型、深度开关 | 固定其他条件，每次只改一项，记录变化 |

延伸阅读可看 [MuJoCo Python](https://mujoco.readthedocs.io/en/stable/python.html)、[MuJoCo MJCF](https://mujoco.readthedocs.io/en/stable/XMLreference.html) 和 [法奥 ROS 2 模型库](https://github.com/FAIR-INNOVATION/frcobot_ros2)。
