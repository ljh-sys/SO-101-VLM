<div align="center">

<img src="./docs/media/so101-vlm-logo.webp" width="760" alt="SO-101 VLM 标志：深蓝极简机械臂（带蓝色腕关节）与斜体 SO-101 VLM 字标">

<h1>SO-101 VLM · 桌面机械臂视觉控制与示教平台</h1>
<p><strong><a href="#项目能做什么">项目亮点</a> &nbsp;|&nbsp; <a href="#框架概览">架构</a> &nbsp;|&nbsp; <a href="#任务演示">演示</a> &nbsp;|&nbsp; <a href="#快速开始">快速开始</a> &nbsp;|&nbsp; <a href="#技术文档">文档</a></strong></p>
<p><a href="./README.md">English</a> · <strong>简体中文</strong></p>

</div>

SO-101 VLM 把腕部相机、机械臂和视觉语言模型接入同一个浏览器控制台。你可以手把手教一串位姿并回放，也可以用自然语言让机械臂扫描桌面、对准目标、抓取、放置或归位。执行时，界面把模型选择的工具、实际关节读数和腕部画面放在一起，方便定位哪一步出了偏差。

<a name="项目能做什么"></a>

## 项目亮点

- **示教与回放**　用手引导机械臂记录位姿，设置速度、间隔和循环次数，重复一段操作。
- **视觉定位**　在标定扫描位观察桌面，用手眼标定把图像中的目标换算到机械臂基座坐标。
- **任务执行**　模型可组合扫描、相对移动、抓放和归位工具。本地控制器负责逆运动学、关节轨迹和舵机反馈。
- **执行复盘**　按步骤对照腕部图像、工具参数与结果，查看哪一步被拦截、发生受阻或检测到滑落。

<p align="center">
  <a href="./docs/media/so101-console-home-light.png"><img src="./docs/media/so101-console-home-light.png" width="1100" alt="真机已连接的 SO-101 主页。左栏显示末端坐标和六个关节的遥测，中间显示机械臂的三维姿态，右栏的示教序列列出初始位姿、伸直和休息三个姿态。"></a>
</p>

<a name="框架概览"></a>

## 框架概览

<p align="center">
  <a href="./docs/media/framework-overview-zh.webp"><img src="./docs/media/framework-overview-zh.webp" width="1100" alt="腕部观测驱动 VLM 调用工具，实测状态反馈至下一轮决策。采集的 LeRobot 示范用于离线训练 ACT，再在真机闭环运行。手动示教的位姿也可保存和回放。"></a>
</p>

腕部画面和关节读数告诉视觉语言模型（VLM）目标和夹爪在哪里。模型每轮选择一个工具，智能体根据当前机械臂状态校验参数，本地控制器驱动舵机。模型再依据新的观测决定下一步。手动示教时，操作者也可以拖动机械臂记录一组位姿，退出示教模式后在主页回放。

同一套智能体可以采集抓取示范。采集器按帧对齐腕部画面和实测关节位置，导出时将视频、状态和动作写成 LeRobot v2.1 或 v3.0 数据集。用这些轨迹离线训练后，可以在策略页本地运行 ACT。它根据新的腕部画面和关节状态预测一段动作，执行其中一部分，再重新观察。[网球抓取训练与真机结果](#act-tennis-pick)

<details>
<summary>展开看 Agent harness 每一步检查什么</summary>

| 执行时的问题 | 后端如何处理 |
|---|---|
| 上一步之后，现场变了吗？ | 取一帧新的腕部图像，把关节角、夹持状态和最近几步的结果一起交给模型。[观测组装](./backend/src/so101/agent/observe.py) |
| 这条指令有效吗？现在可以做吗？ | 参数校验器先检查工具参数，调度器再看会话状态。即使杯口坐标有效，空爪调用 `place_pixel` 也会被拦下。[参数校验](./backend/src/so101/agent/harness.py) · [状态调度](./backend/src/so101/agent/dispatch.py) |
| 机械臂还在取得进展吗？ | `LoopGuard` 跟踪重复调用、连续受阻和指尖实测位移，可以提示换一种走法，或结束已经停滞的任务。失败标签和 `HarnessMetrics` 用于查看失败原因、模型决策耗时和运动时间。[循环守卫与指标](./backend/src/so101/agent/harness.py) |
| 什么情况下可以报成功？ | 模型调用 `done` 时，服务端按指令检查已记录的证据。任务要求放入杯中而放置动作尚未完成时，服务端会拒绝这次成功申报。[完成验收](./backend/src/so101/agent/verifier.py) |

仓库里的闭环测试演示了模型出错后怎样继续。脚本模型连续两次给出越界坐标，harness 拦下这次移动。随后模型提交有效的抓放指令，模拟机械臂完成任务。[闭环试跑测试](./backend/tests/unit/test_harness.py)

</details>

<a name="任务演示"></a>

## 任务演示

### 大模型直接驱动的真机任务

<a name="cover-object-demo"></a>

#### 用杯子盖住桌面物体 · 千问 3.8 Flash

机械臂夹起倒扣的杯子，移到白色物体上方，放下杯子将物体盖住，再松爪撤离。下方动图节选了 `qwen3.8-flash` 执行这次任务时的拿杯和落杯动作。 [观看完整录像（57 秒）](./docs/media/qwen3.8-flash-cover-object.mp4?raw=1)

<a href="./docs/media/qwen3.8-flash-cover-object.mp4?raw=1"><img src="./docs/media/qwen3.8-flash-cover-object.webp" width="512" alt="SO-101 夹起倒扣的红杯，再将杯子放到白色物体上方把它盖住。"></a>

#### 把小球放进杯子

SO-101 从桌面夹起黄色小球，移到红色杯子上方，松开夹爪让球落入杯中。下方动图截取了从抓取到松爪的片段。[观看完整录像（51 秒）](./docs/media/so101-ball-in-cup.mp4?raw=1)

<a href="./docs/media/so101-ball-in-cup.mp4?raw=1"><img src="./docs/media/so101-ball-in-cup.webp" width="480" alt="机械臂夹起桌上的黄色小球，把球放入红色杯子。"></a>

<a name="抓球入杯的工作流"></a>

<details>
<summary>展开看本例的扫描、夹持与放置检查</summary>

<img src="./docs/media/so101-wrist-grasp-overview.webp" width="760" alt="示意图展示腕部相机中的球和杯口，以及夹爪把球移到杯口上方的过程">

1. **趁视野清楚，同时找球和杯口。** 空爪到达标定扫描位后，模型可以在同一张 RGB 图上标出球心和杯口。后端可以保留原图，在杯口附近裁图精读坐标。即使抓球后腕部视野被挡住，仍可沿用抓取前看到的目标。[放置点精读](./backend/src/so101/agent/dispatch.py)
2. **从画面里的球心算到夹爪要去的位置。** 手眼标定把图像坐标映射到桌面，控制器再用估计的目标高度修正透视偏差。夹爪靠近球、闭合并抬升后，控制器重读夹爪编码器，检查球是否在抬升途中滑落。[像素映射](./backend/src/so101/domain/vision.py) · [抓取执行](./backend/src/so101/motion/calibrated_pick.py)
3. **到杯口后再决定松爪。** 在标定放置路径上，高位平移结束时检查一次实际水平位置，垂直下探后再检查一次。运动受阻或水平误差超过 25 mm 时，夹爪保持夹紧。服务端记录放置动作的结果，球最终落在哪里可以看上方真机录像。[放置到位检查](./backend/src/so101/motion/calibrated_pick.py)

</details>

#### 桌面网球抓取

两段实拍记录了 SO-101 在不同模型控制下夹住网球、将球提离桌面的过程。点击动图可查看完整录像。`deepseek-flash` 的录像还拍到了智能体的执行记录，可以对照工具调用和随后的真机动作。

| API 模型 ID | 真机预览 | 完整录像 |
|---|:---:|---|
| `gpt-6.2-astra` | <a href="./docs/media/so101-tennis-ball.mp4?raw=1"><img src="./docs/media/so101-tennis-ball.webp" width="300" alt="gpt-6.2-astra 控制 SO-101 夹住网球并将球提离桌面"></a> | [观看 · 21 秒](./docs/media/so101-tennis-ball.mp4?raw=1) |
| `deepseek-flash` | <a href="./docs/media/tennis-ball-deepseek-flash.mp4?raw=1"><img src="./docs/media/tennis-ball-deepseek-flash.webp" width="300" alt="deepseek-flash 控制 SO-101 夹住网球并将球提离桌面"></a> | [观看 · 23 秒](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

<a name="act-tennis-pick"></a>

### 用大模型抓取示范训练 ACT，实现真机闭环抓球

**ACT 的训练数据来自我们自己的框架。** 采集时，视觉语言模型通过这套框架驱动 SO-101 在桌面上抓取网球。每次抓取，框架把腕部画面与同期的关节角度、夹爪开度配成一条示范轨迹。下面的录像展示了用这些轨迹训练出的 ACT 策略在真机上完成同一任务。[示范轨迹采集代码](./backend/src/so101/dataset/recorder.py)

部署时，本地 ACT（Action Chunking Transformer）根据腕部画面、实测关节角和夹爪开度预测接下来 50 步的动作。图中重规划周期设为 25 步。机械臂每段最多执行 25 步，随后重新观察并预测下一段动作。[策略执行代码](./backend/src/so101/policy/runner.py)

| [观看 8.5 秒真机录像](./docs/media/act-tennis-pick.mp4?raw=1) | [查看策略页原图](./docs/media/act-tennis-pick-console.png) |
|:---:|:---:|
| <a href="./docs/media/act-tennis-pick.mp4?raw=1"><img src="./docs/media/act-tennis-pick.webp" width="480" alt="夹爪靠近桌上的黄色网球，合拢并把球提起。"></a> | <a href="./docs/media/act-tennis-pick-console.png"><img src="./docs/media/act-tennis-pick-console.png" width="560" alt="腕部画面中网球位于两指之间。策略页显示已稳定夹持，本次共执行 241 步。"></a> |

- **训练与验证。** `tennis_pick_act` 使用 50 条轨迹训练。在独立的 10 条验证轨迹上，第 30,000 步的检查点取得最低归一化动作 L1 误差 **0.1280**。
- **截图中的真机结果。** 机械臂在 **20.0 秒**内执行了 **10 个动作块**，共 **241 步**，平均每块推理耗时 **38 毫秒**。控制器检测到夹爪稳定持球并抬离桌面后，结束运行。

<a name="快速开始"></a>

## 快速开始

**1. 拉取代码并一键初始化。** 在 Linux 上准备 Python 3.12+、Node.js 20+（推荐 24）和 npm：

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
./shell/setup.sh
# 若需要本地运行 ACT 模仿学习策略推理（PyTorch），改为：
# ./shell/setup.sh --with-policy
```

`./shell/setup.sh` 会自动创建 `.venv`、安装后端依赖、构建 `frontend/dist`，并生成 `.env`（含随机 64 位 `SO101_AUTH_SECRET`）。

**2. 配置 PostgreSQL 16 数据库。**

- **已有 PostgreSQL**：直接把连接串写入根目录 `.env` 的 `SO101_DATABASE_URL`（应用首次启动会自动建表并完成迁移，也可以手动执行 [`deploy/sql/init_pg16.sql`](./deploy/sql/init_pg16.sql) 预先初始化）。
- **使用 Docker 一键起库**（自动挂载 `deploy/sql/init_pg16.sql` 完成建表）：

```bash
POSTGRES_PASSWORD=your_strong_password docker compose -f deploy/docker-compose.postgres.yml up -d
```

然后在 `.env` 中填入：

```env
SO101_DATABASE_URL=postgresql://so101_vlm:your_strong_password@127.0.0.1:8432/so101_vlm
```

**3. 启动控制台并注册账号。**

```bash
./shell/start.sh
```

浏览器打开 `http://127.0.0.1:8000`，首次使用点击「注册新设备」创建账号即可进入控制台。接着在 **设置 → 机械臂串口 / 腕部相机 / 大模型接入 / 云端存储** 完成设备与云端配置。

<details>
<summary>前台运行、后台日志与前端开发</summary>

- 后台日志位于 `/tmp/so101-vlm.log`，进程号保存在 `/tmp/so101-vlm.pid`，停止服务执行 `./shell/stop.sh`。
- 前台调试运行：`.venv/bin/python -m uvicorn so101.main:app --app-dir backend/src --host 127.0.0.1 --port 8000`（按 Ctrl+C 停止）。
- 开发前端时，保持后端在 8000 端口运行，另开终端执行 `npm --prefix frontend run dev`，再打开 `http://localhost:5173`。Vite 会把 API 和 WebSocket 请求转发给后端。

</details>

<a name="控制台指南"></a>

## 控制台指南

### 主页 · `/`

主页把 J1–J6 的角度、温度和电压列在三维模型旁，左上角显示末端坐标和夹爪刻度。要记录动作，进入「示教模式」，用手引导机械臂到目标位姿，点右侧 **＋** 加入序列。退出示教模式后，可调节速度、间隔和循环次数，再回放整段动作。

### 智能体 · `/agent`

先看左侧腕部画面，确认目标在视野里。点击「把桌上的小球放到杯子里」可以填入示例指令，按 Enter 发送。每次对话执行一个任务。要复盘某次抓取，点左侧「最近记录」，即可逐步对照当时的图像、工具调用和执行结果。

<p align="center">
  <a href="./docs/media/so101-console-agent.png"><img src="./docs/media/so101-console-agent.png" width="1100" alt="千问 3.8 Flash 抓球记录。腕部画面显示夹住的网球，右侧依次列出悬停对准、垂降抓取和任务收尾，共 3 步，耗时 21.1 秒。"></a>
</p>

### 数采 · `/dataset`

选中数据集可查看采集进度。点击轨迹编号或「回看」可查看腕部相机录像，点击「导出数据包」可下载数据集。

<p align="center">
  <a href="./docs/media/so101-console-dataset.png"><img src="./docs/media/so101-console-dataset.png" width="1100" alt="抓取网球训练集已收录 52 条轨迹，共 10,962 个有效帧，有效运动时长为 365.4 秒。"></a>
</p>

### 策略 · `/policy`

选中训练好的 ACT 模型，可以查看输入分辨率和动作块长度。运行时，对照六个轴的策略目标与实测值，并从腕部画面确认夹爪何时夹住球。[查看策略页原图](./docs/media/act-tennis-pick-console.png)

### 标定 · `/calibration`

「手眼标定」用 P1–P4 建立图像与桌面坐标的对应关系，再用 P0 检验。图中这套标定已锁定生效，桌面高度为 −5.08 mm，拟合误差为 1.32 mm。「末端标定」用于校准夹爪行程和工具中心点（TCP）偏置。选中相应模块后，可在左下角导入或导出标定 JSON。

<p align="center">
  <a href="./docs/media/so101-console-calibration.png"><img src="./docs/media/so101-console-calibration.png" width="1100" alt="腕部相机拍到标定纸上的五个靶点，手眼标定和末端标定均已完成。结果区显示桌面高度 −5.08 mm、拟合误差 1.32 mm。"></a>
</p>

### 设置 · `/settings`

在「机械臂串口」连接真机，在「腕部相机」选择设备、分辨率和旋转角度。使用 Intel RealSense D405 时，选择标有 **[RGB]** 的彩色接口。「大模型接入」支持保存多组配置、测试多模态连通性和切换模型；绿色的「当前使用」标记指明智能体将调用哪一组。

<p align="center">
  <a href="./docs/media/so101-console-settings.png"><img src="./docs/media/so101-console-settings.png" width="1100" alt="设置页的大模型接入列表。qwen3.8-flash 标有“当前使用”，左栏可进入云端存储和账号管理。"></a>
</p>

<a name="真机接入"></a>

## 真机接入

SO-101 包含五个定位关节和一个主动夹爪。后端以 1 Mbps 通过串口总线驱动六个 Feetech STS3215 舵机。Linux 下使用实物相机时，接入 UVC 摄像头并安装包含 `gst-launch-1.0` 的 GStreamer。

首次回放前，记录一个周围有足够空间的初始位姿，清空运动范围，从低速开始。运动过程中可使用页面右上角的「急停」。

<a name="仓库结构"></a>

## 仓库结构

```text
backend/src/so101/agent/        观测、工具调度、循环守卫与完成验收
backend/src/so101/kinematics/   运动学求解与坐标换算
backend/src/so101/motion/       轨迹执行、夹爪与标定抓放
backend/src/so101/hardware/     舵机总线与硬件状态
backend/src/so101/dataset/      示范轨迹采集与 LeRobot 数据集导出
backend/src/so101/policy/       ACT 模型加载与闭环推理
frontend/src/views/             网页控制台各页面
backend/tests/unit/             后端单元测试与闭环试跑
docs/                           技术文档、实机录像与界面截图
```

<a name="模型接入"></a>

## 模型接入

在「设置 → 大模型接入」填写服务地址、模型 ID 和 API Key，测试图像输入后启用配置。后端适配兼容的 Chat Completions 和 Responses API。模型通过同一套工具描述请求动作，切换模型后可以在任务时间线对照它们的选择。[模型客户端](./backend/src/so101/integrations/llm.py) · [工具定义](./backend/src/so101/agent/tools.py)

<a name="技术文档"></a>

## 技术文档

前端使用 Vue 3 和 TypeScript，通过 REST 和 WebSocket 与 FastAPI 通信。Three.js 显示关节姿态，云端 PostgreSQL 与对象存储（OSS/S3）保存多账号配置、示教动作、智能体会话、数采数据集与 ACT 策略模型。

- [系统架构与核心技术](./docs/系统架构与核心技术文档.md) 介绍运动学、舵机控制、相机推流和 VLM 工具调用。
- [产品设计与接口文档](./docs/产品设计与接口文档.md) 收录控制台操作流程、数据模型和 API 接口。
- 项目采用[木兰宽松许可证第 2 版](./LICENSE)。
