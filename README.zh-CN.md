<div align="center">

<h1>SO-101 VLM</h1>
<p><a href="./README.md">English</a> · <strong>简体中文</strong></p>
<p><strong>用视觉语言模型控制桌面机械臂</strong></p>
<p><a href="#任务演示">真机演示</a> · <a href="#框架概览">框架概览</a> · <a href="#快速开始">快速开始</a> · <a href="#控制台指南">控制台指南</a></p>

<img src="./docs/media/so101-wrist-grasp-overview.webp" width="100%" alt="SO-101 把网球夹在杯口上方的示意图。右侧展示从腕部相机看去的球和杯口。">
<p><em>“把球放进杯子。”腕部相机让模型找到球和杯口，舵机反馈让控制器判断什么时候可以松爪。</em></p>

</div>

机械臂一夹起网球，球就可能挡住腕部相机里的杯口。SO-101 VLM 可以在空爪时记下杯口，抬升后复核球是否还在爪中，到杯口上方再用实测位置判断能否松爪。整套系统围绕这几个决定展开。视觉语言模型（VLM）每次选择一个工具，本地的 Agent harness 根据机械臂当前状态决定是否放行，运动控制器负责把这一步做完。

## 📚 目录

- **了解项目** · [项目能做什么](#项目能做什么) · [框架概览](#框架概览)
- **跟着任务看** · [抓球入杯的工作流](#抓球入杯的工作流) · [真机演示](#任务演示)
- **在本机运行** · [快速开始](#快速开始) · [控制台指南](#控制台指南) · [真机接入](#真机接入) · [技术文档](#技术文档)

## 项目能做什么

| 你想做什么 | 从哪里开始 |
|---|---|
| 让机械臂重复一段手把手教过的动作 | 在**主页**进入示教模式，用手引导机械臂，依次保存位姿，再设置回放速度和间隔。这条路径可以独立于模型运行。 |
| 用一句话发起视觉任务 | 在**智能体**页输入“把桌上的网球拿起来”。执行时可以逐步对照腕部画面、工具调用和动作结果。 |
| 让夹爪对准画面中的物体 | 在**标定**页，把腕部图像上的点与桌面的实测位置配对，再标定这台机械臂的夹爪行程和工具中心点。 |
| 更换相机或模型 | 在**设置**页选择腕部相机，启用支持图像输入的模型配置。切换模型后仍使用同一套本地运动工具。 |

## 框架概览

模型每轮只选一个工具。一次 `descend_and_pick` 调用可以包括下探、闭爪和抬升。每个关节要转到哪里、舵机实际走到哪里，由本地运动控制器在这次调用中处理。

```mermaid
flowchart TD
    O["腕部新画面、关节读数和最近步骤"] --> M["VLM 提出一次工具调用"]
    M --> H{"Harness 检查参数与任务状态"}
    H -->|允许运动| C["标定目标、逆运动学与舵机轨迹"]
    C -->|实测位姿与夹爪开度| O
    H -->|动作被拒绝| R["把原因交给下一轮决策"]
    R --> O
    H -->|请求结束| V{"记录的证据支持成功吗？"}
    V -->|支持| F["结束任务"]
    V -->|不足| R
```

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

## 抓球入杯的工作流

1. **趁视野清楚，同时找球和杯口。** 空爪到达标定扫描位后，模型可以在同一张 RGB 图上标出球心和杯口。后端可以保留原图，在杯口附近裁图精读坐标。即使抓球后腕部视野被挡住，仍可沿用抓取前看到的目标。[放置点精读](./backend/src/so101/agent/dispatch.py)
2. **从画面里的球心算到夹爪要去的位置。** 手眼标定把图像坐标映射到桌面，控制器再用估计的目标高度修正透视偏差。夹爪靠近球、闭合并抬升后，控制器重读夹爪编码器，检查球是否在抬升途中滑落。[像素映射](./backend/src/so101/domain/vision.py) · [抓取执行](./backend/src/so101/motion/calibrated_pick.py)
3. **到杯口后再决定松爪。** 在标定放置路径上，高位平移结束时检查一次实际水平位置，垂直下探后再检查一次。运动受阻或水平误差超过 25 mm 时，夹爪保持夹紧。服务端记录放置动作的结果，球最终落在哪里可以看下方真机录像。[放置到位检查](./backend/src/so101/motion/calibrated_pick.py)

## 任务演示

### 把小球放进杯子

SO-101 从桌面夹起黄色小球，移到红色杯子上方，松开夹爪让球落入杯中。下方动图截取了从抓取到松爪的片段。[观看完整录像（51 秒）](./docs/media/so101-ball-in-cup.mp4?raw=1)

<a href="./docs/media/so101-ball-in-cup.mp4?raw=1"><img src="./docs/media/so101-ball-in-cup.webp" width="480" alt="机械臂夹起桌上的黄色小球，把球放入红色杯子。"></a>

### 桌面网球抓取

两段实拍记录了 SO-101 在不同模型控制下夹住网球、将球提离桌面的过程。点击动图可查看完整录像。`deepseek-flash` 的录像还拍到了智能体的执行记录，可以对照工具调用和随后的真机动作。

| API 模型 ID | 真机预览 | 完整录像 |
|---|:---:|---|
| `gpt-6.2-astra` | <a href="./docs/media/so101-tennis-ball.mp4?raw=1"><img src="./docs/media/so101-tennis-ball.webp" width="300" alt="gpt-6.2-astra 控制 SO-101 夹住网球并将球提离桌面"></a> | [观看 · 21 秒](./docs/media/so101-tennis-ball.mp4?raw=1) |
| `deepseek-flash` | <a href="./docs/media/tennis-ball-deepseek-flash.mp4?raw=1"><img src="./docs/media/tennis-ball-deepseek-flash.webp" width="300" alt="deepseek-flash 控制 SO-101 夹住网球并将球提离桌面"></a> | [观看 · 23 秒](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

## 快速开始

**1. 安装依赖并构建前端。** 在 Linux 上准备 Python 3.12、Node.js 24 和 npm。

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
python3.12 -m venv .venv
.venv/bin/python -m pip install -e ./backend websockets
npm --prefix frontend ci
npm --prefix frontend run build
```

**2. 启动控制台。** 在仓库根目录运行以下命令。结束时在同一终端按 Ctrl+C 即可停止服务。

```bash
.venv/bin/python -m uvicorn so101.main:app --host 127.0.0.1 --port 8000
```

**3. 连接真机。** 浏览器打开 `http://127.0.0.1:8000`，在 **设置 → 机械臂串口** 中选择设备并点击「连接」。回到主页，确认右上角显示「真机已连接」，左栏能读到六个关节。使用视觉抓取前，在 **设置 → 腕部相机** 选择彩色画面，在 **设置 → 大模型接入** 添加并启用模型配置。

<details>
<summary>后台服务与前端开发</summary>

需要后台运行时，执行 `./shell/start.sh`。日志位于 `/tmp/robot_ljh.log`，进程号保存在 `/tmp/robot_ljh.pid`。执行 `./shell/stop.sh` 可停止服务。

开发前端时，保持后端在 8000 端口运行，另开终端执行 `npm --prefix frontend run dev`，再打开 `http://localhost:5173`。Vite 会把 API 和 WebSocket 请求转发给后端。

</details>

## 控制台指南

### 主页 · `/`

<p align="center">
  <a href="./docs/media/so101-console-home-light.png"><img src="./docs/media/so101-console-home-light.png" width="1100" alt="真机已连接的 SO-101 主页。左栏显示末端坐标和六个关节的遥测，中间显示机械臂的三维姿态，右栏示教序列中有一条初始位姿。"></a>
</p>

主页把 J1–J6 的角度、温度和电压列在三维模型旁，左上角显示末端坐标和夹爪刻度。要记录动作，进入「示教模式」，用手引导机械臂到目标位姿，点右侧 **＋** 加入序列。退出示教模式后，可调节速度、间隔和循环次数，再回放整段动作。

### 智能体 · `/agent`

先看左侧腕部画面，确认目标在视野里。点击「把桌上的小球放到杯子里」可以填入示例指令，按 Enter 发送。每次对话执行一个任务。要复盘某次抓取，点左侧「最近记录」，即可逐步对照当时的图像、工具调用和执行结果。

<p align="center">
  <a href="./docs/media/so101-console-agent.png"><img src="./docs/media/so101-console-agent.png" width="1100" alt="智能体页面。左侧腕部画面中有网球和红、黄方块，下方列出最近任务；右侧可选择示例指令或输入任务。"></a>
</p>

### 标定 · `/calibration`

「手眼标定」用 P1–P4 建立图像与桌面坐标的对应关系，再用 P0 检验。图中这套标定已锁定生效，桌面高度为 −5.08 mm，拟合误差为 1.32 mm。「末端标定」用于校准夹爪行程和工具中心点（TCP）偏置。选中相应模块后，可在左下角导入或导出标定 JSON。

<p align="center">
  <a href="./docs/media/so101-console-calibration.png"><img src="./docs/media/so101-console-calibration.png" width="1100" alt="手眼标定完成页。腕部实时画面旁显示桌面高度和标定精度，左侧分别列出手眼标定和末端标定的完成状态。"></a>
</p>

### 设置 · `/settings`

在「机械臂串口」连接真机，在「腕部相机」选择设备、分辨率和旋转角度。使用 Intel RealSense D405 时，选择标有 **[RGB]** 的彩色接口。「大模型接入」支持保存多组配置、测试多模态连通性和切换模型；绿色的「当前使用」标记指明智能体将调用哪一组。

<p align="center">
  <a href="./docs/media/so101-console-settings.png"><img src="./docs/media/so101-console-settings.png" width="1100" alt="设置页的大模型接入列表。通义千问 Flash 标有“当前使用”，左栏还有机械臂串口和腕部相机入口。"></a>
</p>

## 真机接入

SO-101 包含五个定位关节和一个主动夹爪。后端以 1 Mbps 通过串口总线驱动六个 Feetech STS3215 舵机。Linux 下使用实物相机时，接入 UVC 摄像头并安装包含 `gst-launch-1.0` 的 GStreamer。

首次回放前，记录一个周围有足够空间的初始位姿，清空运动范围，从低速开始。运动过程中可使用页面右上角的「急停」。

## 技术文档

前端使用 Vue 3 和 TypeScript，通过 REST 和 WebSocket 与 FastAPI 通信。Three.js 显示关节姿态，示教动作、配置与智能体会话保存在本地 SQLite 数据库 `backend/database/teach.db`。

- [系统架构与核心技术](./docs/系统架构与核心技术文档.md) 介绍运动学、舵机控制、相机推流和 VLM 工具调用。
- [产品设计与接口文档](./docs/产品设计与接口文档.md) 收录控制台操作流程、数据模型和 API 接口。
- 项目采用[木兰宽松许可证第 2 版](./LICENSE)。
