<h1 align="center">SO-101 VLM</h1>

<p align="center"><strong>SO-101 具身视觉控制台</strong></p>
<p align="center">
  <a href="./README.md">English</a> · <strong>简体中文</strong><br>
  <a href="#任务演示">任务演示</a> · <a href="#快速开始">快速开始</a> · <a href="#控制台指南">控制台指南</a> · <a href="#技术文档">技术文档</a>
</p>

在浏览器里连接 SO-101 真机，可以用手引导机械臂录制动作，也可以用自然语言下达抓取任务。智能体根据腕部相机画面选择动作，每一步的图像、工具调用和执行结果都能在页面上对照查看。

<p align="center">
  <a href="./docs/media/so101-console-home-light.png"><img src="./docs/media/so101-console-home-light.png" width="1100" alt="真机已连接的 SO-101 主页。左栏显示末端坐标和六个关节的遥测，中间显示机械臂的三维姿态，右栏示教序列中有一条初始位姿。"></a>
</p>

主页把 J1–J6 的角度、温度和电压列在三维模型旁，左上角显示末端坐标和夹爪刻度。要记录动作，进入「示教模式」，用手引导机械臂到目标位姿，点右侧 **＋** 加入序列。退出示教模式后，可调节速度、间隔和循环次数，再回放整段动作。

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
