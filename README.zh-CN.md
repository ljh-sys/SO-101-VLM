<h1 align="center">SO-101 VLM</h1>

<p align="center"><strong>面向 SO-101 机械臂的视觉语言控制台</strong></p>
<p align="center">
  <a href="./README.md">English</a> · <strong>简体中文</strong><br>
  <a href="#任务演示">任务演示</a> · <a href="#快速开始">快速开始</a> · <a href="#控制台指南">控制台指南</a> · <a href="#技术文档">技术文档</a>
</p>

用自然语言给机械臂下达任务，在网页里查看模型看到的画面、选择的工具和机械臂的执行过程。同一个控制台也支持手动示教、动作回放，以及在 MuJoCo 中试跑抓取。

## 任务演示

### 桌面网球抓取

两段实拍记录了 SO-101 在不同模型控制下夹住网球、将球提离桌面的过程。点击动图可查看完整录像。`deepseek-flash` 的录像还拍到了智能体的执行记录，可以对照工具调用和随后的真机动作。

| API 模型 ID | 真机预览 | 完整录像 |
|---|:---:|---|
| `gpt-6.2-astra` | <a href="./docs/media/so101-tennis-ball.mp4?raw=1"><img src="./docs/media/so101-tennis-ball.webp" width="300" alt="gpt-6.2-astra 控制 SO-101 夹住网球并将球提离桌面"></a> | [观看 · 21 秒](./docs/media/so101-tennis-ball.mp4?raw=1) |
| `deepseek-flash` | <a href="./docs/media/tennis-ball-deepseek-flash.mp4?raw=1"><img src="./docs/media/tennis-ball-deepseek-flash.webp" width="300" alt="deepseek-flash 控制 SO-101 夹住网球并将球提离桌面"></a> | [观看 · 23 秒](./docs/media/tennis-ball-deepseek-flash.mp4?raw=1) |

## 控制台主页

<p align="center">
  <a href="./docs/media/so101-console-home.png"><img src="./docs/media/so101-console-home.png" width="960" alt="SO-101 控制台主页，左侧是末端位姿和关节读数，中间是三维机械臂，右侧是已记录的示教动作序列"></a>
</p>

主页把关节读数和三维机械臂放在同一视图里，方便对照实机姿态。右侧可记录当前位姿，再按设定速度回放整段动作。

## 快速开始

第一次使用，可以先跑 **MuJoCo 抓球入杯演示**。机械臂、网球和纸杯都在本地仿真环境里，接入真机和配置视觉语言模型（VLM）之前就能体验。

**1. 安装依赖并构建前端。** 在 Linux 上准备 Python 3.12、Node.js 24 和 npm。仿真默认通过 EGL 进行离屏渲染。

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
python3.12 -m venv .venv
.venv/bin/python -m pip install -e ./backend
npm --prefix frontend ci
npm --prefix frontend run build
```

**2. 启动控制台。** 在仓库根目录运行以下命令。结束时在同一终端按 Ctrl+C 即可停止服务。

```bash
.venv/bin/python -m uvicorn so101.main:app --host 127.0.0.1 --port 8000
```

**3. 试跑一次抓取。** 打开 `http://127.0.0.1:8000/sim`，点击 **运行抓球入杯**。全局视角适合观察机械臂的运动轨迹，腕部视角能看到夹爪如何靠近球。点击 **随机球位重抓** 可以换一个起点。

<details>
<summary>后台服务与前端开发</summary>

需要后台运行时，执行 `./shell/start.sh`。日志位于 `/tmp/robot_ljh.log`，进程号保存在 `/tmp/robot_ljh.pid`。执行 `./shell/stop.sh` 可停止服务。

开发前端时，保持后端在 8000 端口运行，另开终端执行 `npm --prefix frontend run dev`，再打开 `http://localhost:5173`。Vite 会把 API 和 WebSocket 请求转发给后端。

</details>

## 控制台指南

| 想做什么 | 页面 | 操作 |
|---|---|---|
| 体验物理仿真 | 仿真 · `/sim` | 从全局和腕部两个视角观察同一次抓取，同时查看夹爪开度和末端位姿。 |
| 用自然语言下达任务 | 设置 · `/settings` → 智能体 · `/agent` | 保存模型、接口地址和密钥。输入任务，勾选 **MuJoCo 仿真试跑**，观察每一步的相机画面和工具调用。 |
| 录制并回放动作 | 主页 · `/` | 释放扭矩，用手引导机械臂，逐个记录位姿，再按设定速度回放整段动作。 |
| 检查关节与相机 | 主页 · `/` 和相机 · `/camera` | 对照 Three.js 模型和关节读数，确认相机方向，截取参考帧。 |
| 校准桌面抓取 | 手眼标定 · `/calibration` → 抓球精校 · `/grasp-calib` | 将图像中的靶点与桌面实测坐标配对，再调整夹取网球的高度和偏移量。 |

## 真机接入

SO-101 包含五个定位关节和一个主动夹爪。后端以 1 Mbps 通过串口总线驱动六个 Feetech STS3215 舵机。Linux 下使用实物相机时，接入 UVC 摄像头并安装包含 `gst-launch-1.0` 的 GStreamer。

首次上机时，在**设置**里选择串口，在**相机**页确认画面，再在**主页**记录周围有足够空间的初始位姿。清空运动范围后，先低速回放。运动过程中可以使用控制台的急停按钮。

## 技术文档

前端使用 Vue 3 和 TypeScript，通过 REST 和 WebSocket 与 FastAPI 通信。Three.js 显示关节姿态，MuJoCo 运行物理仿真。示教动作、配置与智能体会话保存在本地 SQLite 数据库 `backend/database/teach.db`。

- [系统架构与核心技术](./docs/系统架构与核心技术文档.md) 介绍运动学、舵机控制、相机推流和 VLM 工具调用。
- [产品设计与接口文档](./docs/产品设计与接口文档.md) 收录控制台操作流程、数据模型和 API 接口。
- 项目采用[木兰宽松许可证第 2 版](./LICENSE)。仓库中附带的 MuJoCo 机械臂模型另有[来源及许可说明](./backend/src/so101/assets/so101/README.md)。
