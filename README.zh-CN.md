# SO-101 VLM 机械臂控制台

[English](./README.md) · [简体中文](./README.zh-CN.md)

用自然语言给 SO-101 下达抓取任务，通过相机观察机械臂执行。你也可以在同一个网页控制台里手动示教、回放动作，或先在仿真中试跑。

[![SO-101 的夹爪下探，夹住桌面上的网球并将它提起](./docs/media/so101-tennis-ball.webp)](./docs/media/so101-tennis-ball.mp4?raw=1)

**SO-101 真机抓取网球** · [完整视频（21 秒，MP4）](./docs/media/so101-tennis-ball.mp4?raw=1)

[快速开始](#快速开始) · [硬件规格](#硬件规格与默认配置) · [控制台模块](#控制台功能模块) · [技术文档](#相关文档)

## 核心特性

- **低延迟总线控制**：直连 Feetech STS3215 串口总线（`1 Mbps`），支持 `Sync Write` 广播同步与 `0x38` 起始 8 字节块读，配合后台高频轮询线程与 WebSocket 实时遥测推送。
- **卸力示教与动作编排**：支持全轴卸力手掰示教、位姿录制、动作序列保存/覆盖/排序与调速回放。
- **3D 数字孪生与姿态校准**：基于 Three.js + `urdf-loader` 提供 25Hz 实时 3D 姿态仿真、多视角切换与六轴滑杆预览；支持 J1~J5 逐轴方向/零位校准及夹爪刻度映射（标定结果仅作用于 3D 显示，不影响 TCP 正解与下发指令）。
- **无冲突相机共享中心（CameraHub）**：基于 `gst-launch-1.0` 单流多路复用分发，彻底解决实时 MJPEG 预览推流与高帧抓拍之间的设备占用冲突。
- **精确运动学与重力补偿**：内置 SO-101 URDF 正逆运动学（FK / DLS-IK），支持外环重力静差补偿及车载底座安装下的负 Z 桌面下探（`Z ∈ [-160, 260] mm`）。
- **多模态视觉闭环智能体**：支持自然语言指令驱动、实时相机与 TCP 坐标监控、工具调用闭环、仿真试跑以及安全归位控制。

---

## 技术栈

| 层级 | 技术选型 |
|---|---|
| **后端框架** | Python 3.12 · FastAPI · Pydantic · SQLite (WAL) |
| **硬件与视频** | `pyserial` (Feetech STS3215) · GStreamer (`gst-launch-1.0`) |
| **前端框架** | Vue 3 · TypeScript · Vite · Vue Router · Ant Design Vue |
| **3D 可视化** | Three.js · `urdf-loader` |

---

## 硬件规格与默认配置

| 项目 | 规格 / 默认配置 |
|---|---|
| **机械臂本体** | SO-101（桌面或小车平台底座），6 个 Feetech STS3215 总线舵机（ID `1-6`） |
| **串口设备** | `/dev/ttyACM0` 或 `/dev/ttyUSB*`（支持自动检测与启动/运行期热重连） |
| **串口通信参数** | 波特率 `1000000`，协议帧头 `FF FF`，单次块读 `0x38` 起始 8 字节状态 |
| **夹爪行程** | `2850` tick（100% 全张）～ `1450` tick（0% 闭合），持物有效检测区 `[1535, 2730]` |
| **摄像头** | USB UVC 摄像头（`/dev/video*`），后端通过 GStreamer 采集并共享分发 |
| **工作空间高度** | 笛卡尔 `Z ∈ [-160, 260] mm`（兼容车载底座安装高度下的负 Z 桌面下探） |

---

## 快速开始

### 1. 安装依赖并构建前端

在仓库根目录运行以下命令，需要 Python 3.12、Node.js 24 和 npm。Linux 上使用相机推流还需要 GStreamer（`gst-launch-1.0`）。

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -e ./backend
npm --prefix frontend ci
npm --prefix frontend run build
```

### 2. 生产模式启动 / 停止

```bash
./shell/start.sh   # 清理旧 uvicorn 进程并在后台启动 FastAPI (:8000)，PID 写入 /tmp/robot_ljh.pid
./shell/stop.sh    # 停止后台 FastAPI 服务
```

- 后端日志路径：`/tmp/robot_ljh.log`
- 生产模式下 FastAPI 直接托管 `frontend/dist`，浏览器访问 `http://<主机IP>:8000`

### 3. 开发模式（前端热更新）

```bash
./shell/start.sh           # 确保后端已在 :8000 运行
./shell/start-frontend.sh  # 启动 Vite dev server (:5173)，自动将 /api 与 /ws 代理至 127.0.0.1:8000
```

开发模式浏览器访问 `http://localhost:5173`。

---

## 控制台功能模块

| 路由 | 页面名称 | 核心能力 |
|---|---|---|
| `/` | **示教** | 六轴实时位姿读写、全轴卸力手掰示教、动作序列保存 / 覆盖 / 排序与调速回放 |
| `/agent` | **智能体** | 实时相机 + TCP 坐标监控、固定安全归位、手动微调抽屉、自然语言视觉闭环与仿真试跑 |
| `/arm` | **机械臂** | 25Hz 实时 3D 姿态仿真、多视角取景、关节遥测与夹爪状态、冻结姿态与六轴滑杆预览、逐轴三维姿态校准 |
| `/camera` | **相机** | UVC 设备识别、分辨率 / 旋转角度切换、低延迟 MJPEG 预览与本地拍照导出 |
| `/settings` | **设置** | 机械臂串口管理、大模型接入配置 |

---

## 项目结构

```text
SO-101-VLM/
├── backend/
│   ├── database/
│   │   └── teach.db          # 统一 SQLite 数据库（WAL 模式：动作序列、配置与智能体会话日志）
│   ├── src/
│   │   └── so101/
│   │       ├── api/              # 应用工厂、路由、请求模型与异常映射
│   │       ├── services/         # 用例编排：示教回放、智能体生命周期、预设运动
│   │       ├── domain/           # 纯常量、值对象与标定数学
│   │       ├── repositories/     # SQLite 连接、迁移与仓储
│   │       ├── integrations/     # OpenAI 兼容 Chat Completions 客户端
│   │       ├── hardware/         # Feetech 串口驱动、运行时轮询与 CameraHub
│   │       ├── kinematics/       # 齐次变换、正逆运动学与夹爪映射
│   │       ├── motion/           # 闭环轨迹、夹爪控制、预设位姿与指令解析
│   │       ├── agent/            # VLM 提示词、工具定义、仿真臂、闭环 worker 与完成校验
│   │       ├── core/             # AppError 异常体系与横切守卫
│   │       ├── container.py      # 组合根：装配单例与服务
│   │       ├── config.py         # 部署期路径、默认值与旧版 settings.json 迁移
│   │       ├── main.py           # ASGI 入口
│   │       └── __main__.py       # python -m so101
│   ├── tests/
│   │   ├── unit/             # 运动学、协议与完成校验回归测试
│   │   └── integration/      # API 契约测试
│   └── pyproject.toml        # 依赖声明、ruff、mypy 与 pytest 配置
├── frontend/
│   ├── public/robot/         # SO-101 URDF 模型与三维资源
│   ├── src/
│   │   ├── components/       # AppHeader.vue、RobotLogo.vue、RobotViewer.vue
│   │   ├── composables/      # useLog.ts
│   │   ├── views/            # TeachView.vue、AgentView.vue、ArmView.vue、CameraView.vue、SettingsView.vue
│   │   ├── api.ts            # REST 请求与错误消息封装
│   │   ├── armCalibration.ts # 三维显示逐轴标定模型与舵机刻度映射
│   │   ├── joints.ts         # 1-6 号关节中文标签与中心点定义
│   │   ├── router.ts         # 前端路由
│   │   ├── servoError.ts     # 舵机硬件报警位解码
│   │   ├── styles.css        # 全局样式变量
│   │   └── types.ts          # 前后端类型接口定义
│   └── dist/                 # 前端生产构建产物
├── docs/
│   ├── 系统架构与核心技术文档.md
│   └── 产品设计与接口文档.md
├── shell/
│   ├── start.sh              # 启动后端服务
│   ├── start-frontend.sh     # 启动 Vite 开发服务器
│   └── stop.sh               # 停止后端服务
├── .toolchain/               # 本地 Node v24.22.3 工具链
└── .venv/                    # Python 3.12 运行环境
```

---

## 安全使用须知

1. **防回弹保护**：从释放扭矩（示教模式）退出恢复使能前，系统会先读取各轴实时位置并写入目标寄存器，防止机械臂突然甩回旧位置。
2. **示教绑定安全归位**：触发「安全归位」时使用示教页面保存的「初始位姿」（`home` 动作）。若当前末端 `Z < 35 mm`（含桌面或底盘下方负高度），先垂直抬升至安全净空（`≥ 55 mm`）再运动，避免扫撞；`home` 动作缺失时回退到内置安全位。
3. **堵转保护与急停**：运动轨迹全程以 `LEAD_TICKS = 240` 前瞻钳位，并在负载 `≥ 620` 或持续推动无位移时主动停机上报 `blocked`；控制台随时可点击红色 **「急停」** 立即冻结动作。
4. **物理故障恢复**：若舵机因机械卡阻触发过载或过热保护（接口返回 `502`/`409`），请先排除物理阻挡，再使用单舵机「恢复」功能或断电重启。

---

## 相关文档

| 文档 | 内容说明 |
|---|---|
| [系统架构与核心技术文档](./docs/系统架构与核心技术文档.md) | 运动学 FK / DLS-IK、外环重力补偿、串口零延迟收包、CameraHub 与 VLM 工具闭环技术详解 |
| [产品设计与接口文档](./docs/产品设计与接口文档.md) | 前端功能模块交互说明、SQLite 数据表结构与完整 REST / WebSocket API 手册 |
