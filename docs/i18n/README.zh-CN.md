<div align="center">

<h1>
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="../media/so101-vlm-logo-dark.png">
    <img src="../media/so101-vlm-logo.webp" width="360" alt="SO-101 VLM">
  </picture>
</h1>

<p><strong>用一句话让机械臂完成桌面任务，把真机动作采集成 LeRobot 示范数据。</strong></p>

<p><a href="../../README.md">English</a> · <a href="http://82.156.246.216:8010/"><strong>数据集 ↗</strong></a> · <a href="#block-stacking">回放</a> · <a href="#act-tennis-pick">ACT</a> · <a href="#快速开始">安装</a> · <a href="#技术文档">文档</a></p>

</div>

<a name="项目能做什么"></a>
<a name="任务演示"></a>

| 水果分拣 | 快递分拣 | 玩具收纳 |
|:---:|:---:|:---:|
| [![番茄已在粉色盘里，机械臂夹起香蕉放到橙色盘上。](../media/fruit-sorting.webp)](../media/fruit-sorting.mp4?raw=1) | [![机械臂把绿色和黄色小盒分别放到浅绿色盘和橙色盘上。](../media/parcel-sorting.webp)](../media/parcel-sorting.mp4?raw=1) | [![机械臂把胡萝卜玩具和粉色玩具依次放进收纳盒。](../media/toy-cleanup.webp)](../media/toy-cleanup.mp4?raw=1) |
| [播放 · 1:27](../media/fruit-sorting.mp4?raw=1) | [播放 · 1:25](../media/parcel-sorting.mp4?raw=1) | [播放 · 0:57](../media/toy-cleanup.mp4?raw=1) |

**SO-101 VLM** 把腕部相机、SO-101 真机和视觉语言模型（VLM）接入同一个浏览器控制台。模型根据最新画面和关节读数决定下一步，本地控制器驱动机械臂，采集器同步记录图像和实测状态。你也可以用手引导机械臂，保存一组位姿后回放。

上方动图节选自项目首页的「作业实拍」，经过加速。点击动图即可观看原速、无声的完整录像。

<a href="http://82.156.246.216:8010/"><img src="../media/dataset-portal.png" width="1100" alt="SO-101 VLM 数据集首页，三维机械臂夹起蓝色积木，页面下方显示 11 组数据集的采集统计。"></a>

*2026 年 12 月 25 日截图。11 组数据集共收录 3,046 条轨迹，原始时长 62.3 小时，其中有效动作 21.8 小时。* [查看最新数据](http://82.156.246.216:8010/)

<a name="block-stacking"></a>

## 一条真机轨迹是怎么采出来的？

> 把蓝色积木放到红色积木正上方。

左右两边是**同一次抓取的腕部录像**。左边还在等模型规划时，右边的夹爪已经对准了蓝色积木。采集器跳过模型思考和长时间静止的片段，保留夹取、抬升、放置和松爪的动作。

<p align="center">
  <img src="../media/block-stacking-compare.webp" width="774" alt="第 339 条积木堆叠轨迹的双轨回放。右侧处理后画面已经完成堆叠时，左侧原始画面还在靠近蓝色积木。">
  <br>
  <strong>第 339 条 · 3 倍速对照</strong> &nbsp; · &nbsp; <a href="../media/block-stacking-raw.mp4?raw=1">原始录像 · 20.6 秒</a> &nbsp; · &nbsp; <a href="../media/block-stacking-processed.mp4?raw=1">处理后录像 · 10.4 秒</a>
</p>

[数采截图](../media/so101-console-dataset.png)中「积木堆叠」的 **#339** 对应 LeRobot v2.1 的 `episode_000338.mp4`，因为文件编号从 0 开始。点击「回看原始」或「回看处理」检查抓取过程，运行「数据质检」后即可导出 **LeRobot v2.1 或 v3.0** 数据集。训练使用处理后的腕部画面，原始录像和全局视角实拍仅供回看。

<details>
<summary>查看数采界面与导出字段</summary>

[![积木堆叠数采界面，左侧是腕部相机，右侧逐条列出原始时长和处理后时长。](../media/so101-console-dataset.png)](../media/so101-console-dataset.png)

| 字段 | 训练时的含义 |
|---|---|
| `observation.images.wrist` | 腕部 RGB 图像，默认分辨率 640 × 480，目标采样率 30 Hz |
| `observation.state` | 五个关节的实测角度（°）和夹爪开度（%） |
| `action` | 下一步的关节位置和夹爪目标开度，抓紧物体时保留闭合指令 |

[采集器](../../backend/src/so101/dataset/recorder.py)会剔除失败、有效运动帧不足或图像损坏的轨迹。[质检报告](../../backend/src/so101/dataset/quality.py)会提示静止帧过多、采样间隔异常和夹爪开合幅度过小等问题。另见[状态与动作定义](../../backend/src/so101/dataset/schema.py)和 [v3.0 导出代码](../../backend/src/so101/dataset/export_v30.py)。

</details>

<a name="act-tennis-pick"></a>

## 用 VLM 采集的示范训练 ACT

我们用 VLM 智能体采集的 **50 条网球抓取轨迹**，离线训练了 ACT（Action Chunking Transformer）策略。部署到真机后，策略根据一帧腕部图像和当前关节状态预测未来 50 步动作。这次运行中，机械臂每段最多执行 25 步，随后重新观察并规划。

| [ACT 真机抓球 · 8.5 秒片段](../media/act-tennis-pick.mp4?raw=1) | [策略控制台 · 查看原图](../media/act-tennis-pick-console.png) |
|:---:|:---:|
| <a href="../media/act-tennis-pick.mp4?raw=1"><img src="../media/act-tennis-pick.webp" width="500" alt="训练好的策略驱动夹爪合拢，把网球提离桌面。"></a> | <a href="../media/act-tennis-pick-console.png"><img src="../media/act-tennis-pick-console.png" width="500" alt="策略页显示已稳定夹持，本次共执行 241 步。"></a> |

- **离线验证。** 在留出的 10 条验证轨迹上，`tennis_pick_act` 第 30,000 步检查点的归一化动作 L1 误差为 **0.1280**。
- **截图中的真机运行。** 机械臂在 **20.0 秒**内执行了 **241 步**，控制器检测到稳定持球后结束任务。共推理 10 个动作块，平均每块 **38 毫秒**。[策略执行代码](../../backend/src/so101/policy/runner.py)

<a name="cover-object-demo"></a>
<a name="抓球入杯的工作流"></a>

<details>
<summary>更多 VLM 真机演示 · 盖杯、投球入杯和两组网球抓取</summary>

| 用倒扣的杯子盖住物体 · 千问 3.8 Flash | 把小球放进杯子 |
|:---:|:---:|
| [![机械臂夹起倒扣的红杯，盖住桌上的白色物体。](../media/qwen3.8-flash-cover-object.webp)](../media/qwen3.8-flash-cover-object.mp4?raw=1) | [![机械臂将黄色小球移到红杯上方，松爪让球落入杯中。](../media/so101-ball-in-cup.webp)](../media/so101-ball-in-cup.mp4?raw=1) |
| [播放 · 0:57](../media/qwen3.8-flash-cover-object.mp4?raw=1) | [播放 · 0:51](../media/so101-ball-in-cup.mp4?raw=1) |

在[投球入杯的示例](../media/so101-wrist-grasp-overview.webp)里，智能体可以在球挡住镜头之前，用同一张扫描图定位球心和杯口。机械臂抬升后[检查夹持状态](../../backend/src/so101/motion/pick_primitives.py)，松爪前再[核对实际到达的位置](../../backend/src/so101/motion/place_primitives.py)。

| 网球抓取 · `gpt-6.2-astra` | 网球抓取 · `deepseek-flash` |
|:---:|:---:|
| [![全局视角下的网球抓取。](../media/so101-tennis-ball.webp)](../media/so101-tennis-ball.mp4?raw=1) | [![画面同时拍到机械臂和智能体的抓取记录。](../media/tennis-ball-deepseek-flash.webp)](../media/tennis-ball-deepseek-flash.mp4?raw=1) |
| [播放 · 0:21](../media/so101-tennis-ball.mp4?raw=1) | [播放 · 0:23](../media/tennis-ball-deepseek-flash.mp4?raw=1) |

</details>

<a name="快速开始"></a>

## 快速开始

查看录像可直接打开[公开数据集首页](http://82.156.246.216:8010/)。以下步骤在 **8000 端口**启动本地机械臂控制台。

### 1. 在 Linux 上安装

准备 Python 3.12+、Node.js（推荐 24）和 npm。如果需要在本地运行 ACT 推理，将最后一行换成 `./shell/setup.sh --with-policy`。

```bash
git clone https://github.com/ljh-sys/SO-101-VLM.git
cd SO-101-VLM
./shell/setup.sh
```

[安装脚本](../../shell/setup.sh)会创建 `.venv`、构建 `frontend/dist` 并初始化 `.env`。请保留自动生成的 `SO101_AUTH_SECRET`，重启时继续使用。

### 2. 连接 PostgreSQL 16

已有数据库时，在根目录 `.env` 中填写 `SO101_DATABASE_URL` 即可。也可以用仓库里的 [Docker Compose 配置](../../deploy/docker-compose.postgres.yml)启动数据库。请将以下两处 `YOUR_PASSWORD` 换成同一个可直接用于 URL 的强密码。

```bash
POSTGRES_PASSWORD=YOUR_PASSWORD docker compose -f deploy/docker-compose.postgres.yml up -d
```

在 `.env` 中设置连接串。

```dotenv
SO101_DATABASE_URL=postgresql://so101_vlm:YOUR_PASSWORD@127.0.0.1:8432/so101_vlm
```

### 3. 启动并登录

当前版本[已关闭自助注册](../../backend/src/so101/api/routers/auth.py)。使用已有部署时，请管理员在「设置 → 账号管理」中创建设备账号。

<details>
<summary><strong>首次部署且数据库为空？展开查看首个管理员的创建方法。</strong></summary>

等待 PostgreSQL 就绪，确认 `SO101_DATABASE_URL` 指向新建数据库后，在项目根目录的交互式终端执行以下命令。首次连接会自动执行[数据库迁移](../../backend/src/so101/repositories/database.py)。

```bash
.venv/bin/python - <<'PY'
from getpass import getpass
from so101.repositories import user_repo

if user_repo.count():
    raise SystemExit("已有账号，请使用现有管理员账号。")
password = getpass("设置 admin 密码（6 至 128 个字符）：")
if password != getpass("再次输入密码："):
    raise SystemExit("两次密码不一致。")
user_repo.create_user(username="admin", password=password, is_admin=True)
PY
```

创建后用 `admin` 和刚才设置的密码登录。[账号管理实现](../../backend/src/so101/repositories/user_repo.py)

</details>

```bash
./shell/start.sh
```

打开[本地控制台](http://127.0.0.1:8000/)并登录。停止服务时执行 `./shell/stop.sh`。

<details>
<summary>查看日志、前台调试与前端开发</summary>

- 应用和服务日志分别位于 `/tmp/so101-vlm.log` 和 `/tmp/so101-vlm.log.uvicorn`，进程号保存在 `/tmp/so101-vlm.pid`。
- [启动脚本](../../shell/start.sh)会先停止匹配的 Uvicorn 和 GStreamer 进程。需要独立调试时可在前台运行 `.venv/bin/python -m uvicorn so101.main:app --app-dir backend/src --host 127.0.0.1 --port 8000`。
- 开发前端时，保持后端在 8000 端口运行，在另一终端执行 `npm --prefix frontend run dev`，打开 [localhost:5173](http://localhost:5173/)。[Vite](../../frontend/vite.config.ts) 会转发 API 与 WebSocket 请求。

</details>

<a name="控制台指南"></a>
<a name="真机接入"></a>
<a name="模型接入"></a>

## 接入机械臂并运行任务

SO-101 有五个定位关节和一个主动夹爪，通过 1 Mbps 串口总线驱动六个 Feetech STS3215 舵机。Linux 下使用 UVC 腕部相机时，请安装包含 `gst-launch-1.0` 的 GStreamer。

| [主页 · 手动示教](../media/so101-console-home-light.png) | [标定 · 手眼对齐](../media/so101-console-calibration.png) |
|:---:|:---:|
| [![三维机械臂、六轴遥测与已记录的初始位姿。](../media/so101-console-home-light.png)](../media/so101-console-home-light.png) | [![腕部画面右侧是手眼标定结果、下垂消零和点图精度验收。](../media/so101-console-calibration.png)](../media/so101-console-calibration.png) |
| **[智能体 · 逐步复盘](../media/so101-console-agent.png)** | **[数采 · 回看与导出](../media/so101-console-dataset.png)** |
| [![网球抓取过程中的腕部视野和逐步执行记录。](../media/so101-console-agent.png)](../media/so101-console-agent.png) | [![积木堆叠的轨迹列表，支持回看原始录像和处理后录像。](../media/so101-console-dataset.png)](../media/so101-console-dataset.png) |

1. **连接设备。** 在[设置](../media/so101-console-settings.png)（`/settings`）选择机械臂串口和腕部相机。RealSense D405 请选择 RGB 接口。在「大模型接入」配置支持图像输入的 [Chat Completions 或 Responses 服务](../../backend/src/so101/integrations/llm.py)，测试后启用。采集数据或上传策略前，在「云端存储」启用 OSS/S3。
2. **记录位姿。** 在主页（`/`）进入示教模式，用手引导机械臂到周围有足够空间的初始位姿，点右侧 **＋** 保存。执行自动操作前先退出示教模式。首次回放时清空运动范围，从低速开始。右上角可「急停」。
3. **完成标定。** 进入 `/calibration`，依次完成姿态校准、夹爪行程标定和手眼标定。将 [ChArUco 标定板](../calibration/so101_charuco_A4.pdf)按 A4 横向、100% 原尺寸打印，用于自动手眼标定。之后检查机身下垂消零，并在腕部画面点选位置验收精度。[五点标定纸](../calibration/so101_calibration_mat_A4.pdf)用于旧版流程。
4. **执行与复盘。** 在智能体页（`/agent`）试试「把桌上的小球放到杯子里」，逐步对照腕部图像、工具参数与实测结果。在数采页（`/dataset`）采集并导出示范，离线训练 ACT 后到策略页（`/policy`）加载模型。

<a name="框架概览"></a>
<a name="仓库结构"></a>

## 控制与数据流程

[![腕部观测驱动 VLM 调用工具，实测状态反馈至下一轮决策。采集的示范用于离线训练 ACT，再回到真机运行。](../media/framework-overview-zh.webp)](../media/framework-overview-zh.webp)

[Vue 与 Three.js 控制台](../../frontend/src/views/)通过 REST 和 WebSocket 与 [FastAPI](../../backend/src/so101/api/) 通信。[智能体](../../backend/src/so101/agent/)选择动作工具，本地[运动学求解器](../../backend/src/so101/kinematics/)与[运动控制器](../../backend/src/so101/motion/)将目标换算为舵机指令。下一轮决策会用到新的[硬件反馈](../../backend/src/so101/hardware/)。

<details>
<summary>如果模型给出无法执行的动作，系统会怎么处理？</summary>

- [观测模块](../../backend/src/so101/agent/observe.py)组合最新腕部图像、关节读数和最近几步的执行结果。
- [参数校验器](../../backend/src/so101/agent/harness.py)检查工具参数，[调度器](../../backend/src/so101/agent/dispatch.py)再看当前状态。例如，即使杯口坐标有效，空爪调用 `place_pixel` 也会被拦下。
- `LoopGuard` 检测重复调用和运动停滞。如果目标物体还没放下，[完成验收模块](../../backend/src/so101/agent/verifier.py)可以拒绝模型发出的 `done`。
- [无硬件闭环测试](../../backend/tests/unit/test_harness.py)展示了连续两次请求越界后如何恢复执行。

</details>

<a name="技术文档"></a>

## 技术文档

[文档中心](../README.md) · [系统架构与核心技术](../specs/系统架构与核心技术文档.md) · [产品设计与接口文档](../specs/产品设计与接口文档.md) · [木兰宽松许可证第 2 版](../../LICENSE)
