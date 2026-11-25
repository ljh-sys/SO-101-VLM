# SO-101 具身智能机械臂产品落地文档

| 项目 | 内容 |
|------|------|
| 文档版本 | v0.3（二维平面两点对齐视觉伺服与大模型 2 字极简决策落地版） |
| 日期 | 2026-11-24 |
| 状态 | 正式技术实施方案稿 |
| 适用对象 | 算法、后端、前端、硬件、测试 |
| 关联代码 | `backend/`、`frontend/`、`shell/` |
| 统一存储 | `backend/database/teach.db` (SQLite 3, WAL 模式) |

---

## 1. 产品概述与核心哲学

### 1.1 核心思想：三维降维为二维平面的两点重合（视觉伺服对齐）

传统具身抓取常常陷入“单目相机难以精确估计三维深度”、“大模型空间尺寸计算幻觉严重”的技术泥潭。本项目采用**“两阶段解耦视觉伺服控制（Decoupled 2D Visual Servoing + Vertical Z-Feed）”**架构，从根本上重构抓取范式：

1. **三维观感降维为二维平面的两个点**：
   - **点 A（目标物品点）**：相机画面中识别出的待抓取物体物理中心；
   - **点 B（夹爪末端投影点）**：机械臂末端夹爪在相机视点二维平面上的投影中心；
   - **抓取前置条件**：将空间抓取转化为在平面直角坐标系中**“如何驱动机械臂使点 B 与点 A 快速重合”**。
2. **大模型纯粹作为视觉大脑，严禁进行任何数学计算**：
   - 大模型完全不做坐标换算、不估算毫米数值、不计算三角函数；
   - 大模型仅基于图像直觉，输出最纯粹的 **2 字原子指令**（如 `向前`、`向后`、`向左`、`向右`、`下探`、`闭爪`、`抬起`）；
   - 指令背后的具体位移物理变量（多少 mm）及关节脉冲，**100% 由本地控制器与运动学算法自动计算与安全限幅**。

### 1.2 四大技术支柱

```
┌────────────────────────────────────────────────────────────────────────┐
│ 支柱 1: 轴 5 恒定锁止 + 轴 4 动态补偿 ──> 夹爪全程保持绝对竖直向下       │
├────────────────────────────────────────────────────────────────────────┤
│ 支柱 2: 设置页示教巡航高度 Z_cruise ──> 指令一触发即降到固定高度巡航    │
├────────────────────────────────────────────────────────────────────────┤
│ 支柱 3: 相机平面两点重合伺服 ──> 大模型 2 字指令驱动夹爪在平面逼近目标   │
├────────────────────────────────────────────────────────────────────────┤
│ 支柱 4: 重合后下探、闭爪并拿起 ──> 垂直下潜至 Z_grasp，确认合抱后闭爪抬升│
└────────────────────────────────────────────────────────────────────────┘
```

---

## 2. 四大支柱机制深度设计

### 2.1 支柱 1：第五轴不动，第四轴动态补偿（末端恒定竖直向下）

* **第 5 轴（wrist_roll）**：绝对恒定锁死在标定中位 `2048 tick`，不参与任何摆动，保证夹爪开合朝向恒定，消除额外的旋转自由度干扰；
* **第 4 轴（wrist_flex）**：随着大臂（第 2 轴）和小臂（第 3 轴）的伸展与俯仰，由控制器在每一个控制周期内进行**闭式代数几何补偿**：
  $$\theta_{\text{wrist}} = -90^\circ - (\theta_{\text{shoulder}} - \theta_{\text{elbow}}) + \text{offset}_4$$
* **工程价值**：
  - 夹爪轴线恒与重力方向绝对平行，夹爪垂直向下投影点即为物理抓取落点；
  - 机械臂在平面平移巡航时，末端不发生任何俯仰倾斜，彻底杜绝侧撞物体或划伤桌面。

### 2.2 支柱 2：高度示教与自动响应（固定对齐巡航高度 $Z_{\text{cruise}}$）

为防止机械臂在平移寻找目标时因高度过低碰撞桌面障碍物，或因高度过高造成视角视差过大，系统引入**固定巡航平面机制**：

1. **设置页面一键示教**：
   - 在「设置」页面提供高度示教交互：
     - **巡航高度（$Z_{\text{cruise}}$）示教**：拖动机械臂末端至离桌面约 $5\sim 8\text{ cm}$ 的安全悬停高度，点击“保存为巡航高度”，系统自动记录并持久化至 SQLite `settings` 表的 `cruise_height_z`；
     - **抓取深度（$Z_{\text{grasp}}$）示教**：将机械臂下探至夹爪刚好能合抱物体的下潜位置，点击“保存为抓取深度”，写入 `grasp_height_z`。
2. **指令一发出立即自动响应**：
   - 任何来自前端或大模型的抓取任务指令一旦发出，机械臂**第一时间自动平滑下降到 $Z_{\text{cruise}}$ 固定高度**；
   - 随后所有的前后左右平移对准动作，均严格被约束在 $Z = Z_{\text{cruise}}$ 这一二维平面上执行。

### 2.3 支柱 3：二维平面对准伺服环（大模型 2 字指挥大脑）

站在侧面或底座摄像头的投影直角坐标系视角下，**完全不考虑高度维度**，专注于平面点对点重合：

* **大模型输入**：
  - 当前相机正向原始无畸变图像；
  - 提示词明确要求：“观察画面中的【点 A：目标物品】与【点 B：机械臂夹爪末端】。你的唯一任务是发出 2 字指令让点 B 靠近点 A 直至重合。”
* **大模型极简 2 字指令集合**：

| 2 字指令 | 大脑决策判断依据 | 底层控制器算法执行动作 |
|:---|:---|:---|
| **`向前`** | 点 B 在点 A 后方 | 在 $Z_{\text{cruise}}$ 平面上沿 $+X$ 平移固定微步（如 $15\text{ mm}$） |
| **`向后`** | 点 B 在点 A 前方 | 在 $Z_{\text{cruise}}$ 平面上沿 $-X$ 平移固定微步（如 $15\text{ mm}$） |
| **`向左`** | 点 B 在点 A 右侧 | 在 $Z_{\text{cruise}}$ 平面上沿 $+Y$ 平移固定微步（如 $15\text{ mm}$） |
| **`向右`** | 点 B 在点 A 左侧 | 在 $Z_{\text{cruise}}$ 平面上沿 $-Y$ 平移固定微步（如 $15\text{ mm}$） |
| **`重合`** | 点 B 与点 A 在平面投影完全重合 | 平移对准完成，允许进入下一阶段 |

* **闭环步进节拍**：
  大模型发出 2 字指令 $\to$ 控制器平滑移动 $15\text{ mm}$ $\to$ 重新抓取新图像 $\to$ 大模型判断相对偏差 $\to$ 重复逼近，直至判定“重合”。

### 2.4 支柱 4：下探、闭爪与拿起来（一气呵成的垂直抓取）

一旦两点在二维平面上重合，大模型与控制器执行确定性抓取闭环：

```mermaid
sequenceDiagram
    participant LLM as 大模型 (视觉大脑)
    participant Ctrl as 后端控制器 (算法引擎)
    participant Arm as 机械臂 (执行本体)

    Note over LLM,Arm: 1. 平面两点重合确认完毕
    LLM->>Ctrl: 下发 2 字指令: "下探"
    Ctrl->>Arm: 张开夹爪 (1890 tick)
    Ctrl->>Arm: 保持 X, Y 不变，沿垂直 Z 轴笔直降至示教抓取高度 Z_grasp
    Ctrl-->>LLM: 回传下探到位的实时照片
    Note over LLM: 2. 大模型看图核验: 夹爪是否已将物体包抱在内？
    LLM->>Ctrl: 确认到位，下发 2 字指令: "闭爪"
    Ctrl->>Arm: 闭合末端夹爪至抓紧阈值 (2700 tick)
    Ctrl->>Arm: 保持夹紧，沿垂直 Z 轴向上提升 50mm (拿起来)
    Ctrl-->>LLM: 机械臂稳定到位
    LLM->>Ctrl: 下发 2 字指令: "完成"
```

---

## 3. 全系统 SQLite 统一数据存储架构

系统彻底遵循“数据全量收拢至 SQLite”的原则，所有运行状态、示教动作、高度基准、大模型多轮指令交互日志全部存入 `backend/database/teach.db`（配置 WAL 模式）。

### 3.1 核心表结构定义（DDL）

```sql
-- 1. 示教动作主表
CREATE TABLE IF NOT EXISTS actions (
    id          TEXT PRIMARY KEY,
    name        TEXT NOT NULL,
    locked      INTEGER NOT NULL DEFAULT 0 CHECK (locked IN (0, 1)),
    duration_ms INTEGER NOT NULL DEFAULT 1200,
    sort_order  INTEGER NOT NULL DEFAULT 0,
    created_at  DATETIME NOT NULL DEFAULT (datetime('now', 'localtime'))
);

-- 2. 示教关节位置表
CREATE TABLE IF NOT EXISTS action_positions (
    action_id TEXT NOT NULL REFERENCES actions(id) ON DELETE CASCADE,
    servo_id  INTEGER NOT NULL,
    position  INTEGER NOT NULL CHECK (position BETWEEN 0 AND 4095),
    PRIMARY KEY (action_id, servo_id)
);

-- 3. 全局配置与示教高度基准表
CREATE TABLE IF NOT EXISTS settings (
    key        TEXT PRIMARY KEY,                   -- 键名 (如 'cruise_height_z', 'grasp_height_z')
    value      TEXT NOT NULL,                      -- 键值 (字符串/数值)
    updated_at DATETIME NOT NULL DEFAULT (datetime('now', 'localtime'))
);

-- 4. 智能体任务会话主表
CREATE TABLE IF NOT EXISTS agent_sessions (
    id           TEXT PRIMARY KEY,                 -- 会话 ID (uuid)
    instruction  TEXT NOT NULL,                    -- 任务自然语言描述 (如 "抓取前方网球")
    model_name   TEXT NOT NULL,                    -- 执行大模型
    status       TEXT NOT NULL DEFAULT 'running' CHECK (status IN ('running', 'success', 'failed', 'aborted')),
    total_steps  INTEGER NOT NULL DEFAULT 0,       -- 迭代步数
    started_at   DATETIME NOT NULL DEFAULT (datetime('now', 'localtime')),
    ended_at     DATETIME
);

-- 5. 智能体单步 2 字指令与闭环日志表
CREATE TABLE IF NOT EXISTS agent_steps (
    id             INTEGER PRIMARY KEY AUTOINCREMENT,
    session_id     TEXT NOT NULL REFERENCES agent_sessions(id) ON DELETE CASCADE,
    step_index     INTEGER NOT NULL,
    command_2word  TEXT NOT NULL,                  -- 大模型发出的 2 字指令 (如 '向右', '向前', '下探', '闭爪')
    step_value_mm  REAL NOT NULL DEFAULT 0.0,      -- 算法计算并下发的物理位移 (mm)
    thought        TEXT,                           -- 大模型视觉观察与直觉思考
    tcp_x          REAL NOT NULL,                  -- 执行后 TCP X 坐标
    tcp_y          REAL NOT NULL,                  -- 执行后 TCP Y 坐标
    tcp_z          REAL NOT NULL,                  -- 执行后 TCP Z 坐标
    latency_ms     INTEGER NOT NULL DEFAULT 0,     -- 单步耗时
    created_at     DATETIME NOT NULL DEFAULT (datetime('now', 'localtime'))
);
CREATE INDEX IF NOT EXISTS idx_agent_steps_session ON agent_steps(session_id);
```

### 3.2 高度示教参数在 `settings` 表中的存储规范

| 配置键 | 默认值 | 作用描述 |
|:---|:---|:---|
| `cruise_height_z` | `65.0` | **对齐巡航高度（mm）**：机械臂发出指令后第一时间下降到的平面对齐高度 |
| `grasp_height_z` | `5.0` | **抓取深度高度（mm）**：下探指令触发后垂直降至的桌面抓取接触高度 |
| `step_metric_mm` | `15.0` | **单步平移基准位移（mm）**：大模型每发出一次平移指令时控制器的执行步长 |

---

## 4. 软件系统页面与交互架构

前端彻底优化为 4 个清晰聚焦的核心模块，移除冗余的手眼标定界面：

```text
┌────────────────────────────────────────────────────────────────────────┐
│                        SO-101 Web 控制台导航                           │
├───────────────────┬───────────────────┬────────────────┬───────────────┤
│    示教系统 (/)   │  智能体 (/agent)  │ 相机 (/camera) │ 设置 (/settings)│
└───────────────────┴───────────────────┴────────────────┴───────────────┘
```

1. **示教系统 (`/`)**：
   - 机械臂 6 轴实时编码器点位与力矩管理；
   - 动作序列录制、重命名、单动作执行、多动作顺序循环回放与速度平滑调节。
2. **智能体控制中心 (`/agent`)**（核心业务页）：
   - **左栏视觉与位姿监控**：
     - 实时 0° 俯视视点视频流；
     - 当前末端 TCP 空间坐标（$X, Y, Z\text{ mm}$）与夹爪开合状态指示；
     - 米制单步微调点动板（向前、向后、向左、向右、向上、向下、张爪、闭爪）。
   - **右栏大模型自主决策面板**：
     - 快捷任务指令标签（“抓取前方网球”、“对准小球下探”、“闭爪抬起”）；
     - 自然语言任务输入与一键“视觉推理与抓取执行”；
     - 大模型 2 字指令流可视化展示（如 `向右 15mm` $\to$ `向前 20mm` $\to$ `下探` $\to$ `闭爪` $\to$ `抬起`）；
     - 大模型空间直觉思考链（Thought）与目标识别结果。
3. **相机预览 (`/camera`)**：
   - 多分辨率切换（640x480 / 1280x720）、画面旋转（0°/90°/180°/270°）、即时拍照抓图。
4. **系统设置 (`/settings`)**：
   - 串口端口（`/dev/ttyArm`）与波特率设置；
   - **【高度示教卡片】**：一键拖动示教记录巡航高度 $Z_{\text{cruise}}$ 与抓取深度 $Z_{\text{grasp}}$；
   - 大模型接入配置（厂商、模型名、Base URL、API Key、System Prompt）。

---

## 5. 关键安全机制与异常兜底

1. **全局软件急停**：
   - 所有页面右上角设置显著的红按键“软件急停”，调用 `POST /api/agent/stop`，在 $< 50\text{ ms}$ 内清空运动队列并广播释放力矩；
2. **物理空间硬性安全包络（Bounding Box）**：
   - 控制器在解析执行平移或下探指令前，严格校验目标笛卡尔空间范围：
     $$80\text{ mm} \le X \le 290\text{ mm}, \quad |Y| \le 180\text{ mm}, \quad -50\text{ mm} \le Z \le 350\text{ mm}$$
   - 任何超出范围的移动指令立即在底层被拦截并回传告警，防止机械臂冲击桌面或超出臂展物理死区；
3. **防回弹保护逻辑**：
   - 任何由释放力矩恢复为使能力矩的操作前，**必须先读取当前物理实际位置并写为目标位置**，杜绝突然回弹打手。

---

## 6. 附录：架构决策记录 (ADR)

| 编号 | 决策项 | 选定方案 | 核心理由 |
|:---|:---|:---|:---|
| **ADR-01** | 抓取控制范式 | **二维平面对齐视觉伺服 + 垂直下探** | 避开单目深度测量缺陷，将空间问题降维为两点重合。 |
| **ADR-02** | 大模型分工 | **充当纯视觉大脑，仅输出 2 字指令** | 大模型不擅长高精度数值运算，纯 2 字指令零幻觉、推理极快。 |
| **ADR-03** | 姿态保持机制 | **第 5 轴锁止 + 第 4 轴闭式动态补偿** | 全程保证末端绝对垂直向下，平移巡航不产生夹爪俯仰倾斜。 |
| **ADR-04** | 高度控制策略 | **设置页面示教固定巡航高度 Z_cruise** | 指令发出自动下降巡航，既防止碰撞桌面，又减小视觉对准视差。 |
| **ADR-05** | 全系统持久化 | **全量收拢至 SQLite teach.db** | 彻底去除散落外部 JSON，事务化保障配置、示教与日志完整性。 |
