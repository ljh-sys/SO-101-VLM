# SO-101 LLM驱动机械臂数据采集系统

Feetech SCS/STS 总线舵机的网页控制台。后端用 FastAPI + pyserial 直接操作串口,
前端为 Vue 3 + TypeScript + Vite 单页应用,使用 Ant Design Vue 组件库,
通过 WebSocket 实时显示状态。示教数据存于 SQLite。

## 硬件

| 项目 | 值 |
|------|-----|
| 串口 | `/dev/ttyUSB0`(CH340,已直通到虚拟机) |
| 波特率 | `1000000` |
| 舵机 ID | 1-6 |
| 协议 | Feetech SCS/STS,帧头 `FF FF` |

## 启动与停止

首次部署或前端改动后,先构建前端(需要 Node 20.19+):

```bash
cd ~/robot_ljh/frontend
../.toolchain/node-v24.22.3-linux-x64/bin/npm install   # 仅首次
../.toolchain/node-v24.22.3-linux-x64/bin/npm run build
```

启动与停止服务:

```bash
cd ~/robot_ljh
./shell/start.sh    # 后台启动服务
./shell/stop.sh     # 停止后台服务
```

`shell/start.sh` 会自动结束旧进程并在后台启动, PID 记录在 `/tmp/robot_ljh.pid`, 日志写到 `/tmp/robot_ljh.log`。

浏览器打开 `http://192.168.159.100:8000`。

## 前端开发

```bash
cd ~/robot_ljh/frontend
../.toolchain/node-v24.22.3-linux-x64/bin/npm run dev
```

打开 `http://192.168.159.100:5173`。Vite dev server 会把 `/api` 与 `/ws` 代理到
`127.0.0.1:8000`,需要后端同时运行。生产模式由 FastAPI 直接托管 `frontend/dist`。

`npm run build` 会先执行 `vue-tsc --noEmit` 类型检查,再构建;单独检查类型可运行
`npm run typecheck`。Vue 单文件组件统一按 template、TypeScript、scoped CSS 的顺序组织。

## 页面

### 示教系统 `/`

- **串口管理**: 自动扫描检测可用串口设备,一键连接/断开
- **实时位姿**: 实时刷新各关节（基座旋转、大臂俯仰、小臂屈伸、手腕俯仰、手腕翻转、末端夹爪）位置
- **示教模式开关**: 开启后释放全部舵机力矩,机械臂可直接用手摆位;退出后恢复力矩
- **动作序列管理**:
  - 记录当前位姿
  - 一键执行指定动作（同步指令毫秒级响应）
  - 用当前姿态快捷覆盖更新
  - 动作重命名与删除
- **播放与速度控制**:
  - 运行速度平滑调节（1%~100%）,松手即生效
  - 动作间隔(ms)与循环播放控制、播放进度展示

## API

### 串口与舵机

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/api/status` | 连接状态、ID 列表、全部舵机状态 |
| POST | `/api/connect` | `{"port": "/dev/ttyUSB0", "baud": 1000000}` |
| POST | `/api/disconnect` | 关闭串口 |
| POST | `/api/scan` | `{"first": 1, "last": 20}` 扫描 |
| POST | `/api/servo/{id}/goal` | `{"position": 2048}` 设置目标位置 |
| POST | `/api/servo/{id}/torque` | `{"enable": true}` 使能/松开力矩;使能前先读取当前位置作为目标 |
| POST | `/api/servo/{id}/recover` | 释放力矩并尝试清除过载保护;成功后保持释放 |
| POST | `/api/teach_mode` | `{"enable": true}` 进入/退出示教模式(全部舵机力矩联动) |
| WS | `/ws` | 每 0.3 秒推送状态快照 |

### 示教

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/api/teach` | 动作列表 |
| POST | `/api/teach` | `{"name": "抓取预备位"}` 记录当前位姿 |
| PUT | `/api/teach/{id}` | 改名或覆盖位置 |
| DELETE | `/api/teach/{id}` | 删除(初始位姿返回 403) |
| POST | `/api/teach/{id}/capture` | 用当前位姿覆盖该动作 |
| POST | `/api/teach/{id}/goto` | 执行单个动作 |
| POST | `/api/teach/play` | `{"interval_ms": 1200, "loops": 1}` 顺序播放 |
| POST | `/api/teach/stop` | 停止播放 |
| GET | `/api/teach/play/status` | 播放进度 |

### 设置

| 方法 | 路径 | 说明 |
|------|------|------|
| GET | `/api/settings` | 当前速度百分比与 Goal_Velocity 原始值 |
| POST | `/api/settings` | `{"speed_percent": 50}` 保存并应用 |

## 数据库

文件:`~/robot_ljh/backend/database/teach.db`(SQLite,WAL 模式)

```sql
CREATE TABLE actions (
    id          TEXT PRIMARY KEY,
    name        TEXT NOT NULL,
    locked      INTEGER NOT NULL DEFAULT 0 CHECK (locked IN (0, 1)),
    duration_ms INTEGER NOT NULL DEFAULT 1200,
    sort_order  INTEGER NOT NULL DEFAULT 0
);

CREATE TABLE action_positions (
    action_id TEXT NOT NULL REFERENCES actions(id) ON DELETE CASCADE,
    servo_id  INTEGER NOT NULL,
    position  INTEGER NOT NULL CHECK (position BETWEEN 0 AND 4095),
    PRIMARY KEY (action_id, servo_id)
);
```

初始位姿以 `id = 'home'`、`locked = 1` 存在,首次访问时自动创建(位置默认 2048)。
删除动作时 `action_positions` 通过外键级联删除。

## 应用配置

所有运行配置保存在 `backend/database/teach.db` 的 `settings` 表中(键值对),不再使用 JSON 配置文件。

| 配置键 | 说明 |
|--------|------|
| `speed_percent` | 舵机运行速度百分比 |
| `serial_port`、`serial_baud` | 机械臂串口与波特率 |
| `camera_device`、`camera_resolution`、`camera_rotation` | 相机设备、分辨率与旋转 |
| `llm_provider`、`llm_model`、`llm_base_url`、`llm_api_key` 等 | 大模型配置 |

```sql
CREATE TABLE IF NOT EXISTS settings (
    key   TEXT PRIMARY KEY,
    value TEXT NOT NULL
);
```

旧版 `backend/settings.json` 会在启动时自动迁移到 SQLite,并重命名为
`settings.json.migrated`,不会再次读取。LLM API Key 以明文存储在数据库中,
需要限制数据库文件的访问权限。

## 寄存器表(0x05-0x42 已实测)

| 地址 | 名称 | 长度 |
|------|------|------|
| 0x05 | ID | 1 |
| 0x06 | 波特率 | 1 |
| 0x28 | Torque_Enable | 1 |
| 0x29 | Acceleration | 1 |
| 0x2A | Goal_Position | 2 |
| 0x2E | Goal_Velocity | 2 |
| 0x38 | Present_Position | 2 |
| 0x3A | Present_Speed | 2 |
| 0x3C | Present_Load | 2 |
| 0x3E | Present_Voltage | 1 |
| 0x3F | Present_Temperature | 1 |
| 0x42 | Moving | 1 |

位置范围 0-4095,中位 2048。电压单位为 0.1 V,温度单位为摄氏度。
反馈数据用一次块读 `0x38` 起 8 字节获取位置、速度、负载、电压、温度。
`0x2E Goal_Velocity` 的地址与取值语义依据 Feetech STS 控制表及 SDK 定义:
`0` 表示不限速,`1-4095` 为每秒步数上限;该寄存器未单独做实测验证。

## 安全提示

- 下发目标位置前,舵机必须处于使能状态(`Torque_Enable = 1`),示教执行时会自动使能
- 执行或播放前会校验动作涉及的全部舵机是否在扫描结果中,有缺失时返回 409 并拒绝执行,
  避免有关节无响应时其余关节仍按动作移动
- 舵机返回过载、过热等状态错误时接口返回 502,应先排除机械卡阻与供电问题
- 页面「恢复故障」会释放故障舵机力矩并尝试清除保护;若仍报错,需要断电重启
- 使能舵机前会自动把当前位置写为目标,避免恢复到旧目标时突然回弹
- 播放前确认动作顺序和间隔,机械臂有负载或接近限位时不要播放
- 位置超出机械结构允许范围会导致堵转、电流升高、长时间过热
- 断电前先松开力矩,避免恢复供电时突然回位

## 目录结构

```
robot_ljh/
├── backend/
│   ├── database/
│   │   └── teach.db     # 示教动作与应用配置(SQLite, WAL)
│   ├── main.py          # FastAPI 服务、串口管理、REST + WebSocket、托管前端
│   ├── servo_bus.py     # 串口协议:帧构建、Sync Write、校验、读写
│   └── teach.py         # 示教与配置:SQLite 存储、CRUD、播放线程
├── frontend/
│   ├── src/
│   │   ├── components/  # AppHeader.vue、RobotLogo.vue
│   │   ├── composables/ # useLog.ts
│   │   ├── views/       # TeachView.vue
│   │   ├── types.ts     # 接口与状态类型
│   │   ├── router.ts    # 路由
│   │   ├── api.ts       # fetch 封装
│   │   ├── joints.ts    # 关节映射与名称
│   │   ├── servoError.ts# 舵机状态错误解码
│   │   ├── main.ts      # 应用入口
│   │   └── styles.css   # 全局浅色主题
│   ├── dist/            # 构建产物,由 FastAPI 托管
│   ├── vite.config.ts   # dev server 代理
│   ├── tsconfig.json
│   └── package.json
├── shell/
│   ├── start.sh         # 后台启动服务
│   └── stop.sh          # 停止服务
├── .toolchain/          # 本地 Node 工具链(node-v24.22.3-linux-x64)
├── .venv/               # Python 虚拟环境
└── README.md
```
