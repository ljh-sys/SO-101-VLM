<template>
  <AppHeader :connected="connected" :status-text="headerStatus" />

  <main class="home-workbench">
    <!-- 左侧固定检查器：末端坐标 + 关节遥测 / 姿态预览 -->
    <aside class="inspector-col left">
      <section class="inspector-section">
        <header class="sec-head">
          <span class="sec-title">末端坐标</span>
          <a-button
            size="small"
            type="text"
            shape="circle"
            class="flat-icon-btn"
            aria-label="展开或收起手动点动"
            :class="{ active: showManualJog }"
            @click="showManualJog = !showManualJog"
          >
            <template #icon><ControlOutlined /></template>
          </a-button>
        </header>

        <div class="pose-grid">
          <div class="pose-cell">
            <span class="pose-label">X</span>
            <span class="pose-val">{{ formatMm(tcp?.x_mm) }}<small>mm</small></span>
          </div>
          <div class="pose-cell">
            <span class="pose-label">Y</span>
            <span class="pose-val">{{ formatMm(tcp?.y_mm) }}<small>mm</small></span>
          </div>
          <div class="pose-cell">
            <span class="pose-label">Z</span>
            <span class="pose-val">{{ formatMm(tcp?.z_mm) }}<small>mm</small></span>
          </div>
          <div class="pose-cell">
            <span class="pose-label">Pitch</span>
            <span class="pose-val">{{ formatDeg(tcp?.pitch_deg) }}<small>°</small></span>
          </div>
          <div class="pose-cell">
            <span class="pose-label">Roll</span>
            <span class="pose-val">{{ formatDeg(tcp?.roll_deg) }}<small>°</small></span>
          </div>
          <div class="pose-cell">
            <span class="pose-label">夹爪</span>
            <span class="pose-val">{{ tcp ? tcp.gripper_tick : '—' }}<small>t</small></span>
          </div>
        </div>

        <ManualJogDrawer
          v-if="showManualJog"
          :disabled="!connected || teachMode || playStatus.running"
          :busy="jogAction !== null"
          :active-action="jogAction"
          :execute-action="homeManualMove"
        />
      </section>

      <section v-if="freeze" class="inspector-section scroll-area">
        <header class="sec-head">
          <span class="sec-title">姿态预览</span>
          <a-button size="small" type="link" class="sec-link" @click="freeze = false">恢复实时</a-button>
        </header>

        <div class="preview-list">
          <div v-for="row in previewRows" :key="row.sid" class="preview-row">
            <div class="preview-head">
              <span class="joint-name"><span class="joint-id">J{{ row.sid }}</span>{{ row.label }}</span>
              <span class="preview-value">
                {{ row.tick }} · {{ row.deg.toFixed(1) }}°
                <template v-if="row.sid === 6"> · {{ gripperPreviewPct(row.tick) }}%</template>
              </span>
            </div>
            <a-slider
              :value="row.tick"
              :min="0"
              :max="4095"
              :step="1"
              :tip-formatter="formatTickTip"
              @change="(v) => setPreview(row.sid, v)"
            />
          </div>
        </div>
      </section>

      <section v-else class="inspector-section scroll-area">
        <header class="sec-head">
          <span class="sec-title">关节遥测</span>
        </header>

        <div v-if="!jointRows.length" class="empty-hint">未读取到舵机遥测</div>

        <div class="joint-list">
          <div v-for="row in jointRows" :key="row.sid" class="joint-row">
            <div class="joint-main">
              <span class="joint-name"><span class="joint-id">J{{ row.sid }}</span>{{ row.label }}</span>
              <span class="joint-reading">
                <span class="tick-val">{{ row.tick === null ? '—' : row.tick }}</span>
                <span class="deg-val">{{ row.deg === null ? '—' : `${row.deg.toFixed(1)}°` }}</span>
              </span>
            </div>
            <div class="joint-bar">
              <span class="joint-bar-fill" :style="{ width: `${row.pct}%` }" />
            </div>
            <div class="joint-meta">
              <span>{{ row.temp === null ? '—' : `${row.temp} °C` }}</span>
              <span>{{ row.voltage === null ? '—' : `${row.voltage.toFixed(1)} V` }}</span>
              <a-tooltip v-if="connected && !isBusOffline && row.error" :title="describeServoError(row.error)">
                <a-tag color="error" class="compact-tag">故障</a-tag>
              </a-tooltip>
            </div>
          </div>
        </div>
      </section>
    </aside>

    <!-- 中央浅色 3D 工程视口 -->
    <section class="viewport-col">
      <div class="arm-viewport-bg">
        <RobotViewer
          ref="viewerRef"
          :ticks="displayTicks"
          :calibration="calibration"
          :show-grid="showGrid"
          :show-axes="showAxes"
        />
      </div>

      <!-- 顶部轻量状态条（断线时安静收敛为单条提示，不再刷屏） -->
      <div v-if="!connected || isBusOffline || servoErrors.length || teachMode" class="hud-top-banners">
        <div
          v-if="!connected || isBusOffline"
          class="top-pill has-action"
          :class="isBusOffline ? 'danger' : 'info'"
        >
          <span class="pill-dot" :class="isBusOffline ? 'danger' : 'warn'" />
          <span class="pill-msg">{{ isBusOffline ? '串口通信已断开，请检查 USB 线或供电' : '机械臂未连接' }}</span>
          <button
            type="button"
            class="pill-action-btn"
            :class="isBusOffline ? 'danger' : 'ink'"
            @click="goSettings"
          >
            <span>串口设置</span>
            <span class="pill-arrow" aria-hidden="true">›</span>
          </button>
        </div>
        <div v-else-if="servoErrors.length" class="top-pill danger has-action">
          <span class="pill-dot danger" />
          <span class="pill-msg">{{ faultBannerText }}</span>
          <button
            type="button"
            class="pill-action-btn danger"
            :disabled="!connected"
            @click="recoverFaulted"
          >
            恢复
          </button>
        </div>
        <div v-else-if="teachMode" class="top-pill success">
          <span class="pill-dot success" />
          <span class="pill-msg">示教模式已开启 · 可手掰机械臂后点右侧「+」记录</span>
        </div>
      </div>

      <!-- 底部轻量悬浮工具条 -->
      <div class="hud-dock">
        <a-radio-group v-model:value="viewMode" size="small" class="dock-views">
          <a-radio-button value="iso">等轴</a-radio-button>
          <a-radio-button value="front">正</a-radio-button>
          <a-radio-button value="side">侧</a-radio-button>
          <a-radio-button value="top">顶</a-radio-button>
        </a-radio-group>

        <span class="dock-sep" />

        <a-checkbox v-model:checked="showGrid" class="dock-check">网格</a-checkbox>
        <a-checkbox v-model:checked="showAxes" class="dock-check">轴</a-checkbox>

        <span class="dock-sep" />

        <a-button size="small" type="text" shape="circle" class="flat-icon-btn" aria-label="复位视角" @click="resetView">
          <template #icon><ReloadOutlined /></template>
        </a-button>
        <a-button size="small" type="text" shape="circle" class="flat-icon-btn" aria-label="贴合居中" @click="fitView">
          <template #icon><ExpandOutlined /></template>
        </a-button>

        <span class="dock-sep" />

        <span class="freeze-label">预览</span>
        <a-switch v-model:checked="freeze" size="small" aria-label="姿态拖拽预览" />

        <a-button size="small" type="text" shape="circle" class="flat-icon-btn" aria-label="三维姿态校准" @click="openCalibration">
          <template #icon><SlidersOutlined /></template>
        </a-button>
      </div>
    </section>

    <!-- 右侧固定检查器：示教动作序列与播放 -->
    <aside class="inspector-col right">
      <section class="inspector-section teach-panel">
        <header class="sec-head">
          <span class="sec-title">示教序列</span>
          <a-button
            size="small"
            shape="circle"
            class="obsidian-btn"
            aria-label="记录当前位姿"
            :disabled="!canRecord"
            @click="openRecord"
          >
            <template #icon><PlusOutlined /></template>
          </a-button>
        </header>

        <div class="action-scroll">
          <div v-if="!actions.length" class="empty-hint">暂无动作，点击右上角「+」保存当前位姿</div>

          <div v-else class="action-list">
            <div
              v-for="(action, index) in actions"
              :key="action.id"
              class="action-item"
              :class="{ active: activeActionId === action.id }"
              @click="toggleActionDetail(action.id)"
            >
              <div class="action-head">
                <span class="action-index">{{ String(index + 1).padStart(2, '0') }}</span>
                <span class="action-name" :title="action.name">{{ action.name }}</span>
                <span v-if="action.locked" class="lock-pill">初始</span>
                <div class="action-buttons" @click.stop>
                  <a-button
                    type="text"
                    shape="circle"
                    size="small"
                    class="flat-icon-btn play"
                    aria-label="执行动作"
                    :disabled="teachMode || !connected || servoErrors.length > 0"
                    @click="goto(action)"
                  >
                    <template #icon><CaretRightOutlined /></template>
                  </a-button>

                  <a-button
                    type="text"
                    shape="circle"
                    size="small"
                    class="flat-icon-btn"
                    aria-label="用当前位姿覆盖"
                    :disabled="!connected"
                    @click="capture(action)"
                  >
                    <template #icon><CameraOutlined /></template>
                  </a-button>

                  <a-button
                    type="text"
                    shape="circle"
                    size="small"
                    class="flat-icon-btn"
                    aria-label="重命名"
                    @click="openRename(action)"
                  >
                    <template #icon><EditOutlined /></template>
                  </a-button>

                  <a-button
                    v-if="!action.locked"
                    type="text"
                    shape="circle"
                    size="small"
                    class="flat-icon-btn danger"
                    aria-label="删除"
                    @click="remove(action)"
                  >
                    <template #icon><DeleteOutlined /></template>
                  </a-button>
                </div>
              </div>

              <div v-if="expandedActionId === action.id" class="position-chips">
                <span v-for="sid in sortedPositionKeys(action.positions)" :key="sid" class="pos-chip">
                  {{ JOINT_SHORT_LABELS[Number(sid)] || sid }} {{ action.positions[sid] }}
                </span>
              </div>
            </div>
          </div>
        </div>

        <footer class="teach-playbar">
          <div class="play-row">
            <span class="play-label">速度</span>
            <a-slider
              v-model:value="speedPercent"
              :min="1"
              :max="100"
              :tip-formatter="(v?: number) => (v != null ? `${v}%` : '')"
              :disabled="savingSpeed || playStatus.running || teachMode"
              class="speed-slider"
              @after-change="onSpeedChange"
            />
            <button type="button" class="speed-pill" @click="resetSpeed">{{ speedPercent }}%</button>
          </div>

          <div class="play-row">
            <span class="play-label">间隔</span>
            <a-input-number v-model:value="intervalMs" size="small" :min="100" :max="20000" :step="100" class="num-input" />
            <span class="play-unit">ms</span>
            <span class="play-label">循环</span>
            <a-input-number v-model:value="loops" size="small" :min="1" :max="50" class="num-input small" />
            <a-button
              size="small"
              shape="circle"
              class="obsidian-btn"
              aria-label="播放序列"
              :disabled="playStatus.running || teachMode || !connected || !actions.length || servoErrors.length > 0"
              @click="play"
            >
              <template #icon><CaretRightOutlined /></template>
            </a-button>
            <a-button
              size="small"
              shape="circle"
              aria-label="停止播放"
              :disabled="!playStatus.running"
              @click="stopPlay"
            >
              <template #icon><PauseOutlined /></template>
            </a-button>
          </div>

          <div class="play-progress-row">
            <div class="play-track">
              <div
                class="play-fill"
                :class="{ err: Boolean(playStatus.error) }"
                :style="{ width: `${progressPct}%` }"
              />
            </div>
            <span class="play-text">{{ playText }}</span>
          </div>
        </footer>
      </section>
    </aside>
  </main>

  <!-- 记录/重命名动作弹窗 -->
  <a-modal
    v-model:open="dialogOpen"
    :title="dialogMode === 'record' ? '为这个位姿命名' : '重命名动作'"
    :mask-closable="false"
    ok-text="确定"
    cancel-text="取消"
    @ok="confirmDialog"
  >
    <a-input v-model:value="dialogName" :maxlength="60" placeholder="例如: 抓取预备位" @press-enter="confirmDialog" />
  </a-modal>

  <!-- 无遮罩姿态校准抽屉（打开后仍可旋转 3D 模型） -->
  <a-drawer
    v-model:open="calibOpen"
    title="姿态校准"
    placement="right"
    :width="440"
    :mask="false"
    :content-wrapper-style="{ maxWidth: '100vw' }"
    destroy-on-close
  >
    <div class="calib-rows">
      <div v-for="row in calibRows" :key="row.sid" class="calib-row">
        <div class="calib-row-head">
          <span class="joint-name"><span class="joint-id">{{ row.sid }}</span>{{ row.label }}</span>
          <span class="calib-live">
            实时 {{ liveTicks[String(row.sid)] ?? '—' }} tick · 当前 {{ currentCalibratedDeg(row.sid) }}
          </span>
        </div>
        <div class="calib-controls">
          <a-switch
            size="small"
            :checked="calibration.joints[String(row.sid)].sign === -1"
            checked-children="反向"
            un-checked-children="正向"
            @change="(v) => setCalibSign(row.sid, v === true)"
          />
          <a-input-number
            size="small"
            :value="calibration.joints[String(row.sid)].offset_deg"
            :min="-180"
            :max="180"
            :step="0.1"
            @change="(v) => setCalibOffset(row.sid, v)"
          />
          <span class="calib-unit">° 零位偏移</span>
        </div>
        <a-slider
          :value="calibration.joints[String(row.sid)].offset_deg"
          :min="-180"
          :max="180"
          :step="0.5"
          @change="(v) => setCalibOffset(row.sid, v)"
        />
        <div v-if="row.sid === 5" class="calib-quick">
          <span>腕翻常见 90° 安装偏差：</span>
          <a-button size="small" @click="nudgeCalibOffset(5, -90)">-90°</a-button>
          <a-button size="small" @click="nudgeCalibOffset(5, 90)">+90°</a-button>
        </div>
      </div>

      <div class="calib-row">
        <div class="calib-row-head">
          <span class="joint-name"><span class="joint-id">6</span>末端夹爪</span>
          <span class="calib-live">
            实时 {{ liveTicks['6'] ?? '—' }} tick · 当前 {{ currentCalibratedDeg(6) }}
          </span>
        </div>
        <div class="calib-gripper">
          <span>闭合端点</span>
          <a-input-number
            size="small"
            :value="calibration.gripper.closed_tick"
            :min="0"
            :max="4095"
            :step="1"
            :precision="0"
            @change="(v) => setGripperTick('closed_tick', v)"
          />
          <span class="calib-unit">tick</span>
          <span class="calib-arrow">→</span>
          <a-input-number
            size="small"
            :value="calibration.gripper.closed_deg"
            :min="-180"
            :max="180"
            :step="0.1"
            @change="(v) => setGripperAngle('closed_deg', v)"
          />
          <span class="calib-unit">°</span>
          <a-button size="small" @click="captureGripperTick('closed_tick')">取当前</a-button>
        </div>
        <div class="calib-gripper">
          <span>张开端点</span>
          <a-input-number
            size="small"
            :value="calibration.gripper.open_tick"
            :min="0"
            :max="4095"
            :step="1"
            :precision="0"
            @change="(v) => setGripperTick('open_tick', v)"
          />
          <span class="calib-unit">tick</span>
          <span class="calib-arrow">→</span>
          <a-input-number
            size="small"
            :value="calibration.gripper.open_deg"
            :min="-180"
            :max="180"
            :step="0.1"
            @change="(v) => setGripperAngle('open_deg', v)"
          />
          <span class="calib-unit">°</span>
          <a-button size="small" @click="captureGripperTick('open_tick')">取当前</a-button>
        </div>
      </div>
    </div>

    <div class="calib-actions">
      <a-button :loading="calibLoading" @click="loadCalibration(false)">重新读取</a-button>
      <a-button @click="resetCalibration">恢复默认</a-button>
      <a-button type="primary" :loading="calibSaving" @click="saveCalibration">保存标定</a-button>
    </div>
  </a-drawer>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import {
  App as AntApp,
  Button as AButton,
  Checkbox as ACheckbox,
  Drawer as ADrawer,
  Input as AInput,
  InputNumber as AInputNumber,
  Modal as AModal,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Slider as ASlider,
  Switch as ASwitch,
  Tag as ATag,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  CameraOutlined,
  CaretRightOutlined,
  ControlOutlined,
  DeleteOutlined,
  EditOutlined,
  ExpandOutlined,
  PauseOutlined,
  PlusOutlined,
  ReloadOutlined,
  SlidersOutlined,
} from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
import ManualJogDrawer from '../components/ManualJogDrawer.vue'
import RobotViewer from '../components/RobotViewer.vue'
import { clearAuthState } from '../composables/useAuth'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useTeachMode } from '../composables/useTeachMode'
import { api, errorMessage } from '../api'
import {
  GRIPPER_OPEN_TICK,
  calibratedDegFromTick,
  defaultArmViewCalibration,
  normalizeArmViewCalibration,
} from '../armCalibration'
import type { ArmViewCalibration } from '../armCalibration'
import { describeServoError, isServoCommError, translateHardwareError } from '../servoError'
import { CENTER, JOINT_LABELS, JOINT_SHORT_LABELS, POSITION_RANGE } from '../joints'
import type {
  ActionRecord,
  ActionsResponse,
  ConnectResponse,
  ManualCommandResponse,
  PlayStartResponse,
  PlayStatus,
  ServoState,
  SettingsResponse,
  SocketMessage,
  StatusResponse,
  TcpPose,
} from '../types'

type ViewMode = 'iso' | 'front' | 'side' | 'top'
type SocketState = 'connecting' | 'open' | 'closed'
type DialogMode = 'record' | 'rename'
type NumberInput = number | string | null | [number, number]

interface CalibrationResponse {
  ok: boolean
  calibration: unknown
}

const JOINT_IDS = [1, 2, 3, 4, 5, 6] as const
const FALLBACK_TICKS: Record<string, number> = {
  1: 2048,
  2: 1852,
  3: 2261,
  4: 3054,
  5: 2048,
  6: GRIPPER_OPEN_TICK,
}

const { message, modal } = AntApp.useApp()
const router = useRouter()
const { teachMode, setTeachModeLocal } = useTeachMode()

// ── 3D 视口与姿态校准状态 ────────────────────────────────────────────────────
const viewerRef = ref<InstanceType<typeof RobotViewer> | null>(null)
const viewMode = ref<ViewMode>('iso')
const showGrid = ref(true)
const showAxes = ref(true)
const freeze = ref(false)

const connected = ref(false)
const socketState = ref<SocketState>('connecting')
const port = ref('')
const baud = ref<number | null>(1_000_000)
const autoConnectAttempted = ref(false)

const servos = ref<Record<string, ServoState>>({})
const tcp = ref<TcpPose | null>(null)
const showManualJog = ref(false)
const jogAction = ref<string | null>(null)
const previewTicks = ref<Record<string, number>>({ ...FALLBACK_TICKS })
const stableTicks = ref<Record<string, number>>({})

async function homeManualMove(action: string, stepMm = 15, silent = false): Promise<boolean> {
  if (jogAction.value !== null || !connected.value) return false
  jogAction.value = action
  try {
    const val = action.includes('爪') ? 0 : stepMm
    const res = await api<ManualCommandResponse>('/api/agent/manual_command', 'POST', {
      action,
      value_mm: val,
    })
    if (!silent) message.success(res.description)
    return true
  } catch (err) {
    message.error(`点动失败: ${errorMessage(err)}`)
    return false
  } finally {
    jogAction.value = null
  }
}

const calibration = ref<ArmViewCalibration>(defaultArmViewCalibration())
const calibOpen = ref(false)
const calibLoading = ref(false)
const calibSaving = ref(false)
const calibRows = JOINT_IDS.filter((sid) => sid <= 5).map((sid) => ({
  sid,
  label: JOINT_LABELS[sid] || `ID ${sid}`,
}))

// ── 示教动作与播放状态 ───────────────────────────────────────────────────────
const actions = ref<ActionRecord[]>([])
const expandedActionId = ref<string | null>(null)
const speedPercent = ref(100)

function toggleActionDetail(id: string): void {
  expandedActionId.value = expandedActionId.value === id ? null : id
}
const savingSpeed = ref(false)
const intervalMs = ref<number | undefined>(1200)
const loops = ref<number | undefined>(1)
const playStatus = ref<PlayStatus>({ running: false, index: -1, total: 0, error: null })

const dialogOpen = ref(false)
const dialogMode = ref<DialogMode>('record')
const dialogActionId = ref<string | null>(null)
const dialogName = ref('')

let socket: WebSocket | null = null
let reconnectTimer: ReturnType<typeof setTimeout> | null = null
let playTimer: ReturnType<typeof setInterval> | null = null

const headerStatus = computed(() => {
  if (!connected.value) return '未连接'
  if (freeze.value) return '姿态预览'
  return socketState.value === 'open' ? '已连接' : '重连中'
})

const liveTicks = computed<Record<string, number>>(() => {
  const out: Record<string, number> = {}
  for (const [sid, servo] of Object.entries(servos.value)) {
    if (servo.position !== null && servo.position !== undefined) out[sid] = servo.position
  }
  return out
})

const displayTicks = computed(() => (freeze.value ? previewTicks.value : stableTicks.value))
const canRecord = computed(() => connected.value && Object.keys(liveTicks.value).length > 0)

const erroredServos = computed(() => {
  if (!connected.value) return []
  return Object.entries(servos.value).filter(([, servo]) => Boolean(servo.error))
})

const isBusOffline = computed(() => {
  if (!connected.value || !erroredServos.value.length) return false
  const allComm = erroredServos.value.every(([, servo]) => isServoCommError(servo.error))
  return allComm && Object.keys(liveTicks.value).length === 0
})

const servoErrors = computed(() => {
  if (!connected.value || isBusOffline.value) return []
  return erroredServos.value.map(([sid, servo]) => `J${sid} ${describeServoError(servo.error)}`)
})

const faultBannerText = computed(() => {
  if (!servoErrors.value.length) return ''
  if (servoErrors.value.length === 1) return servoErrors.value[0]
  return `${servoErrors.value[0]} 等 ${servoErrors.value.length} 个关节异常`
})

const jointRows = computed(() => JOINT_IDS.map((sid) => {
  const servo = connected.value ? servos.value[String(sid)] : undefined
  const tick = servo?.position ?? null
  return {
    sid,
    label: JOINT_LABELS[sid] || `ID ${sid}`,
    tick,
    deg: tick === null ? null : calibratedDegFromTick(sid, tick, calibration.value),
    temp: servo?.temperature ?? null,
    voltage: servo?.voltage ?? null,
    error: connected.value && !isBusOffline.value ? (servo?.error ?? null) : null,
    pct: tick === null ? 0 : Math.max(0, Math.min(100, (tick / POSITION_RANGE) * 100)),
  }
}))

const previewRows = computed(() => JOINT_IDS.map((sid) => {
  const tick = previewTicks.value[String(sid)] ?? CENTER
  return {
    sid,
    label: JOINT_SHORT_LABELS[sid] || `ID ${sid}`,
    tick,
    deg: calibratedDegFromTick(sid, tick, calibration.value),
  }
}))

const progressPct = computed(() => {
  const status = playStatus.value
  if (!status.total) return 0
  return Math.min(100, (Math.max(0, status.index + 1) / status.total) * 100)
})

const playText = computed(() => {
  const status = playStatus.value
  if (status.running) return `播放中 ${Math.max(0, status.index + 1)}/${status.total}`
  if (status.error) return `失败：${translateHardwareError(status.error)}`
  if (status.total > 0 && status.index >= status.total - 1) return '播放完成'
  return '空闲'
})

const activeActionId = computed<string | null>(() => {
  const status = playStatus.value
  if (!status.running || !actions.value.length) return null
  return actions.value[status.index % actions.value.length]?.id ?? null
})

function sortedPositionKeys(positions: Record<string, number>): string[] {
  return Object.keys(positions).sort((a, b) => Number(a) - Number(b))
}

function goSettings(): void {
  void router.push({ path: '/settings', query: { tab: 'serial' } })
}

function formatTickTip(value?: number): string {
  return `${value ?? 0} tick`
}

function gripperPreviewPct(tick: number): number {
  const g = calibration.value.gripper
  const span = g.open_tick - g.closed_tick
  if (span === 0) return 0
  const pct = ((tick - g.closed_tick) / span) * 100
  return Math.round(Math.max(0, Math.min(100, pct)) * 10) / 10
}

function formatMm(value: number | undefined): string {
  return value === undefined || value === null ? '—' : value.toFixed(1)
}

function formatDeg(value: number | undefined): string {
  return value === undefined || value === null ? '—' : value.toFixed(1)
}

function setPreview(sid: number, value: number | [number, number]): void {
  const numeric = Array.isArray(value) ? value[0] : Number(value)
  if (!Number.isFinite(numeric)) return
  previewTicks.value = { ...previewTicks.value, [String(sid)]: Math.round(numeric) }
}

function resetView(): void {
  viewMode.value = 'iso'
  viewerRef.value?.resetView()
}

function fitView(): void {
  viewerRef.value?.fitView()
}

// ── 姿态校准方法 ─────────────────────────────────────────────────────────────
function toFiniteNumber(value: NumberInput): number | null {
  const raw = Array.isArray(value) ? value[0] : value
  const numeric = typeof raw === 'number' ? raw : Number(raw)
  return Number.isFinite(numeric) ? numeric : null
}

function setCalibSign(sid: number, reversed: boolean): void {
  calibration.value.joints[String(sid)].sign = reversed ? -1 : 1
}

function setCalibOffset(sid: number, value: NumberInput): void {
  const numeric = toFiniteNumber(value)
  if (numeric === null) return
  calibration.value.joints[String(sid)].offset_deg = Math.max(-180, Math.min(180, numeric))
}

function nudgeCalibOffset(sid: number, delta: number): void {
  const joint = calibration.value.joints[String(sid)]
  let next = joint.offset_deg + delta
  if (next > 180) next -= 360
  if (next < -180) next += 360
  joint.offset_deg = Math.round(next * 10) / 10
}

function setGripperAngle(key: 'closed_deg' | 'open_deg', value: NumberInput): void {
  const numeric = toFiniteNumber(value)
  if (numeric === null) return
  calibration.value.gripper[key] = Math.max(-180, Math.min(180, numeric))
}

function setGripperTick(key: 'closed_tick' | 'open_tick', value: NumberInput): void {
  const numeric = toFiniteNumber(value)
  if (numeric === null) return
  calibration.value.gripper[key] = Math.round(Math.max(0, Math.min(4095, numeric)))
}

function captureGripperTick(key: 'closed_tick' | 'open_tick'): void {
  const tick = liveTicks.value['6']
  if (tick === undefined) {
    message.warning('未读取到夹爪实时刻度')
    return
  }
  setGripperTick(key, tick)
  message.success(`已取当前刻度 ${tick}`)
}

function currentCalibratedDeg(sid: number): string {
  const tick = liveTicks.value[String(sid)]
  if (tick === undefined) return '—'
  return `${calibratedDegFromTick(sid, tick, calibration.value).toFixed(1)}°`
}

function openCalibration(): void {
  calibOpen.value = true
}

async function loadCalibration(silent = false): Promise<void> {
  calibLoading.value = true
  try {
    const res = await api<CalibrationResponse>('/api/settings/arm-view')
    calibration.value = normalizeArmViewCalibration(res.calibration)
    if (!silent) message.success('已读取姿态校准')
  } catch (err) {
    if (!silent) message.error(`读取姿态校准失败: ${errorMessage(err)}`)
  } finally {
    calibLoading.value = false
  }
}

async function saveCalibration(): Promise<void> {
  const g = calibration.value.gripper
  if (g.closed_tick === g.open_tick) {
    message.error('夹爪闭合与张开刻度不能相同')
    return
  }
  calibSaving.value = true
  try {
    const res = await api<CalibrationResponse>('/api/settings/arm-view', 'POST', calibration.value)
    calibration.value = normalizeArmViewCalibration(res.calibration)
    message.success('姿态校准已保存并生效')
  } catch (err) {
    message.error(`保存姿态校准失败: ${errorMessage(err)}`)
  } finally {
    calibSaving.value = false
  }
}

function resetCalibration(): void {
  calibration.value = defaultArmViewCalibration()
  message.info('已恢复默认映射，点击保存后持久化')
}

// ── 串口连接与 WebSocket ─────────────────────────────────────────────────────
function scheduleReconnect(): void {
  if (reconnectTimer) return
  reconnectTimer = setTimeout(() => {
    reconnectTimer = null
    openSocket()
  }, 1500)
}

function closeSocket(): void {
  if (reconnectTimer) {
    clearTimeout(reconnectTimer)
    reconnectTimer = null
  }
  if (socket) {
    socket.onclose = null
    socket.close()
    socket = null
  }
}

function openSocket(): void {
  closeSocket()
  socketState.value = 'connecting'
  const protocol = location.protocol === 'https:' ? 'wss' : 'ws'
  const ws = new WebSocket(`${protocol}://${location.host}/ws`)
  socket = ws

  ws.onopen = () => {
    socketState.value = 'open'
  }
  ws.onmessage = (event: MessageEvent) => {
    try {
      const msg = JSON.parse(event.data as string) as SocketMessage
      if (msg.type !== 'state') return
      if (msg.connected !== undefined) {
        connected.value = msg.connected
        if (!msg.connected) {
          servos.value = {}
          tcp.value = null
        }
      }
      if (msg.servos && connected.value) {
        servos.value = msg.servos
        const next: Record<string, number> = {}
        for (const [sid, servo] of Object.entries(msg.servos)) {
          if (servo.position !== null && servo.position !== undefined) next[sid] = servo.position
        }
        if (JOINT_IDS.every((sid) => next[String(sid)] !== undefined)) stableTicks.value = next
      }
      tcp.value = connected.value ? (msg.pose ?? null) : null
    } catch {
      // ignore malformed frame
    }
  }
  ws.onclose = (ev: CloseEvent) => {
    if (socket === ws) socket = null
    socketState.value = 'closed'
    if (ev.code === 4401) {
      clearAuthState()
      void router.replace({ path: '/login', query: { redirect: router.currentRoute.value.fullPath } })
      return
    }
    scheduleReconnect()
  }
}

async function connect(silent = false): Promise<void> {
  const targetPort = port.value.trim()
  const targetBaud = baud.value ?? 1_000_000
  try {
    const res = await api<ConnectResponse>('/api/connect', 'POST', {
      port: targetPort,
      baud: targetBaud,
    })
    connected.value = true
    if (!silent) message.success(`已连接 ${targetPort}（${res.ids.length} 个舵机就绪）`)
    openSocket()
    await refreshStatus()
    await loadActions()
  } catch (err) {
    connected.value = false
    if (!silent) message.error(`连接失败：${errorMessage(err)}`)
  }
}

async function disconnect(): Promise<void> {
  try {
    await api('/api/disconnect', 'POST', {})
    connected.value = false
    servos.value = {}
    tcp.value = null
    setTeachModeLocal(false, false)
    message.info('串口已断开')
  } catch (err) {
    message.error(`断开失败: ${errorMessage(err)}`)
  }
}

const { snapshot: sharedStatus, refreshSharedRobotStatus } = useRobotStatus()

function applySharedStatus(status: {
  connected: boolean
  port?: string
  baud?: number
  teach_mode?: boolean
  servos?: Record<string, ServoState>
}): void {
  connected.value = status.connected
  if (status.port) port.value = status.port
  if (status.baud) baud.value = status.baud
  if (status.teach_mode !== undefined) setTeachModeLocal(status.teach_mode, status.connected)
  if (!status.connected) {
    servos.value = {}
    tcp.value = null
  } else if (!socket || socket.readyState === WebSocket.CLOSED) {
    servos.value = status.servos || {}
  }
}

watch(sharedStatus, (st) => {
  if (st) applySharedStatus(st)
})

async function refreshStatus(): Promise<void> {
  const st = await refreshSharedRobotStatus(true)
  if (st) applySharedStatus(st)
}

// ── 示教动作与播放控制 ───────────────────────────────────────────────────────
async function loadActions(): Promise<void> {
  try {
    const data = await api<ActionsResponse>('/api/teach')
    actions.value = data.actions || []
  } catch {
    // ignore
  }
}

async function goto(action: ActionRecord): Promise<void> {
  try {
    await api(`/api/teach/${action.id}/goto`, 'POST', {})
    message.success(`正在移动到「${action.name}」`)
  } catch (err) {
    message.error(`执行失败: ${errorMessage(err)}`)
  }
}

function capture(action: ActionRecord): void {
  modal.confirm({
    title: `覆盖动作「${action.name}」`,
    content: '将用当前机械臂的实际位姿覆盖该动作。确定覆盖吗？',
    okText: '覆盖',
    cancelText: '取消',
    async onOk() {
      try {
        await api(`/api/teach/${action.id}/capture`, 'POST', {})
        message.success('位姿已更新为当前状态')
        await loadActions()
      } catch (err) {
        message.error(`更新失败: ${errorMessage(err)}`)
      }
    },
  })
}

function remove(action: ActionRecord): void {
  modal.confirm({
    title: `删除动作「${action.name}」`,
    content: '删除后无法恢复，确定删除吗？',
    okText: '删除',
    okType: 'danger',
    cancelText: '取消',
    async onOk() {
      try {
        await api(`/api/teach/${action.id}`, 'DELETE')
        message.success('动作已删除')
        await loadActions()
      } catch (err) {
        message.error(`删除失败: ${errorMessage(err)}`)
      }
    },
  })
}

function recoverFaulted(): void {
  const faultedIds = Object.entries(servos.value)
    .filter(([, s]) => s.error)
    .map(([sid]) => Number(sid))
  if (!faultedIds.length) return
  modal.confirm({
    title: '批量恢复舵机故障',
    content: `将尝试释放故障舵机(${faultedIds.join(', ')})的力矩并清除过载保护。请先扶住机械臂！`,
    okText: '确认恢复',
    cancelText: '取消',
    async onOk() {
      const failures: string[] = []
      for (const sid of faultedIds) {
        try {
          await api(`/api/servo/${sid}/recover`, 'POST', {})
        } catch (err) {
          failures.push(`ID ${sid}:${errorMessage(err)}`)
        }
      }
      await refreshStatus()
      if (failures.length) {
        message.error(`部分舵机恢复失败: ${failures.join('；')}`)
      } else {
        message.success('故障已解除，舵机保持力矩释放')
      }
    },
  })
}

function openRecord(): void {
  dialogMode.value = 'record'
  dialogActionId.value = null
  dialogName.value = ''
  dialogOpen.value = true
}

function openRename(action: ActionRecord): void {
  dialogMode.value = 'rename'
  dialogActionId.value = action.id
  dialogName.value = action.name
  dialogOpen.value = true
}

async function confirmDialog(): Promise<void> {
  const name = dialogName.value.trim()
  if (!name) {
    message.warning('名称为空已取消')
    return
  }
  const mode = dialogMode.value
  const actionId = dialogActionId.value
  dialogOpen.value = false
  try {
    if (mode === 'record') {
      await api('/api/teach', 'POST', { name })
      message.success('位姿已记录')
    } else if (actionId) {
      await api(`/api/teach/${actionId}`, 'PUT', { name })
      message.success('名称已更新')
    }
    await loadActions()
  } catch (err) {
    message.error(`操作失败: ${errorMessage(err)}`)
  }
}

function stopPlayPolling(): void {
  if (playTimer) {
    clearInterval(playTimer)
    playTimer = null
  }
}

function startPlayPolling(): void {
  stopPlayPolling()
  playTimer = setInterval(async () => {
    try {
      const status = await api<PlayStatus>('/api/teach/play/status')
      playStatus.value = status
      if (!status.running) stopPlayPolling()
    } catch {
      // ignore
    }
  }, 400)
}

async function play(): Promise<void> {
  try {
    const res = await api<PlayStartResponse>('/api/teach/play', 'POST', {
      interval_ms: intervalMs.value ?? 1200,
      loops: loops.value ?? 1,
    })
    playStatus.value = { running: true, index: -1, total: res.total, error: null }
    message.info(`开始播放，共 ${res.total} 步`)
    startPlayPolling()
  } catch (err) {
    message.error(`播放失败: ${errorMessage(err)}`)
  }
}

async function stopPlay(): Promise<void> {
  try {
    await api('/api/teach/stop', 'POST', {})
    message.info('已请求停止')
  } catch (err) {
    message.error(`停止失败: ${errorMessage(err)}`)
  }
}

async function loadSettings(): Promise<void> {
  try {
    const data = await api<SettingsResponse>('/api/settings')
    if (typeof data.speed_percent === 'number') speedPercent.value = data.speed_percent
    if (typeof data.serial_port === 'string' && data.serial_port) port.value = data.serial_port
    if (typeof data.serial_baud === 'number' && data.serial_baud > 0) baud.value = data.serial_baud
  } catch {
    // ignore
  }
}

async function onSpeedChange(val: number | [number, number]): Promise<void> {
  const percent = typeof val === 'number' ? val : val[0]
  savingSpeed.value = true
  try {
    const data = await api<SettingsResponse>('/api/settings', 'POST', { speed_percent: percent })
    speedPercent.value = data.speed_percent
    message.success(`运行速度已设为 ${data.speed_percent}%`)
  } catch (err) {
    message.error(`设置速度失败: ${errorMessage(err)}`)
  } finally {
    savingSpeed.value = false
  }
}

async function resetSpeed(): Promise<void> {
  if (speedPercent.value === 100) return
  savingSpeed.value = true
  try {
    const data = await api<SettingsResponse>('/api/settings', 'POST', { speed_percent: 100 })
    speedPercent.value = data.speed_percent
    message.success('运行速度已恢复为 100%')
  } catch (err) {
    message.error(`重置速度失败: ${errorMessage(err)}`)
  } finally {
    savingSpeed.value = false
  }
}

async function tryAutoConnect(): Promise<void> {
  if (autoConnectAttempted.value || connected.value) return
  autoConnectAttempted.value = true
  if (!port.value.trim()) return
  await connect(true)
}

watch(freeze, (enabled) => {
  if (enabled) {
    const source = Object.keys(stableTicks.value).length ? stableTicks.value : FALLBACK_TICKS
    previewTicks.value = { ...source }
  }
})

watch(viewMode, (mode) => {
  viewerRef.value?.setView(mode)
})

onMounted(async () => {
  openSocket()
  await Promise.all([loadSettings(), loadCalibration(true), refreshStatus(), loadActions()])
  await tryAutoConnect()
})

onBeforeUnmount(() => {
  stopPlayPolling()
  closeSocket()
})
</script>

<style scoped>
.home-workbench {
  display: grid;
  grid-template-columns: 276px minmax(0, 1fr) 304px;
  width: 100%;
  height: calc(100vh - var(--header-height, 58px));
  overflow: hidden;
  background: #d8dde4;
}

/* 低眩光哑光石灰色工程侧栏（温润耐看） */
.inspector-col {
  display: flex;
  flex-direction: column;
  min-height: 0;
  background: #f5f6f8;
  z-index: 4;
}

.inspector-col.left {
  border-right: 1px solid rgba(15, 23, 42, 0.085);
}

.inspector-col.right {
  border-left: 1px solid rgba(15, 23, 42, 0.085);
}

.inspector-section {
  padding: 15px 16px;
}

.inspector-section + .inspector-section {
  border-top: 1px solid rgba(15, 23, 42, 0.075);
}

.scroll-area {
  flex: 1;
  min-height: 0;
  overflow-y: auto;
  scrollbar-width: thin;
  scrollbar-color: rgba(100, 116, 139, 0.28) transparent;
}

.sec-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 12px;
}

.sec-title {
  font-size: 12px;
  font-weight: 600;
  color: #525c6b;
  letter-spacing: 0.04em;
}

.sec-link {
  padding: 0;
  height: auto;
  font-size: 12px;
}

.compact-tag {
  margin-inline-end: 0;
}

.obsidian-btn {
  background: #242933 !important;
  border-color: #242933 !important;
  color: #f8fafc !important;
  box-shadow: 0 2px 6px rgba(15, 23, 42, 0.16);
}

.obsidian-btn:hover:not(:disabled) {
  background: #11151c !important;
  border-color: #11151c !important;
  color: #ffffff !important;
}

.obsidian-btn:disabled {
  background: #cbd5e1 !important;
  border-color: #cbd5e1 !important;
  color: #f8fafc !important;
  box-shadow: none;
}

.flat-icon-btn {
  color: #64748b;
  transition: color 0.14s, background-color 0.14s;
}

.flat-icon-btn:hover:not(:disabled) {
  color: #1c2128;
  background: rgba(15, 23, 42, 0.065);
}

.flat-icon-btn.active {
  color: #1c2128;
  background: rgba(15, 23, 42, 0.09);
}

.flat-icon-btn.play:hover:not(:disabled) {
  color: #1c2128;
  background: rgba(15, 23, 42, 0.08);
}

.flat-icon-btn.danger:hover:not(:disabled) {
  color: #dc2626;
  background: rgba(220, 38, 38, 0.08);
}

/* 左侧 TCP 微凹槽数值板（低反光、易读耐看） */
.pose-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  row-gap: 10px;
  padding: 10px 4px;
  border-radius: 10px;
  background: #eceff3;
  border: 1px solid rgba(15, 23, 42, 0.045);
}

.pose-cell {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 2px;
  position: relative;
}

.pose-cell:not(:nth-child(3n + 1))::before {
  content: '';
  position: absolute;
  left: 0;
  top: 4px;
  bottom: 4px;
  width: 1px;
  background: rgba(15, 23, 42, 0.075);
}

.pose-label {
  font-size: 10.5px;
  font-weight: 500;
  color: #7b8494;
}

.pose-val {
  font-size: 13.5px;
  font-weight: 600;
  color: #1e242d;
  font-variant-numeric: tabular-nums;
}

.pose-val small {
  margin-left: 1px;
  font-size: 10px;
  font-weight: 400;
  color: #848d9c;
}

/* 左侧点动键适配窄栏 */
.inspector-section :deep(.pad-row) {
  grid-template-columns: repeat(3, 32px);
  gap: 5px;
}

.inspector-section :deep(.pad-row.two-col) {
  grid-template-columns: repeat(2, 32px);
}

.inspector-section :deep(.pad-spacer),
.inspector-section :deep(.key-btn) {
  width: 32px;
  height: 30px;
}

/* 左侧关节遥测 & 预览（平铺发丝行，无厚重黑框） */
.joint-list {
  display: flex;
  flex-direction: column;
}

.joint-row {
  padding: 8px 0;
  border-bottom: 1px solid rgba(15, 23, 42, 0.055);
}

.joint-row:last-child {
  border-bottom: none;
}

.joint-main {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  font-size: 12px;
}

.joint-name {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  color: #334155;
  font-weight: 500;
}

.joint-id {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: #64748b;
  background: #f1f5f9;
  padding: 0 5px;
  border-radius: 4px;
}

.joint-reading {
  display: inline-flex;
  align-items: baseline;
  gap: 6px;
  font-variant-numeric: tabular-nums;
}

.tick-val {
  font-weight: 600;
  color: #0f172a;
}

.deg-val {
  color: #94a3b8;
  min-width: 40px;
  text-align: right;
  font-size: 11px;
}

.joint-bar {
  height: 3px;
  margin: 5px 0 4px;
  border-radius: 99px;
  background: #f1f5f9;
  overflow: hidden;
}

.joint-bar-fill {
  display: block;
  height: 100%;
  border-radius: 99px;
  background: #334155;
  transition: width 0.08s linear;
}

.joint-meta {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 10.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.preview-list {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.preview-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 11.5px;
}

.preview-value {
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.preview-row :deep(.ant-slider) {
  margin: 4px 4px 10px;
}

.empty-hint {
  padding: 28px 8px;
  text-align: center;
  color: #94a3b8;
  font-size: 12px;
}

/* 中央低眩光哑光石灰色 3D 视口 */
.viewport-col {
  position: relative;
  min-width: 0;
  min-height: 0;
  overflow: hidden;
  background: #d8dde4;
}

.arm-viewport-bg {
  position: absolute;
  inset: 0;
}

.arm-viewport-bg::after {
  content: '';
  position: absolute;
  inset: 0;
  pointer-events: none;
  background: radial-gradient(circle at 50% 45%, transparent 55%, rgba(15, 23, 42, 0.07) 100%);
}

.arm-viewport-bg :deep(.robot-viewer) {
  width: 100%;
  height: 100%;
  min-height: 0;
  border-radius: 0;
}

/* 顶部轻量状态胶囊 */
.hud-top-banners {
  position: absolute;
  top: 14px;
  left: 50%;
  transform: translateX(-50%);
  max-width: calc(100% - 32px);
  z-index: 7;
  pointer-events: auto;
}

.top-pill {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  max-width: 100%;
  min-height: 32px;
  padding: 5px 13px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 500;
  line-height: 1;
  backdrop-filter: blur(14px) saturate(1.4);
  -webkit-backdrop-filter: blur(14px) saturate(1.4);
  box-shadow: 0 4px 16px rgba(15, 23, 42, 0.08), 0 1px 2px rgba(15, 23, 42, 0.04);
  white-space: nowrap;
}

.top-pill.has-action {
  padding: 4px 4px 4px 12px;
  gap: 9px;
}

.pill-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  flex-shrink: 0;
}

.pill-dot.warn {
  background: #f59e0b;
  box-shadow: 0 0 0 3px rgba(245, 158, 11, 0.16);
}

.pill-dot.danger {
  background: #ef4444;
  box-shadow: 0 0 0 3px rgba(239, 68, 68, 0.16);
}

.pill-dot.success {
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.16);
}

.pill-msg {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.pill-action-btn {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  height: 24px;
  padding: 0 10px;
  border-radius: 999px;
  border: none;
  font-size: 11.5px;
  font-weight: 500;
  line-height: 1;
  cursor: pointer;
  flex-shrink: 0;
  transition: background-color 0.15s ease, transform 0.12s ease, opacity 0.15s ease;
}

.pill-action-btn.ink {
  background: #0f172a;
  color: #ffffff;
}

.pill-action-btn.ink:hover:not(:disabled) {
  background: #1e293b;
}

.pill-action-btn.danger {
  background: #dc2626;
  color: #ffffff;
}

.pill-action-btn.danger:hover:not(:disabled) {
  background: #b91c1c;
}

.pill-action-btn:active:not(:disabled) {
  transform: scale(0.96);
}

.pill-action-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.pill-arrow {
  font-size: 13px;
  line-height: 1;
  opacity: 0.78;
  transform: translateY(-0.5px);
}

.top-pill.info {
  background: rgba(255, 255, 255, 0.9);
  border: 1px solid rgba(15, 23, 42, 0.08);
  color: #334155;
}

.top-pill.success {
  background: rgba(236, 253, 245, 0.92);
  border: 1px solid rgba(16, 185, 129, 0.25);
  color: #065f46;
}

.top-pill.danger {
  background: rgba(254, 242, 242, 0.94);
  border: 1px solid rgba(239, 68, 68, 0.22);
  color: #b91c1c;
}

/* 底部浅色悬浮工具条 */
.hud-dock {
  position: absolute;
  left: 50%;
  bottom: 16px;
  transform: translateX(-50%);
  z-index: 8;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 6px 12px;
  border-radius: 12px;
  background: rgba(245, 246, 248, 0.9);
  backdrop-filter: blur(12px);
  border: 1px solid rgba(15, 23, 42, 0.09);
  box-shadow: 0 6px 18px rgba(15, 23, 42, 0.09);
  white-space: nowrap;
  max-width: calc(100% - 24px);
}

.dock-sep {
  width: 1px;
  height: 16px;
  background: rgba(15, 23, 42, 0.1);
  flex-shrink: 0;
}

.dock-views {
  display: inline-flex;
  align-items: center;
  gap: 2px;
  padding: 2px;
  border-radius: 8px;
  background: rgba(15, 23, 42, 0.06);
}

.dock-views :deep(.ant-radio-button-wrapper) {
  height: 24px;
  line-height: 22px;
  padding: 0 9px;
  border: none !important;
  border-radius: 6px !important;
  background: transparent;
  color: #475569;
  font-size: 12px;
  font-weight: 500;
  box-shadow: none !important;
  transition: background-color 0.15s ease, color 0.15s ease, box-shadow 0.15s ease;
}

.dock-views :deep(.ant-radio-button-wrapper::before) {
  display: none !important;
}

.dock-views :deep(.ant-radio-button-wrapper:hover) {
  color: #0f172a;
  background: rgba(255, 255, 255, 0.6);
}

.dock-views :deep(.ant-radio-button-wrapper-checked) {
  background: #0f172a !important;
  color: #ffffff !important;
  font-weight: 600;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.2) !important;
}

.dock-check {
  color: #475569;
  font-size: 12px;
  margin-inline-start: 0 !important;
}

.dock-check :deep(.ant-checkbox + span) {
  padding-inline-start: 5px;
  padding-inline-end: 0;
}

.freeze-label {
  font-size: 12px;
  color: #475569;
}

/* 右侧示教动作序列（干净克制的平铺列表） */
.teach-panel {
  height: 100%;
  display: flex;
  flex-direction: column;
  min-height: 0;
}

.action-scroll {
  flex: 1;
  min-height: 0;
  overflow-y: auto;
  margin: 0 -8px;
  padding: 0 8px;
  scrollbar-width: thin;
  scrollbar-color: rgba(148, 163, 184, 0.35) transparent;
}

.action-list {
  display: flex;
  flex-direction: column;
}

.action-item {
  padding: 9px 8px;
  border-radius: 8px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.05);
  cursor: pointer;
  transition: background-color 0.14s ease;
}

.action-item:last-child {
  border-bottom: none;
}

.action-item:hover {
  background: #eceff3;
}

.action-item.active {
  background: #e6ebf1;
  box-shadow: inset 2.5px 0 0 #242933;
}

.action-head {
  display: flex;
  align-items: center;
  gap: 8px;
}

.action-index {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: #94a3b8;
  flex-shrink: 0;
}

.action-name {
  font-size: 13px;
  font-weight: 500;
  color: #0f172a;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  flex: 1;
  min-width: 0;
}

.lock-pill {
  font-size: 10px;
  font-weight: 500;
  padding: 1px 6px;
  border-radius: 4px;
  background: #f1f5f9;
  color: #64748b;
  flex-shrink: 0;
}

.action-buttons {
  display: flex;
  align-items: center;
  gap: 2px;
  flex-shrink: 0;
}

.position-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  margin-top: 7px;
  padding-left: 22px;
}

.pos-chip {
  font-size: 10.5px;
  font-family: var(--font-mono);
  padding: 1px 6px;
  border-radius: 4px;
  background: #f1f5f9;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

/* 示教播放底栏 */
.teach-playbar {
  margin-top: 10px;
  padding-top: 12px;
  border-top: 1px solid rgba(15, 23, 42, 0.07);
  display: flex;
  flex-direction: column;
  gap: 9px;
  flex-shrink: 0;
}

.play-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

.play-label {
  font-size: 11.5px;
  color: #64748b;
  flex-shrink: 0;
}

.play-unit {
  font-size: 10.5px;
  color: #94a3b8;
  margin-left: -3px;
}

.speed-slider {
  flex: 1;
  margin: 0 6px !important;
}

.speed-pill {
  border: 1px solid rgba(15, 23, 42, 0.1);
  background: #f8fafc;
  color: #334155;
  font-size: 11px;
  font-weight: 600;
  border-radius: 6px;
  padding: 1px 6px;
  cursor: pointer;
  font-variant-numeric: tabular-nums;
}

.speed-pill:hover {
  background: #f1f5f9;
}

.num-input {
  width: 66px;
}

.num-input.small {
  width: 46px;
}

.play-progress-row {
  display: flex;
  align-items: center;
  gap: 8px;
}

.play-track {
  flex: 1;
  height: 3px;
  border-radius: 999px;
  background: #f1f5f9;
  overflow: hidden;
}

.play-fill {
  height: 100%;
  border-radius: 999px;
  background: #1677ff;
  transition: width 0.2s ease;
}

.play-fill.err {
  background: #ef4444;
}

.play-text {
  font-size: 11px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

/* 姿态校准抽屉 */
.calib-camera {
  margin-bottom: 12px;
}

.calib-camera img,
.calib-camera-empty {
  display: block;
  width: 100%;
  aspect-ratio: 4 / 3;
  object-fit: cover;
  border: 1px solid var(--border);
  border-radius: 6px;
  background: #111;
}

.calib-camera-empty {
  display: flex;
  align-items: center;
  justify-content: center;
  color: #64748b;
  font-size: 12px;
}

.calib-camera-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  margin-top: 6px;
  font-size: 12px;
  color: var(--text-secondary);
}

.calib-rows {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.calib-row {
  padding: 8px 10px;
  border: 1px solid var(--border);
  border-radius: 8px;
  background: var(--surface-muted);
}

.calib-row .joint-name {
  color: var(--text);
}

.calib-row .joint-id {
  background: #e8f0fe;
  color: var(--primary);
}

.calib-row-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 6px;
  font-size: 12px;
}

.calib-live {
  font-size: 11px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
  text-align: right;
}

.calib-controls {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
}

.calib-controls :deep(.ant-input-number) {
  width: 88px;
}

.calib-unit {
  color: var(--text-secondary);
}

.calib-row :deep(.ant-slider) {
  margin: 6px 4px 2px;
}

.calib-quick {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-top: 2px;
  font-size: 11px;
  color: var(--text-tertiary);
}

.calib-gripper {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  margin-top: 6px;
  font-size: 12px;
  color: var(--text-secondary);
}

.calib-gripper :deep(.ant-input-number) {
  width: 78px;
}

.calib-arrow {
  color: var(--text-tertiary);
}

.calib-actions {
  position: sticky;
  bottom: 0;
  display: flex;
  justify-content: flex-end;
  gap: 8px;
  margin-top: 16px;
  padding-top: 10px;
  background: var(--surface);
  border-top: 1px solid var(--border);
}

@media (max-width: 1100px) {
  .home-workbench {
    grid-template-columns: 244px minmax(0, 1fr) 276px;
  }
}

@media (max-width: 820px) {
  .home-workbench {
    grid-template-columns: 1fr;
  }
  .inspector-col {
    display: none;
  }
}
</style>
