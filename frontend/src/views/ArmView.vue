<template>
  <AppHeader
    :connected="connected"
    :status-text="headerStatus"
  />

  <main class="page arm-page">
    <div class="arm-layout">
      <section class="viewer-col">
        <a-card :bordered="false" size="small" class="panel-card viewer-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">机械臂姿态仿真</span>
              <a-tag v-if="freeze" color="purple" class="compact-tag">预览模式</a-tag>
              <a-tag v-else-if="socketState !== 'open'" color="orange" class="compact-tag">数据流重连中</a-tag>
              <a-tag v-else-if="!connected" color="orange" class="compact-tag">串口未连接</a-tag>
              <a-tag v-else color="green" class="compact-tag">实时 25Hz</a-tag>
            </div>
          </template>
          <template #extra>
            <span class="source-label">/ws · {{ socketState === 'open' ? 'WebSocket' : '等待连接' }}</span>
          </template>

          <div class="viewer-stage">
            <RobotViewer
              ref="viewerRef"
              :ticks="displayTicks"
              :calibration="calibration"
              :show-grid="showGrid"
              :show-axes="showAxes"
            />
          </div>

          <div class="viewer-toolbar">
            <a-radio-group v-model:value="viewMode" size="small">
              <a-radio-button value="iso">等轴测</a-radio-button>
              <a-radio-button value="front">正面</a-radio-button>
              <a-radio-button value="side">侧面</a-radio-button>
              <a-radio-button value="top">俯视</a-radio-button>
            </a-radio-group>

            <div class="toolbar-right">
              <a-checkbox v-model:checked="showGrid">网格</a-checkbox>
              <a-checkbox v-model:checked="showAxes">坐标轴</a-checkbox>
              <a-button size="small" @click="resetView">复位视角</a-button>
              <a-button size="small" @click="fitView">贴合姿态</a-button>
              <a-button size="small" type="dashed" @click="openCalibration">姿态校准</a-button>
              <span class="toolbar-sep" />
              <span class="freeze-label">姿态预览</span>
              <a-switch v-model:checked="freeze" size="small" />
            </div>
          </div>
        </a-card>

        <a-card
          v-if="freeze"
          :bordered="false"
          size="small"
          class="panel-card preview-card"
        >
          <template #title>
            <div class="card-head">
              <span class="card-title">关节姿态预览</span>
              <a-tag color="purple" class="compact-tag">仅驱动 3D 模型</a-tag>
            </div>
          </template>
          <template #extra>
            <a-button size="small" type="link" @click="freeze = false">恢复实时</a-button>
          </template>

          <div class="preview-note">
            拖动滑杆只改变三维预览姿态，不会向真实机械臂下发任何指令。
          </div>

          <div class="preview-list">
            <div v-for="row in previewRows" :key="row.sid" class="preview-row">
              <div class="preview-head">
                <span class="joint-name"><span class="joint-id">{{ row.sid }}</span>{{ row.label }}</span>
                <span class="preview-value">
                  {{ row.tick }} tick · {{ row.deg.toFixed(1) }}°
                  <template v-if="row.sid === 6"> · 开度 {{ gripperPreviewPct(row.tick) }}%</template>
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
        </a-card>
      </section>

      <aside class="info-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">末端位姿 (TCP)</span>
              <a-tag :color="holding ? 'success' : 'default'" class="compact-tag">
                {{ holding ? '已夹持' : '未夹持' }}
              </a-tag>
              <a-tag color="blue" class="compact-tag">夹爪 {{ gripperPctText }}</a-tag>
            </div>
          </template>

          <div class="pose-grid">
            <div class="pose-box">
              <span class="pose-label">X 前方</span>
              <span class="pose-val">{{ formatMm(tcp?.x_mm) }}<small>mm</small></span>
            </div>
            <div class="pose-box">
              <span class="pose-label">Y +左/-右</span>
              <span class="pose-val">{{ formatMm(tcp?.y_mm) }}<small>mm</small></span>
            </div>
            <div class="pose-box">
              <span class="pose-label">Z 高度</span>
              <span class="pose-val">{{ formatMm(tcp?.z_mm) }}<small>mm</small></span>
            </div>
            <div class="pose-box">
              <span class="pose-label">Pitch</span>
              <span class="pose-val">{{ formatDeg(tcp?.pitch_deg) }}<small>°</small></span>
            </div>
            <div class="pose-box">
              <span class="pose-label">Roll</span>
              <span class="pose-val">{{ formatDeg(tcp?.roll_deg) }}<small>°</small></span>
            </div>
            <div class="pose-box">
              <span class="pose-label">夹爪刻度</span>
              <span class="pose-val">{{ tcp ? tcp.gripper_tick : '—' }}<small>tick</small></span>
            </div>
          </div>

          <div class="pose-foot">
            <span>{{ freeze ? '实时遥测（左侧 3D 为预览姿态）' : '位姿为后端 URDF 正解，随 WebSocket 实时刷新' }}</span>
            <a-tag :color="connected ? 'green' : 'default'" class="compact-tag">
              {{ connected ? '串口已连接' : '串口未连接' }}
            </a-tag>
          </div>
        </a-card>

        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">关节遥测</span>
              <a-tag color="default" class="compact-tag">{{ onlineJointCount }}/6 在线</a-tag>
              <a-tooltip title="舵机原始刻度角度，未应用三维姿态标定">
                <a-tag class="compact-tag">原始角度</a-tag>
              </a-tooltip>
            </div>
          </template>

          <div v-if="!jointRows.length" class="empty-hint">未读取到舵机遥测</div>

          <div class="joint-list">
            <div v-for="row in jointRows" :key="row.sid" class="joint-row">
              <div class="joint-main">
                <span class="joint-name"><span class="joint-id">{{ row.sid }}</span>{{ row.label }}</span>
                <span class="joint-reading">
                  <span class="tick-val">{{ row.tick ?? '—' }}</span>
                  <span class="deg-val">{{ row.deg === null ? '—' : `${row.deg.toFixed(1)}°` }}</span>
                </span>
              </div>
              <div class="joint-bar">
                <span class="joint-bar-fill" :style="{ width: `${row.pct}%` }" />
              </div>
              <div class="joint-meta">
                <span>{{ row.temp === null ? '温度 —' : `温度 ${row.temp}℃` }}</span>
                <span>{{ row.voltage === null ? '电压 —' : `电压 ${row.voltage.toFixed(1)}V` }}</span>
                <a-tooltip v-if="row.error" :title="describeServoError(row.error)">
                  <a-tag color="error" class="compact-tag">故障</a-tag>
                </a-tooltip>
              </div>
            </div>
          </div>
        </a-card>
      </aside>
    </div>
  </main>

  <a-drawer
    v-model:open="calibOpen"
    title="三维姿态校准"
    placement="right"
    :width="480"
    :content-wrapper-style="{ maxWidth: '100vw' }"
    destroy-on-close
  >
    <div class="calib-note">
      仅修正三维显示的刻度映射，不会改变控制指令、TCP 正解或真实机械臂运动。
    </div>
    <div class="calib-tip">
      先把真实机械臂摆到有代表性的姿态并刷新实拍，对照左侧 3D 逐轴调整方向与零位；
      夹爪需分别闭合和张开，再设置两端对应的 URDF 角度。保存后所有客户端共用。
      若腕翻整体相差约 90°，可直接使用第 5 轴的 <strong>-90° / +90°</strong> 快捷按钮。
    </div>

    <div class="calib-camera">
      <img v-if="calibCameraUrl" :src="calibCameraUrl" alt="实拍参考">
      <div v-else class="calib-camera-empty">暂无实拍</div>
      <div class="calib-camera-bar">
        <span>实拍参考</span>
        <a-button size="small" @click="refreshCalibCamera">刷新画面</a-button>
      </div>
    </div>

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
        <div class="calib-gripper-tip">
          把实机夹爪分别置于完全闭合/完全张开状态，点「取当前」记录刻度，再把对应 URDF 角度调到与实机一致。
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
import {
  App as AntApp,
  Button as AButton,
  Card as ACard,
  Checkbox as ACheckbox,
  Drawer as ADrawer,
  InputNumber as AInputNumber,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Slider as ASlider,
  Switch as ASwitch,
  Tag as ATag,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import RobotViewer from '../components/RobotViewer.vue'
import { api, errorMessage } from '../api'
import {
  GRIPPER_OPEN_TICK,
  calibratedDegFromTick,
  defaultArmViewCalibration,
  normalizeArmViewCalibration,
} from '../armCalibration'
import type { ArmViewCalibration } from '../armCalibration'
import { describeServoError } from '../servoError'
import { CENTER, JOINT_LABELS, JOINT_SHORT_LABELS, POSITION_RANGE } from '../joints'
import type { ServoState, SocketMessage, TcpPose } from '../types'

type ViewMode = 'iso' | 'front' | 'side' | 'top'
type SocketState = 'connecting' | 'open' | 'closed'

const JOINT_IDS = [1, 2, 3, 4, 5, 6] as const
// 与后端 kinematics.py 的夹爪持物检测阈值保持一致
const GRIPPER_HOLD_MIN = 1535
const GRIPPER_HOLD_MAX = 2730
// 与后端 SAFE_HOME_TICKS 一致，用于尚未收到遥测时的预览初始姿态
const FALLBACK_TICKS: Record<string, number> = {
  1: 2048,
  2: 1852,
  3: 2261,
  4: 3054,
  5: 2048,
  6: GRIPPER_OPEN_TICK,
}

const { message } = AntApp.useApp()

const viewerRef = ref<InstanceType<typeof RobotViewer> | null>(null)

const viewMode = ref<ViewMode>('iso')
const showGrid = ref(true)
const showAxes = ref(true)
const freeze = ref(false)

const connected = ref(false)
const socketState = ref<SocketState>('connecting')
const servos = ref<Record<string, ServoState>>({})
const tcp = ref<TcpPose | null>(null)
const previewTicks = ref<Record<string, number>>({ ...FALLBACK_TICKS })
// 仅在六轴齐备时更新，避免瞬时读失败导致模型跳到默认中心位
const stableTicks = ref<Record<string, number>>({})

const calibration = ref<ArmViewCalibration>(defaultArmViewCalibration())
const calibOpen = ref(false)
const calibLoading = ref(false)
const calibSaving = ref(false)
const calibCameraUrl = ref('')
const calibRows = JOINT_IDS.filter((sid) => sid <= 5).map((sid) => ({
  sid,
  label: JOINT_LABELS[sid] || `ID ${sid}`,
}))

let socket: WebSocket | null = null
let reconnectTimer: ReturnType<typeof setTimeout> | null = null

const headerStatus = computed(() => {
  if (socketState.value !== 'open') return '数据流重连中'
  if (!connected.value) return '串口未连接'
  return freeze.value ? '姿态预览' : '实时同步 25Hz'
})

const liveTicks = computed<Record<string, number>>(() => {
  const out: Record<string, number> = {}
  for (const [sid, servo] of Object.entries(servos.value)) {
    if (servo.position !== null && servo.position !== undefined) out[sid] = servo.position
  }
  return out
})

const displayTicks = computed(() => (freeze.value ? previewTicks.value : stableTicks.value))

const onlineJointCount = computed(
  () => JOINT_IDS.filter((sid) => liveTicks.value[String(sid)] !== undefined).length
)

const jointRows = computed(() => JOINT_IDS.map((sid) => {
  const servo = servos.value[String(sid)]
  const tick = servo?.position ?? null
  return {
    sid,
    label: JOINT_LABELS[sid] || `ID ${sid}`,
    tick,
    deg: tick === null ? null : rawTickToDeg(tick),
    temp: servo?.temperature ?? null,
    voltage: servo?.voltage ?? null,
    error: servo?.error ?? null,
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

const gripperPctText = computed(() => {
  const pct = tcp.value?.gripper_pct
  return pct === null || pct === undefined ? '—' : `${pct}%`
})

const holding = computed(() => {
  const tick = tcp.value?.gripper_tick
  return tick !== undefined && tick >= GRIPPER_HOLD_MIN && tick <= GRIPPER_HOLD_MAX
})

function rawTickToDeg(tick: number): number {
  return ((tick - CENTER) * 360) / 4096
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

type NumberInput = number | string | null | [number, number]
interface CalibrationResponse {
  ok: boolean
  calibration: unknown
}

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

function refreshCalibCamera(): void {
  calibCameraUrl.value = `/api/camera/snapshot?t=${Date.now()}`
}

function openCalibration(): void {
  calibOpen.value = true
  refreshCalibCamera()
}

async function loadCalibration(silent = false): Promise<void> {
  calibLoading.value = true
  try {
    const res = await api<CalibrationResponse>('/api/settings/arm-view')
    calibration.value = normalizeArmViewCalibration(res.calibration)
    if (!silent) message.success('已读取三维姿态标定')
  } catch (err) {
    if (!silent) message.error(`读取三维姿态标定失败: ${errorMessage(err)}`)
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
    message.success('三维姿态标定已保存')
  } catch (err) {
    message.error(`保存三维姿态标定失败: ${errorMessage(err)}`)
  } finally {
    calibSaving.value = false
  }
}

function resetCalibration(): void {
  calibration.value = defaultArmViewCalibration()
  message.info('已恢复默认映射，点击保存后持久化')
}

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
      if (msg.connected !== undefined) connected.value = msg.connected
      if (msg.servos) {
        servos.value = msg.servos
        const next: Record<string, number> = {}
        for (const [sid, servo] of Object.entries(msg.servos)) {
          if (servo.position !== null && servo.position !== undefined) next[sid] = servo.position
        }
        if (JOINT_IDS.every((sid) => next[String(sid)] !== undefined)) stableTicks.value = next
      }
      tcp.value = msg.pose ?? null
    } catch {
      // 丢弃无法解析的帧，等待下一帧
    }
  }
  ws.onclose = () => {
    if (socket === ws) socket = null
    socketState.value = 'closed'
    connected.value = false
    servos.value = {}
    tcp.value = null
    scheduleReconnect()
  }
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

onMounted(() => {
  openSocket()
  void loadCalibration(true)
})

onBeforeUnmount(() => {
  closeSocket()
})
</script>

<style scoped>
.arm-page {
  max-width: 1480px;
}

.arm-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 400px;
  gap: 16px;
  align-items: start;
}

.viewer-col,
.info-col {
  min-width: 0;
}

.panel-card {
  margin-bottom: 14px;
}

.card-head {
  display: flex;
  align-items: center;
  gap: 8px;
}

.card-title {
  font-weight: 600;
  font-size: 14px;
}

.compact-tag {
  margin-inline-end: 0;
}

.source-label {
  font-size: 12px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.viewer-stage {
  height: clamp(420px, calc(100vh - 280px), 780px);
  border-radius: 6px;
  overflow: hidden;
}

.viewer-toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 10px;
  padding-top: 10px;
}

.toolbar-right {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 10px;
  font-size: 12px;
  color: var(--text-secondary);
}

.toolbar-sep {
  width: 1px;
  height: 16px;
  background: var(--border);
}

.freeze-label {
  font-size: 12px;
  color: var(--text-secondary);
}

.preview-note {
  margin-bottom: 8px;
  padding: 6px 10px;
  border-radius: 6px;
  background: #f5f0ff;
  border: 1px solid #e9ddff;
  font-size: 12px;
  color: #6b21a8;
}

.preview-list {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.preview-row {
  padding: 2px 0;
}

.preview-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  font-size: 12px;
}

.preview-value {
  color: var(--text-secondary);
  font-variant-numeric: tabular-nums;
}

.preview-row :deep(.ant-slider) {
  margin: 6px 4px 10px;
}

.pose-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 8px;
}

.pose-box {
  background: var(--surface-muted);
  border: 1px solid var(--border);
  border-radius: 6px;
  padding: 8px 6px;
  text-align: center;
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.pose-label {
  font-size: 11px;
  color: var(--text-tertiary);
}

.pose-val {
  font-size: 16px;
  font-weight: 600;
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.pose-val small {
  margin-left: 2px;
  font-size: 10px;
  font-weight: 400;
  color: var(--text-tertiary);
}

.pose-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-top: 10px;
  font-size: 11px;
  color: var(--text-tertiary);
}

.empty-hint {
  padding: 16px;
  text-align: center;
  color: var(--text-tertiary);
  font-size: 12px;
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.joint-row {
  padding: 8px 10px;
  border: 1px solid var(--border);
  border-radius: 6px;
  background: var(--surface-muted);
}

.joint-main {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 12px;
}

.joint-name {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  color: var(--text);
}

.joint-id {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 18px;
  height: 18px;
  border-radius: 4px;
  background: #e8f0fe;
  color: var(--primary);
  font-size: 11px;
  font-weight: 700;
}

.joint-reading {
  display: inline-flex;
  align-items: baseline;
  gap: 8px;
  font-variant-numeric: tabular-nums;
}

.tick-val {
  font-weight: 600;
  color: var(--text);
}

.deg-val {
  color: var(--text-secondary);
  min-width: 48px;
  text-align: right;
}

.joint-bar {
  height: 3px;
  margin: 6px 0 4px;
  border-radius: 2px;
  background: #e4e8ef;
  overflow: hidden;
}

.joint-bar-fill {
  display: block;
  height: 100%;
  border-radius: 2px;
  background: linear-gradient(90deg, #69b1ff, #1677ff);
  transition: width 0.08s linear;
}

.joint-meta {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 11px;
  color: var(--text-tertiary);
}

.calib-note {
  padding: 8px 10px;
  margin-bottom: 8px;
  border-radius: 6px;
  background: #f5f0ff;
  border: 1px solid #e9ddff;
  font-size: 12px;
  color: #6b21a8;
}

.calib-tip {
  margin-bottom: 12px;
  font-size: 12px;
  line-height: 1.6;
  color: var(--text-tertiary);
}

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

.calib-gripper-tip {
  margin-top: 6px;
  font-size: 11px;
  line-height: 1.5;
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
  .arm-layout {
    grid-template-columns: 1fr;
  }
  .viewer-stage {
    height: 420px;
  }
}

@media (max-width: 640px) {
  .viewer-stage {
    height: 320px;
  }
  .viewer-toolbar {
    align-items: flex-start;
    flex-direction: column;
  }
  .pose-grid {
    grid-template-columns: repeat(2, 1fr);
  }
}
</style>
