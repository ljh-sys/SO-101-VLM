<template>
  <AppHeader
    :connected="connected"
    :status-text="headerStatus"
  />

  <main class="arm-fullscreen">
    <!-- 全屏 3D 机械臂舞台 -->
    <div class="arm-viewport-bg">
      <RobotViewer
        ref="viewerRef"
        :ticks="displayTicks"
        :calibration="calibration"
        :show-grid="showGrid"
        :show-axes="showAxes"
      />
    </div>

    <!-- 左侧悬浮 HUD：末端位姿 + （可选）姿态预览滑杆 -->
    <aside class="hud-left">
      <section class="hud-panel">
        <header class="hud-head">
          <span class="hud-title">末端位姿 (TCP)</span>
        </header>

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
      </section>

      <section v-if="freeze" class="hud-panel preview-panel">
        <header class="hud-head">
          <span class="hud-title">关节姿态预览</span>
          <a-button size="small" type="link" class="hud-link" @click="freeze = false">恢复实时</a-button>
        </header>

        <div class="preview-list">
          <div v-for="row in previewRows" :key="row.sid" class="preview-row">
            <div class="preview-head">
              <span class="joint-name"><span class="joint-id">{{ row.sid }}</span>{{ row.label }}</span>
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
    </aside>

    <!-- 右侧悬浮 HUD：6 轴实时关节遥测 -->
    <aside class="hud-right">
      <section class="hud-panel">
        <header class="hud-head">
          <span class="hud-title">关节遥测</span>
        </header>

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
              <span>{{ row.temp === null ? '—' : `${row.temp}℃` }}</span>
              <span>{{ row.voltage === null ? '—' : `${row.voltage.toFixed(1)}V` }}</span>
              <a-tooltip v-if="connected && row.error" :title="describeServoError(row.error)">
                <a-tag color="error" class="compact-tag">故障</a-tag>
              </a-tooltip>
            </div>
          </div>
        </div>
      </section>
    </aside>

    <!-- 底部居中悬浮控制条 -->
    <div class="hud-dock">
      <a-radio-group v-model:value="viewMode" size="small" button-style="solid" class="dock-views">
        <a-radio-button value="iso">等轴测</a-radio-button>
        <a-radio-button value="front">正面</a-radio-button>
        <a-radio-button value="side">侧面</a-radio-button>
        <a-radio-button value="top">俯视</a-radio-button>
      </a-radio-group>

      <span class="dock-sep" />

      <a-checkbox v-model:checked="showGrid" class="dock-check">网格</a-checkbox>
      <a-checkbox v-model:checked="showAxes" class="dock-check">坐标轴</a-checkbox>

      <span class="dock-sep" />

      <a-button size="small" class="dock-btn" @click="resetView">复位视角</a-button>
      <a-button size="small" class="dock-btn" @click="fitView">贴合姿态</a-button>

      <span class="dock-sep" />

      <span class="freeze-label">预览</span>
      <a-switch v-model:checked="freeze" size="small" />

      <a-button size="small" type="primary" class="dock-primary" @click="openCalibration">
        姿态校准
      </a-button>
    </div>
  </main>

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

function openCalibration(): void {
  calibOpen.value = true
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
.arm-fullscreen {
  position: relative;
  width: 100%;
  height: calc(100vh - 56px);
  overflow: hidden;
  background: #0b101b;
}

.arm-viewport-bg {
  position: absolute;
  inset: 0;
}

.arm-viewport-bg :deep(.robot-viewer) {
  width: 100%;
  height: 100%;
  min-height: 0;
  border-radius: 0;
}

.hud-left,
.hud-right {
  position: absolute;
  top: 14px;
  bottom: 72px;
  z-index: 6;
  display: flex;
  flex-direction: column;
  gap: 10px;
  pointer-events: none;
}

.hud-left {
  left: 14px;
  width: 266px;
}

.hud-right {
  right: 14px;
  width: 274px;
}

.hud-panel {
  pointer-events: auto;
  background: rgba(15, 23, 42, 0.72);
  backdrop-filter: blur(14px);
  border: 1px solid rgba(148, 163, 184, 0.18);
  border-radius: 12px;
  padding: 12px;
  color: #e2e8f0;
  box-shadow: 0 10px 28px rgba(2, 6, 23, 0.42);
}

.preview-panel {
  flex: 1;
  min-height: 0;
  overflow-y: auto;
}

.hud-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 10px;
}

.hud-title {
  font-size: 13px;
  font-weight: 600;
  color: #f8fafc;
  letter-spacing: 0.01em;
}

.hud-link {
  padding: 0;
  height: auto;
  font-size: 12px;
}

.compact-tag {
  margin-inline-end: 0;
}

.pose-grid {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 7px;
}

.pose-box {
  background: rgba(30, 41, 59, 0.62);
  border: 1px solid rgba(148, 163, 184, 0.14);
  border-radius: 8px;
  padding: 6px 8px;
  display: flex;
  flex-direction: column;
  gap: 1px;
}

.pose-label {
  font-size: 10px;
  color: #94a3b8;
}

.pose-val {
  font-size: 15px;
  font-weight: 600;
  color: #f8fafc;
  font-variant-numeric: tabular-nums;
}

.pose-val small {
  margin-left: 2px;
  font-size: 10px;
  font-weight: 400;
  color: #94a3b8;
}

.preview-list {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.preview-row {
  padding: 1px 0;
}

.preview-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 11px;
}

.preview-value {
  color: #cbd5e1;
  font-variant-numeric: tabular-nums;
}

.preview-row :deep(.ant-slider) {
  margin: 4px 4px 8px;
}

.empty-hint {
  padding: 12px;
  text-align: center;
  color: #94a3b8;
  font-size: 12px;
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 7px;
}

.joint-row {
  padding: 7px 9px;
  border: 1px solid rgba(148, 163, 184, 0.14);
  border-radius: 8px;
  background: rgba(30, 41, 59, 0.56);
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
  color: #e2e8f0;
}

.joint-id {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 17px;
  height: 17px;
  border-radius: 4px;
  background: rgba(59, 130, 246, 0.25);
  color: #93c5fd;
  font-size: 11px;
  font-weight: 700;
}

.joint-reading {
  display: inline-flex;
  align-items: baseline;
  gap: 6px;
  font-variant-numeric: tabular-nums;
}

.tick-val {
  font-weight: 600;
  color: #f8fafc;
}

.deg-val {
  color: #94a3b8;
  min-width: 44px;
  text-align: right;
  font-size: 11px;
}

.joint-bar {
  height: 3px;
  margin: 5px 0 4px;
  border-radius: 2px;
  background: rgba(148, 163, 184, 0.2);
  overflow: hidden;
}

.joint-bar-fill {
  display: block;
  height: 100%;
  border-radius: 2px;
  background: linear-gradient(90deg, #38bdf8, #3b82f6);
  transition: width 0.08s linear;
}

.joint-meta {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 10px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

/* 底部居中悬浮控制条（乐白风格） */
.hud-dock {
  position: absolute;
  left: 50%;
  bottom: 16px;
  transform: translateX(-50%);
  z-index: 8;
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 7px 14px;
  border-radius: 14px;
  background: rgba(15, 23, 42, 0.8);
  backdrop-filter: blur(14px);
  border: 1px solid rgba(148, 163, 184, 0.2);
  box-shadow: 0 12px 32px rgba(2, 6, 23, 0.5);
  white-space: nowrap;
  max-width: calc(100vw - 28px);
  overflow-x: auto;
  scrollbar-width: none;
}

.hud-dock::-webkit-scrollbar {
  display: none;
}

.dock-sep {
  width: 1px;
  height: 16px;
  background: rgba(148, 163, 184, 0.25);
  flex-shrink: 0;
}

.dock-check {
  color: #e2e8f0;
  font-size: 12px;
  margin-inline-start: 0 !important;
}

.dock-check :deep(.ant-checkbox + span) {
  padding-inline-start: 5px;
  padding-inline-end: 0;
}

.dock-btn {
  background: rgba(30, 41, 59, 0.85);
  border-color: rgba(148, 163, 184, 0.28);
  color: #e2e8f0;
}

.dock-btn:hover {
  background: rgba(51, 65, 85, 0.9);
  border-color: #60a5fa;
  color: #ffffff;
}

.dock-views :deep(.ant-radio-button-wrapper) {
  background: rgba(30, 41, 59, 0.8);
  border-color: rgba(148, 163, 184, 0.25);
  color: #cbd5e1;
}

.dock-views :deep(.ant-radio-button-wrapper-checked) {
  background: #1677ff;
  border-color: #1677ff;
  color: #ffffff;
}

.freeze-label {
  font-size: 12px;
  color: #cbd5e1;
}

.dock-primary {
  font-weight: 600;
}

/* 校准抽屉内部保持清爽浅色 */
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

@media (max-width: 960px) {
  .hud-left {
    width: 220px;
  }
  .hud-right {
    width: 230px;
  }
}

@media (max-width: 720px) {
  .hud-left,
  .hud-right {
    display: none;
  }
}
</style>
