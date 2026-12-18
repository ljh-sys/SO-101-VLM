<template>
  <div class="posture-page">
    <!-- 已完成态：仅展示精简参数卡片，不加载 3D 与 WebSocket -->
    <div v-if="initialLoaded && isSummaryMode" class="posture-summary-wrap">
      <a-card :bordered="false" size="small" class="panel-card summary-card">
        <template #title>
          <div class="head-row">
            <span class="card-title">姿态校准</span>
            <span class="summary-badge">已生效</span>
            <span v-if="updatedAt" class="live-meta">{{ updatedAt }}</span>
          </div>
        </template>
        <template #extra>
          <a-space :size="8" wrap>
            <a-button
              size="small"
              :type="eepromAlignment?.needs_align ? 'primary' : 'default'"
              :loading="aligning"
              :disabled="!eepromAlignment?.available"
              @click="autoAlignFromEeprom"
            >
              按硬件限位自动对齐
            </a-button>
            <a-button size="small" :type="eepromAlignment?.needs_align ? 'default' : 'primary'" @click="enterEditMode">
              查看并修改
            </a-button>
            <a-button size="small" @click="goNextEndEffector">
              下一步：夹爪标定
            </a-button>
          </a-space>
        </template>

        <div
          class="eeprom-status-strip"
          :class="eepromAlignment?.available ? (eepromAlignment.needs_align ? 'warn' : 'ok') : 'idle'"
        >
          <span class="eeprom-dot" />
          <span class="eeprom-status-text">
            <template v-if="eepromAlignment?.available && eepromAlignment.needs_align">
              硬件零位偏差 {{ eepromAlignment.max_delta_deg }}°
            </template>
            <template v-else-if="eepromAlignment?.available">
              硬件零位已对齐
            </template>
            <template v-else>
              连接机械臂后可自动对齐硬件零位
            </template>
          </span>
          <a-button
            v-if="eepromAlignment?.available && eepromAlignment.needs_align"
            size="small"
            type="primary"
            :loading="aligning"
            @click="autoAlignFromEeprom"
          >
            一键对齐
          </a-button>
        </div>

        <div class="summary-joint-grid">
          <div
            v-for="row in JOINT_ROWS"
            :key="row.sid"
            class="summary-joint-item"
            :class="{ 'has-delta': jointNeedsAlign(row.sid) }"
          >
            <div class="summary-joint-top">
              <span class="joint-id">{{ row.sid }}</span>
              <span class="summary-joint-label">{{ row.label }}</span>
              <span
                class="dir-chip"
                :class="{ reversed: calibration.joints[String(row.sid)].sign === -1 }"
              >
                {{ calibration.joints[String(row.sid)].sign === -1 ? '反向' : '正向' }}
              </span>
            </div>
            <div class="summary-joint-val-row">
              <span class="summary-joint-val">
                {{ formatOffset(calibration.joints[String(row.sid)].offset_deg) }}
              </span>
              <span v-if="jointNeedsAlign(row.sid)" class="joint-rec-pill">
                → {{ formatOffset(eepromAlignment?.recommended_offsets?.[String(row.sid)] ?? 0) }}
              </span>
            </div>
            <div class="joint-gauge-track" aria-hidden="true">
              <span class="joint-gauge-mid" />
              <span class="joint-gauge-fill" :style="jointGaugeStyle(calibration.joints[String(row.sid)].offset_deg)" />
            </div>
          </div>
        </div>

        <div class="summary-meta-line">
          <span>3D 夹爪映射：闭合 {{ calibration.gripper.closed_tick }} · 张开 {{ calibration.gripper.open_tick }} tick</span>
          <a-button size="small" type="link" class="summary-refresh-btn" :loading="loading" @click="loadCalibration(false)">
            刷新
          </a-button>
        </div>
      </a-card>
    </div>

    <!-- 编辑态（未配置或主动点击「查看并修改」时才挂载 3D 与 25Hz WebSocket） -->
    <div v-else-if="initialLoaded" class="posture-layout">
      <!-- 左侧：实时 3D 机械臂对照视口 -->
      <section class="viewer-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">实时 3D 姿态对照</span>
              <span v-if="updatedAt" class="live-meta">更新于 {{ updatedAt }}</span>
            </div>
          </template>
          <template #extra>
            <a-space :size="6">
              <a-radio-group v-model:value="viewMode" size="small" @change="applyViewMode">
                <a-radio-button value="iso">等轴</a-radio-button>
                <a-radio-button value="front">正</a-radio-button>
                <a-radio-button value="side">侧</a-radio-button>
                <a-radio-button value="top">顶</a-radio-button>
              </a-radio-group>
              <a-button size="small" @click="fitView">复位</a-button>
            </a-space>
          </template>

          <div class="viewer-stage">
            <RobotViewer
              ref="viewerRef"
              :ticks="robotTicks"
              :calibration="calibration"
              :show-grid="true"
              :show-axes="true"
            />
            <div v-if="robotPose" class="pose-hud">
              <span>X {{ robotPose.x_mm }}</span>
              <span>Y {{ robotPose.y_mm }}</span>
              <span>Z {{ robotPose.z_mm }}</span>
              <span>Pitch {{ robotPose.pitch_deg }}°</span>
              <span>Roll {{ robotPose.roll_deg }}°</span>
            </div>
            <div v-else class="pose-hud muted">
              未连接机械臂，连接串口后可实时对照 3D 姿态
            </div>
          </div>


        </a-card>
      </section>

      <!-- 右侧：J1~J5 零位偏移与方向微调 -->
      <aside class="control-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">关节零位与方向（J1~J5）</span>
              <span v-if="dirty" class="dirty-pill">有未保存修改</span>
            </div>
          </template>
          <template #extra>
            <a-space :size="6">
              <a-button
                size="small"
                :type="eepromAlignment?.needs_align ? 'primary' : 'default'"
                :loading="aligning"
                :disabled="!eepromAlignment?.available"
                @click="autoAlignFromEeprom"
              >
                按硬件限位自动对齐
              </a-button>
              <a-button size="small" type="text" :loading="loading" @click="loadCalibration(false)">
                重新读取
              </a-button>
            </a-space>
          </template>

          <div class="joint-list">
            <div v-for="row in JOINT_ROWS" :key="row.sid" class="joint-row">
              <div class="joint-head">
                <span class="joint-name">
                  <span class="joint-id">{{ row.sid }}</span>
                  {{ row.label }}
                </span>
                <span class="joint-live">
                  {{ robotTicks[String(row.sid)] ?? '—' }} tick · {{ currentDegText(row.sid) }}
                </span>
              </div>

              <div class="joint-controls">
                <a-switch
                  size="small"
                  :checked="calibration.joints[String(row.sid)].sign === -1"
                  checked-children="反向"
                  un-checked-children="正向"
                  @change="(v) => setSign(row.sid, v === true)"
                />
                <a-input-number
                  size="small"
                  :value="calibration.joints[String(row.sid)].offset_deg"
                  :min="-180"
                  :max="180"
                  :step="0.1"
                  class="deg-input"
                  @change="(v) => setOffset(row.sid, v)"
                />
                <span class="deg-unit">°</span>
                <a-button
                  v-if="row.sid <= 4"
                  size="small"
                  :disabled="robotTicks[String(row.sid)] == null"
                  @click="alignCurrentToDeg(row.sid, 0)"
                >
                  当前=0°
                </a-button>
                <a-button
                  v-else
                  size="small"
                  :disabled="robotTicks['5'] == null"
                  @click="alignCurrentToDeg(5, -90)"
                >
                  正面=-90°
                </a-button>
              </div>

              <a-slider
                :value="calibration.joints[String(row.sid)].offset_deg"
                :min="-180"
                :max="180"
                :step="0.5"
                class="joint-slider"
                @change="(v) => setOffset(row.sid, v)"
              />

              <div v-if="row.sid === 5" class="quick-row">
                <span class="quick-label">常见 90° 安装偏差：</span>
                <a-button size="small" @click="nudgeOffset(5, -90)">-90°</a-button>
                <a-button size="small" @click="nudgeOffset(5, 90)">+90°</a-button>
              </div>
            </div>
          </div>

          <div class="gripper-toggle-row">
            <a-button size="small" type="link" @click="showGripperView = !showGripperView">
              {{ showGripperView ? '收起 3D 夹爪显示映射' : '展开 3D 夹爪显示映射（仅影响 3D 预览）' }}
            </a-button>
          </div>

          <div v-if="showGripperView" class="gripper-view-box">
            <div class="gripper-line">
              <span>闭合端点</span>
              <a-input-number
                size="small"
                :value="calibration.gripper.closed_tick"
                :min="0"
                :max="4095"
                :precision="0"
                class="tick-input"
                @change="(v) => setGripperTick('closed_tick', v)"
              />
              <span class="deg-unit">tick</span>
              <a-button size="small" :disabled="robotTicks['6'] == null" @click="captureGripperTick('closed_tick')">
                取当前
              </a-button>
            </div>
            <div class="gripper-line">
              <span>张开端点</span>
              <a-input-number
                size="small"
                :value="calibration.gripper.open_tick"
                :min="0"
                :max="4095"
                :precision="0"
                class="tick-input"
                @change="(v) => setGripperTick('open_tick', v)"
              />
              <span class="deg-unit">tick</span>
              <a-button size="small" :disabled="robotTicks['6'] == null" @click="captureGripperTick('open_tick')">
                取当前
              </a-button>
            </div>
          </div>

          <div class="wizard-footer">
            <a-space :size="8">
              <a-button
                type="primary"
                :loading="saving"
                :disabled="configured && !dirty"
                @click="saveCalibration"
              >
                {{ configured && !dirty ? '已保存' : '保存并收起' }}
              </a-button>
              <a-button v-if="configured" @click="cancelEditMode">
                {{ dirty ? '放弃并收起' : '收起' }}
              </a-button>
            </a-space>
            <a-button @click="goNextEndEffector">
              下一步：夹爪标定
            </a-button>
          </div>
        </a-card>
      </aside>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, defineAsyncComponent, onActivated, onBeforeUnmount, onDeactivated, onMounted, ref, shallowRef } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Card as ACard,
  InputNumber as AInputNumber,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Slider as ASlider,
  Space as ASpace,
  Switch as ASwitch,
} from 'ant-design-vue'
import type RobotViewerType from './RobotViewer.vue'
import {
  TICK_CENTER,
  calibratedDegFromTick,
  defaultArmViewCalibration,
  normalizeArmViewCalibration,
} from '../utils/armCalibration'
import type { ArmViewCalibration } from '../utils/armCalibration'
import { useTeachMode } from '../composables/useTeachMode'
import { api, errorMessage } from '../api'
import type { CalibrationStateResponse, SocketMessage, TcpPose } from '../types'

const RobotViewer = defineAsyncComponent(() => import('./RobotViewer.vue'))

interface EepromAlignmentInfo {
  available: boolean
  reason?: string
  hw_limits?: Record<string, [number, number]>
  recommended_offsets: Record<string, number>
  deltas_deg?: Record<string, number>
  max_delta_deg: number
  needs_align: boolean
}

interface ArmViewApiResponse {
  ok?: boolean
  configured?: boolean
  joints_changed?: boolean
  calibration: (ArmViewCalibration & { updated_at?: string | null }) | null
  eeprom_alignment?: EepromAlignmentInfo | null
  applied_offsets?: Record<string, number>
}

type ViewMode = 'iso' | 'front' | 'side' | 'top'
type NumberInput = number | string | number[] | null | undefined

const JOINT_ROWS = [
  { sid: 1, label: '基座旋转' },
  { sid: 2, label: '大臂俯仰' },
  { sid: 3, label: '小臂屈伸' },
  { sid: 4, label: '手腕俯仰' },
  { sid: 5, label: '手腕翻转' },
] as const

const emit = defineEmits<{
  (e: 'status-change', payload: {
    connected: boolean
    configured: boolean
    updated_at?: string | null
  }): void
  (e: 'go-end-effector'): void
}>()

const { message, modal } = AntApp.useApp()
const { setTeachModeLocal } = useTeachMode()

const viewerRef = ref<InstanceType<typeof RobotViewerType> | null>(null)
const viewMode = ref<ViewMode>('iso')
const calibration = ref<ArmViewCalibration>(defaultArmViewCalibration())
const configured = ref(false)
const initialLoaded = ref(false)
const editing = ref(false)
const updatedAt = ref<string | null>(null)
const dirty = ref(false)
const loading = ref(false)
const saving = ref(false)
const aligning = ref(false)
const eepromAlignment = ref<EepromAlignmentInfo | null>(null)
const showGripperView = ref(false)

const isSummaryMode = computed(() => configured.value && !editing.value)

const robotConnected = ref(false)
const robotTeachMode = ref(false)
const robotTicks = shallowRef<Record<string, number>>({})
const robotPose = shallowRef<TcpPose | null>(null)

const JOINT_IDS = [1, 2, 3, 4, 5, 6] as const
let wsSocket: WebSocket | null = null
let wsReconnectTimer: number | null = null
let wsFlushRaf = 0
let pendingWsMsg: SocketMessage | null = null
let isPanelActive = true
let isUnmounted = false

function formatOffset(deg: number): string {
  const rounded = Math.round(deg * 10) / 10
  return `${rounded > 0 ? '+' : ''}${rounded.toFixed(1)}°`
}

function jointNeedsAlign(sid: number): boolean {
  if (!eepromAlignment.value?.available) return false
  const d = eepromAlignment.value.deltas_deg?.[String(sid)]
  return typeof d === 'number' && Math.abs(d) >= 3.0
}

function jointGaugeStyle(deg: number): Record<string, string> {
  const clamped = Math.max(-45, Math.min(45, Number(deg) || 0))
  const halfPct = (Math.abs(clamped) / 45) * 50
  return clamped >= 0
    ? { left: '50%', width: `${halfPct}%` }
    : { left: `${50 - halfPct}%`, width: `${halfPct}%` }
}

function toFiniteNumber(value: NumberInput): number | null {
  const raw = Array.isArray(value) ? value[0] : value
  const num = typeof raw === 'number' ? raw : Number(raw)
  return Number.isFinite(num) ? num : null
}

function clampDeg(v: number): number {
  return Math.round(Math.max(-180, Math.min(180, v)) * 10) / 10
}

function currentDegText(sid: number): string {
  const t = robotTicks.value[String(sid)]
  if (typeof t !== 'number') return '—'
  return `${calibratedDegFromTick(sid, t, calibration.value).toFixed(1)}°`
}

function emitStatus(): void {
  emit('status-change', {
    connected: robotConnected.value,
    configured: configured.value,
    updated_at: updatedAt.value,
  })
}

function sameTicks(a: Record<string, number>, b: Record<string, number>): boolean {
  const keys = Object.keys(b)
  if (keys.length !== Object.keys(a).length) return false
  for (const k of keys) {
    if (a[k] !== b[k]) return false
  }
  return true
}

function samePose(a: TcpPose | null, b: TcpPose | null): boolean {
  if (a === b) return true
  if (!a || !b) return false
  return (
    a.x_mm === b.x_mm
    && a.y_mm === b.y_mm
    && a.z_mm === b.z_mm
    && a.pitch_deg === b.pitch_deg
    && a.roll_deg === b.roll_deg
  )
}

function setSign(sid: number, reversed: boolean): void {
  calibration.value = {
    ...calibration.value,
    joints: {
      ...calibration.value.joints,
      [String(sid)]: {
        ...calibration.value.joints[String(sid)],
        sign: reversed ? -1 : 1,
      },
    },
  }
  dirty.value = true
}

function setOffset(sid: number, value: NumberInput): void {
  const num = toFiniteNumber(value)
  if (num === null) return
  calibration.value = {
    ...calibration.value,
    joints: {
      ...calibration.value.joints,
      [String(sid)]: {
        ...calibration.value.joints[String(sid)],
        offset_deg: clampDeg(num),
      },
    },
  }
  dirty.value = true
}

function nudgeOffset(sid: number, delta: number): void {
  const cur = calibration.value.joints[String(sid)]?.offset_deg ?? 0
  let next = cur + delta
  while (next > 180) next -= 360
  while (next < -180) next += 360
  setOffset(sid, next)
}

function alignCurrentToDeg(sid: number, targetDeg: number): void {
  const t = robotTicks.value[String(sid)]
  if (typeof t !== 'number') return
  const sign = calibration.value.joints[String(sid)]?.sign ?? 1
  const rawDeg = (sign * (t - TICK_CENTER) * 360) / 4096
  setOffset(sid, targetDeg - rawDeg)
}

function setGripperTick(field: 'closed_tick' | 'open_tick', value: NumberInput): void {
  const num = toFiniteNumber(value)
  if (num === null) return
  calibration.value = {
    ...calibration.value,
    gripper: {
      ...calibration.value.gripper,
      [field]: Math.round(Math.max(0, Math.min(4095, num))),
    },
  }
  dirty.value = true
}

function captureGripperTick(field: 'closed_tick' | 'open_tick'): void {
  const t = robotTicks.value['6']
  if (typeof t !== 'number') return
  setGripperTick(field, t)
}

function applyViewMode(): void {
  viewerRef.value?.setView(viewMode.value)
}

function fitView(): void {
  viewerRef.value?.fitView()
}

function commitWsFrame(msg: SocketMessage): void {
  if (msg.connected !== undefined && robotConnected.value !== msg.connected) {
    robotConnected.value = msg.connected
    emitStatus()
    if (!msg.connected) {
      if (Object.keys(robotTicks.value).length) robotTicks.value = {}
      if (robotPose.value !== null) robotPose.value = null
    }
  }
  if (msg.servos && robotConnected.value) {
    const next: Record<string, number> = {}
    for (const [sid, servo] of Object.entries(msg.servos)) {
      if (servo.position !== null && servo.position !== undefined) next[sid] = servo.position
    }
    if (JOINT_IDS.every((sid) => next[String(sid)] !== undefined) && !sameTicks(robotTicks.value, next)) {
      robotTicks.value = next
    }
  }
  const nextPose = robotConnected.value ? (msg.pose ?? null) : null
  if (!samePose(robotPose.value, nextPose)) {
    robotPose.value = nextPose
  }
}

function flushWsFrame(): void {
  wsFlushRaf = 0
  if (!isPanelActive || isSummaryMode.value || document.visibilityState === 'hidden' || !pendingWsMsg) return
  const msg = pendingWsMsg
  pendingWsMsg = null
  commitWsFrame(msg)
}

function closeSocket(): void {
  if (wsReconnectTimer !== null) {
    window.clearTimeout(wsReconnectTimer)
    wsReconnectTimer = null
  }
  if (wsFlushRaf !== 0) {
    cancelAnimationFrame(wsFlushRaf)
    wsFlushRaf = 0
  }
  pendingWsMsg = null
  if (wsSocket) {
    wsSocket.onclose = null
    wsSocket.onmessage = null
    wsSocket.close()
    wsSocket = null
  }
}

function openSocket(): void {
  closeSocket()
  if (isUnmounted || !isPanelActive || isSummaryMode.value) return
  const protocol = location.protocol === 'https:' ? 'wss' : 'ws'
  const ws = new WebSocket(`${protocol}://${location.host}/ws`)
  wsSocket = ws
  ws.onmessage = (event: MessageEvent) => {
    try {
      const msg = JSON.parse(event.data as string) as SocketMessage
      if (msg.type !== 'state') return
      pendingWsMsg = msg
      if (!isPanelActive || isSummaryMode.value || document.visibilityState === 'hidden') return
      if (wsFlushRaf === 0) {
        wsFlushRaf = requestAnimationFrame(flushWsFrame)
      }
    } catch {
      // 忽略异常帧
    }
  }
  ws.onclose = (ev: CloseEvent) => {
    if (wsSocket === ws) wsSocket = null
    if (isUnmounted || !isPanelActive || isSummaryMode.value || ev.code === 4401) return
    wsReconnectTimer = window.setTimeout(() => {
      wsReconnectTimer = null
      openSocket()
    }, 1500)
  }
}

function enterEditMode(): void {
  editing.value = true
  openSocket()
  void fetchInitialRobotState()
}

async function cancelEditMode(): Promise<void> {
  if (dirty.value) {
    await loadCalibration(true)
  }
  editing.value = false
  showGripperView.value = false
  closeSocket()
}

async function fetchInitialRobotState(): Promise<void> {
  try {
    const res = await api<CalibrationStateResponse>('/api/calibration/state')
    robotConnected.value = Boolean(res.robot?.connected)
    robotTeachMode.value = Boolean(res.robot?.teach_mode)
    if (res.robot?.ticks && !sameTicks(robotTicks.value, res.robot.ticks)) {
      robotTicks.value = res.robot.ticks
    }
    if (!samePose(robotPose.value, res.robot?.pose || null)) {
      robotPose.value = res.robot?.pose || null
    }
    setTeachModeLocal(robotTeachMode.value, robotConnected.value)
    emitStatus()
  } catch {
    // 静默忽略瞬时抖动
  }
}

async function loadCalibration(silent = false): Promise<void> {
  loading.value = true
  try {
    const res = await api<ArmViewApiResponse>('/api/settings/arm-view')
    configured.value = Boolean(res.configured ?? res.calibration)
    updatedAt.value = res.calibration?.updated_at ?? null
    calibration.value = normalizeArmViewCalibration(res.calibration)
    eepromAlignment.value = res.eeprom_alignment ?? null
    dirty.value = false
    if (!configured.value) {
      editing.value = true
      openSocket()
    } else if (!editing.value) {
      closeSocket()
    }
    emitStatus()
    if (!silent) message.success('已读取姿态校准')
  } catch (err) {
    if (!silent) message.error(`读取姿态校准失败: ${errorMessage(err)}`)
  } finally {
    loading.value = false
    initialLoaded.value = true
  }
}

async function saveCalibration(): Promise<boolean> {
  if (calibration.value.gripper.closed_tick === calibration.value.gripper.open_tick) {
    message.error('夹爪闭合与张开刻度不能相同')
    return false
  }
  saving.value = true
  try {
    const res = await api<ArmViewApiResponse>('/api/settings/arm-view', 'POST', calibration.value)
    configured.value = true
    updatedAt.value = res.calibration?.updated_at ?? null
    calibration.value = normalizeArmViewCalibration(res.calibration)
    if (res.eeprom_alignment !== undefined) {
      eepromAlignment.value = res.eeprom_alignment ?? null
    }
    dirty.value = false
    // 保存后自动收起 3D 视口并断开实时推流，释放资源
    editing.value = false
    showGripperView.value = false
    closeSocket()
    emitStatus()
    if (res.joints_changed === false) {
      message.success('已保存并收起（关节零位未变化，现有末端与手眼标定继续有效）')
    } else {
      message.success('姿态校准已保存并收起（关节零位已更新，请继续确认末端与手眼标定）')
    }
    return true
  } catch (err) {
    message.error(`保存姿态校准失败: ${errorMessage(err)}`)
    return false
  } finally {
    saving.value = false
  }
}

function goNextEndEffector(): void {
  if (dirty.value) {
    modal.confirm({
      title: '当前姿态校准尚未保存',
      content: '是否先保存当前关节零位偏移，再进入第 2 步「夹爪标定」？',
      okText: '保存并继续',
      cancelText: '暂不保存',
      onOk: async () => {
        const ok = await saveCalibration()
        if (ok) emit('go-end-effector')
      },
      onCancel: () => {
        emit('go-end-effector')
      },
    })
    return
  }
  emit('go-end-effector')
}

async function autoAlignFromEeprom(): Promise<void> {
  aligning.value = true
  try {
    const res = await api<ArmViewApiResponse>('/api/settings/arm-view/auto-align-eeprom', 'POST')
    configured.value = true
    updatedAt.value = res.calibration?.updated_at ?? null
    calibration.value = normalizeArmViewCalibration(res.calibration)
    eepromAlignment.value = res.eeprom_alignment ?? null
    dirty.value = false
    editing.value = false
    showGripperView.value = false
    closeSocket()
    emitStatus()
    const j = calibration.value.joints
    message.success(
      `已按硬件限位自动对齐：J2 ${formatOffset(j['2'].offset_deg)}、J3 ${formatOffset(j['3'].offset_deg)}、J4 ${formatOffset(j['4'].offset_deg)}，请重跑手眼标定与自动触板消零`,
    )
  } catch (err) {
    message.error(`自动对齐失败: ${errorMessage(err)}`)
  } finally {
    aligning.value = false
  }
}

async function resetAll(): Promise<void> {
  calibration.value = defaultArmViewCalibration()
  dirty.value = true
  await saveCalibration()
}

async function exportPosture(): Promise<void> {
  const payload = {
    schema: 'so101.posture_calibration.v1',
    exported_at: new Date().toISOString(),
    calibration: {
      ...calibration.value,
      updated_at: updatedAt.value,
    },
  }
  const blob = new Blob([JSON.stringify(payload, null, 2)], { type: 'application/json;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const link = document.createElement('a')
  const d = new Date()
  const pad = (n: number) => String(n).padStart(2, '0')
  const stamp = `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`
  link.href = url
  link.download = `so101-posture-calibration-${stamp}.json`
  document.body.appendChild(link)
  link.click()
  document.body.removeChild(link)
  URL.revokeObjectURL(url)
  message.success('已导出姿态校准配置')
}

function triggerImport(inputEl: HTMLInputElement | null): void {
  modal.confirm({
    title: '导入姿态校准配置',
    content: '请选择从本系统导出的姿态校准 .json 文件，导入后将覆盖当前关节零位偏移并立即生效。',
    okText: '选择 JSON 文件',
    cancelText: '取消',
    onOk: () => inputEl?.click(),
  })
}

async function handleImportFileChange(ev: Event): Promise<void> {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return
  try {
    const parsed = JSON.parse(await file.text()) as { schema?: string; calibration?: unknown }
    if (parsed.schema && !parsed.schema.startsWith('so101.posture')) {
      message.error('所选文件不是姿态校准配置文件')
      return
    }
    const src = parsed.calibration && typeof parsed.calibration === 'object' ? parsed.calibration : parsed
    calibration.value = normalizeArmViewCalibration(src)
    await saveCalibration()
  } catch {
    message.error('所选文件不是合法的姿态校准 JSON')
  }
}

defineExpose({
  resetAll,
  exportPosture,
  triggerImport,
  handleImportFileChange,
})

function onVisibilityChange(): void {
  if (document.visibilityState === 'visible' && isPanelActive && !isSummaryMode.value && pendingWsMsg && wsFlushRaf === 0) {
    wsFlushRaf = requestAnimationFrame(flushWsFrame)
  }
}

onMounted(async () => {
  isUnmounted = false
  isPanelActive = true
  document.addEventListener('visibilitychange', onVisibilityChange)
  await Promise.all([loadCalibration(true), fetchInitialRobotState()])
  if (!isSummaryMode.value) {
    openSocket()
  }
})

onActivated(() => {
  isPanelActive = true
  if (!isSummaryMode.value) {
    if (!wsSocket) openSocket()
    if (pendingWsMsg && wsFlushRaf === 0) {
      wsFlushRaf = requestAnimationFrame(flushWsFrame)
    }
  }
})

onDeactivated(() => {
  isPanelActive = false
  closeSocket()
})

onBeforeUnmount(() => {
  isUnmounted = true
  isPanelActive = false
  document.removeEventListener('visibilitychange', onVisibilityChange)
  closeSocket()
})
</script>

<style scoped>
.posture-page {
  width: 100%;
  max-width: 1120px;
}

.posture-summary-wrap {
  width: 100%;
}

.summary-card {
  border-radius: 14px;
  border: 1px solid rgba(15, 23, 42, 0.08);
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.03);
}

.summary-badge {
  display: inline-flex;
  align-items: center;
  padding: 2px 8px;
  border-radius: 999px;
  font-size: 11.5px;
  font-weight: 600;
  color: #15803d;
  background: rgba(22, 163, 74, 0.1);
}

.summary-joint-grid {
  display: grid;
  grid-template-columns: repeat(5, minmax(0, 1fr));
  gap: 10px;
  margin-bottom: 12px;
}

.summary-joint-item {
  padding: 12px 14px;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.07);
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.summary-joint-top {
  display: flex;
  align-items: center;
  gap: 5px;
  font-size: 12px;
  color: #334155;
  flex-wrap: wrap;
}

.summary-joint-label {
  font-weight: 600;
  color: #0f172a;
}

.dir-chip {
  margin-left: auto;
  font-size: 10.5px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: 999px;
  color: #475569;
  background: rgba(15, 23, 42, 0.06);
}

.dir-chip.reversed {
  color: #b45309;
  background: rgba(245, 158, 11, 0.14);
}

.summary-joint-val {
  font-size: 18px;
  font-weight: 700;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.01em;
}

.summary-meta-line {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  font-size: 12px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.summary-refresh-btn {
  padding: 0 4px;
  height: auto;
}

.posture-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 410px;
  gap: 28px;
  align-items: start;
}

.head-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
}

.live-meta {
  font-size: 11.5px;
  color: #94a3b8;
  font-weight: 400;
}

.dirty-pill {
  padding: 1px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  color: #b45309;
  background: rgba(245, 158, 11, 0.14);
}

.panel-card {
  background: #ffffff;
}

.viewer-stage {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  border-radius: 10px;
  overflow: hidden;
  border: 1px solid rgba(15, 23, 42, 0.08);
  background: #d8dde4;
}

.pose-hud {
  position: absolute;
  left: 10px;
  bottom: 10px;
  display: inline-flex;
  align-items: center;
  gap: 10px;
  padding: 4px 10px;
  border-radius: 7px;
  background: rgba(15, 23, 42, 0.78);
  color: #f8fafc;
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
  backdrop-filter: blur(6px);
  pointer-events: none;
}

.pose-hud.muted {
  color: #cbd5e1;
}

.guide-note {
  margin-top: 12px;
  padding: 10px 12px;
  border-radius: 8px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.06);
  font-size: 12px;
  line-height: 1.65;
  color: #475569;
}

.posture-caution {
  margin-bottom: 12px;
  padding: 8px 12px;
  border-radius: 8px;
  background: #fffbeb;
  border: 1px solid #fde68a;
  font-size: 12px;
  line-height: 1.6;
  color: #92400e;
}

.guide-note.posture-caution {
  margin-top: 12px;
  margin-bottom: 0;
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.joint-row {
  padding: 10px 12px;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.07);
}

.joint-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 8px;
}

.joint-name {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
}

.joint-id {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 18px;
  height: 18px;
  border-radius: 5px;
  font-size: 11px;
  font-weight: 700;
  color: #0f172a;
  background: #e2e8f0;
}

.joint-live {
  font-size: 11.5px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.joint-controls {
  display: flex;
  align-items: center;
  gap: 7px;
  flex-wrap: wrap;
}

.deg-input {
  width: 82px;
}

.tick-input {
  width: 86px;
}

.deg-unit {
  font-size: 12px;
  color: #64748b;
}

.joint-slider {
  margin: 6px 4px 2px;
}

.quick-row {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-top: 4px;
}

.quick-label {
  font-size: 11.5px;
  color: #64748b;
}

.gripper-toggle-row {
  margin-top: 6px;
  text-align: right;
}

.gripper-view-box {
  margin-top: 4px;
  padding: 10px 12px;
  border-radius: 9px;
  background: #f8fafc;
  border: 1px dashed rgba(15, 23, 42, 0.12);
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.gripper-line {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: #475569;
}

.wizard-footer {
  margin-top: 14px;
  padding-top: 12px;
  border-top: 1px solid rgba(15, 23, 42, 0.07);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

@media (max-width: 980px) {
  .posture-layout {
    grid-template-columns: 1fr;
    gap: 16px;
  }
  .summary-joint-grid {
    grid-template-columns: repeat(3, minmax(0, 1fr));
  }
}

@media (max-width: 640px) {
  .summary-joint-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 8px;
  }
  .summary-card :deep(.ant-card-head-wrapper) {
    flex-wrap: wrap;
    gap: 8px;
    padding: 8px 0;
  }
  .summary-card :deep(.ant-card-extra) {
    margin-left: 0;
  }
  .wizard-footer {
    flex-wrap: wrap;
  }
}

.eeprom-status-strip {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-bottom: 12px;
  padding: 8px 12px;
  border-radius: 10px;
  font-size: 12.5px;
  font-weight: 500;
  border: 1px solid rgba(15, 23, 42, 0.07);
  background: #f8fafc;
  color: #475569;
}

.eeprom-status-strip.ok {
  background: #f0fdf4;
  border-color: #bbf7d0;
  color: #15803d;
}

.eeprom-status-strip.warn {
  background: #fffbeb;
  border-color: #fde68a;
  color: #b45309;
}

.eeprom-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: currentColor;
  flex-shrink: 0;
}

.eeprom-status-text {
  flex: 1;
  font-variant-numeric: tabular-nums;
}

.summary-joint-item.has-delta {
  border-color: #fcd34d;
  background: #fffdf5;
}

.summary-joint-val-row {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 6px;
}

.joint-rec-pill {
  font-size: 11px;
  font-weight: 600;
  color: #b45309;
  background: #fef3c7;
  padding: 1px 6px;
  border-radius: 999px;
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
}

.joint-gauge-track {
  position: relative;
  height: 4px;
  margin-top: 8px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.08);
  overflow: hidden;
}

.joint-gauge-mid {
  position: absolute;
  left: 50%;
  top: 0;
  bottom: 0;
  width: 1px;
  background: rgba(15, 23, 42, 0.25);
}

.joint-gauge-fill {
  position: absolute;
  top: 0;
  bottom: 0;
  border-radius: 999px;
  background: #0f172a;
  transition: left 0.2s ease, width 0.2s ease;
}

.summary-joint-item.has-delta .joint-gauge-fill {
  background: #d97706;
}

</style>
