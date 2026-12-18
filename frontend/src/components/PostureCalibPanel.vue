<template>
  <div class="posture-page">
    <!-- 摘要态：聚焦「按硬件限位自动对齐」+ 5 关节精简遥测 -->
    <div v-if="initialLoaded && isSummaryMode" class="posture-summary-wrap">
      <div class="posture-topbar">
        <div class="head-row">
          <span class="page-title">姿态校准</span>
          <span class="status-pill" :class="alignStatusClass">
            <span class="status-dot" />
            {{ alignStatusText }}
          </span>
          <span v-if="updatedAt" class="live-meta">{{ updatedAt }}</span>
        </div>
        <div class="top-actions">
          <button type="button" class="ghost-btn" :disabled="loading" @click="loadCalibration(false)">
            刷新
          </button>
          <a-button size="small" @click="enterEditMode">
            3D 对照 / 高级
          </a-button>
          <a-button size="small" @click="goNextEndEffector">
            下一步：夹爪标定
          </a-button>
        </div>
      </div>

      <div class="hero-action-box">
        <a-button
          type="primary"
          block
          class="hero-align-btn"
          :loading="aligning"
          :disabled="!eepromAlignment?.available"
          @click="autoAlignFromEeprom"
        >
          <template #icon><ThunderboltOutlined /></template>
          {{ eepromAlignment?.needs_align ? '一键按硬件限位自动对齐' : '按硬件限位自动对齐' }}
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
            <span v-if="calibration.joints[String(row.sid)].sign === -1" class="dir-chip reversed">
              反向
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
    </div>

    <!-- 3D 实时对照态：左 3D 视口 + 右侧聚焦「按硬件限位自动对齐」与可折叠高级微调 -->
    <div v-else-if="initialLoaded" class="posture-layout">
      <!-- 左侧：实时 3D 机械臂对照视口 -->
      <section class="viewer-col">
        <div class="section-head">
          <div class="head-row">
            <span class="card-title">实时 3D 姿态对照</span>
            <span v-if="updatedAt" class="live-meta">{{ updatedAt }}</span>
          </div>
          <a-space :size="6">
            <a-radio-group v-model:value="viewMode" size="small" @change="applyViewMode">
              <a-radio-button value="iso">等轴</a-radio-button>
              <a-radio-button value="front">正</a-radio-button>
              <a-radio-button value="side">侧</a-radio-button>
              <a-radio-button value="top">顶</a-radio-button>
            </a-radio-group>
            <a-button size="small" @click="fitView">复位</a-button>
          </a-space>
        </div>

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
            未连接机械臂
          </div>
        </div>
      </section>

      <!-- 右侧：主操作「按硬件限位自动对齐」+ 精简遥测 + 可折叠高级微调 -->
      <aside class="control-col">
        <!-- 核心区块 1：硬件限位自动对齐 -->
        <section class="side-block">
          <div class="section-head">
            <div class="head-row">
              <span class="card-title">硬件限位对齐</span>
              <span class="status-pill" :class="alignStatusClass">
                <span class="status-dot" />
                {{ alignStatusText }}
              </span>
            </div>
            <button type="button" class="ghost-btn" :disabled="loading" @click="loadCalibration(false)">
              刷新
            </button>
          </div>

          <a-button
            type="primary"
            block
            class="hero-align-btn"
            :loading="aligning"
            :disabled="!eepromAlignment?.available"
            @click="autoAlignFromEeprom"
          >
            <template #icon><ThunderboltOutlined /></template>
            {{ eepromAlignment?.needs_align ? '一键按硬件限位自动对齐' : '按硬件限位自动对齐' }}
          </a-button>

          <!-- 5 关节精简遥测条 -->
          <div class="telemetry-list">
            <div
              v-for="row in JOINT_ROWS"
              :key="row.sid"
              class="telemetry-row"
              :class="{ 'has-delta': jointNeedsAlign(row.sid) }"
            >
              <div class="telemetry-left">
                <span class="joint-id">{{ row.sid }}</span>
                <span class="telemetry-label">{{ row.label }}</span>
                <span v-if="calibration.joints[String(row.sid)].sign === -1" class="dir-chip reversed">
                  反向
                </span>
              </div>
              <div class="telemetry-gauge" aria-hidden="true">
                <span class="joint-gauge-mid" />
                <span class="joint-gauge-fill" :style="jointGaugeStyle(calibration.joints[String(row.sid)].offset_deg)" />
              </div>
              <div class="telemetry-right">
                <span class="telemetry-offset">
                  {{ formatOffset(calibration.joints[String(row.sid)].offset_deg) }}
                </span>
                <span v-if="jointNeedsAlign(row.sid)" class="joint-rec-pill">
                  → {{ formatOffset(eepromAlignment?.recommended_offsets?.[String(row.sid)] ?? 0) }}
                </span>
                <span v-else class="telemetry-live">{{ currentDegText(row.sid) }}</span>
              </div>
            </div>
          </div>
        </section>

        <!-- 弱化区块 2：高级手动微调（默认折叠） -->
        <section class="side-block">
          <button
            type="button"
            class="advanced-toggle"
            :aria-expanded="showManualTune"
            @click="showManualTune = !showManualTune"
          >
            <span class="advanced-toggle-left">
              <span>高级：方向与手动微调</span>
              <span v-if="dirty" class="dirty-pill">未保存</span>
            </span>
            <span class="advanced-chevron" :class="{ open: showManualTune }">▾</span>
          </button>

          <div v-if="showManualTune" class="manual-list">
            <div v-for="row in JOINT_ROWS" :key="row.sid" class="manual-row">
              <div class="manual-top">
                <span class="manual-name">
                  <span class="joint-id">{{ row.sid }}</span>
                  {{ row.label }}
                </span>
                <div class="manual-inputs">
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
                </div>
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
                <span class="quick-label">90° 装偏修正</span>
                <a-button size="small" @click="nudgeOffset(5, -90)">-90°</a-button>
                <a-button size="small" @click="nudgeOffset(5, 90)">+90°</a-button>
              </div>
            </div>
          </div>
        </section>

        <!-- 底部流转 -->
        <div class="wizard-footer">
          <div class="footer-left">
            <template v-if="dirty">
              <a-button type="primary" size="small" :loading="saving" @click="saveCalibration">
                保存修改
              </a-button>
              <a-button size="small" @click="discardChanges">
                放弃
              </a-button>
            </template>
            <button v-else-if="configured" type="button" class="ghost-btn" @click="cancelEditMode">
              收起 3D 视图
            </button>
          </div>
          <a-button size="small" @click="goNextEndEffector">
            下一步：夹爪标定
          </a-button>
        </div>
      </aside>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, defineAsyncComponent, onActivated, onBeforeUnmount, onDeactivated, onMounted, ref, shallowRef } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  InputNumber as AInputNumber,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Slider as ASlider,
  Space as ASpace,
  Switch as ASwitch,
} from 'ant-design-vue'
import { ThunderboltOutlined } from '@ant-design/icons-vue'
import type RobotViewerType from './RobotViewer.vue'
import {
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
const showManualTune = ref(false)

const isSummaryMode = computed(() => configured.value && !editing.value)

const alignStatusClass = computed(() => {
  if (!eepromAlignment.value?.available) return 'idle'
  return eepromAlignment.value.needs_align ? 'warn' : 'ok'
})

const alignStatusText = computed(() => {
  if (!eepromAlignment.value?.available) return '未连机'
  if (eepromAlignment.value.needs_align) return `待对齐 · 偏 ${eepromAlignment.value.max_delta_deg}°`
  return '已对齐'
})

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
  showManualTune.value = false
  openSocket()
  void fetchInitialRobotState()
}

async function discardChanges(): Promise<void> {
  await loadCalibration(true)
}

async function cancelEditMode(): Promise<void> {
  if (dirty.value) {
    await loadCalibration(true)
  }
  editing.value = false
  showManualTune.value = false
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
    if (!silent) message.success('已刷新硬件限位与姿态状态')
  } catch (err) {
    if (!silent) message.error(`读取姿态校准失败: ${errorMessage(err)}`)
  } finally {
    loading.value = false
    initialLoaded.value = true
  }
}

async function saveCalibration(): Promise<boolean> {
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
    showManualTune.value = false
    emitStatus()
    message.success('姿态参数已保存')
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
      title: '当前姿态修改尚未保存',
      content: '是否先保存当前修改，再进入第 2 步「夹爪标定」？',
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
    showManualTune.value = false
    emitStatus()
    const j = calibration.value.joints
    message.success(
      `已对齐硬件限位：J2 ${formatOffset(j['2'].offset_deg)} · J3 ${formatOffset(j['3'].offset_deg)} · J4 ${formatOffset(j['4'].offset_deg)}`,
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
  display: flex;
  flex-direction: column;
  gap: 18px;
}

.posture-topbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
  padding-bottom: 14px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.page-title {
  font-size: 16px;
  font-weight: 600;
  color: var(--text, #0f172a);
  letter-spacing: -0.01em;
}

.top-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.head-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 14px;
  font-weight: 600;
  color: var(--text, #0f172a);
  letter-spacing: -0.01em;
}

.live-meta {
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 9px;
  border-radius: 999px;
  font-size: 11.5px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
}

.status-pill.ok {
  background: #ecfdf5;
  color: #15803d;
  border: 1px solid #bbf7d0;
}

.status-pill.warn {
  background: #fffbeb;
  color: #b45309;
  border: 1px solid #fde68a;
}

.status-pill.idle {
  background: #f1f5f9;
  color: #64748b;
  border: 1px solid #e2e8f0;
}

.status-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}

.ghost-btn {
  border: none;
  background: transparent;
  color: #64748b;
  font-size: 12px;
  cursor: pointer;
  padding: 3px 6px;
  border-radius: 6px;
  transition: color 0.15s ease, background 0.15s ease;
}

.ghost-btn:hover:not(:disabled) {
  color: #0f172a;
  background: rgba(15, 23, 42, 0.05);
}

.ghost-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.hero-action-box {
  max-width: 440px;
}

.hero-align-btn {
  height: 40px;
  font-size: 13.5px;
  font-weight: 600;
  border-radius: 9px;
}

.summary-joint-grid {
  display: grid;
  grid-template-columns: repeat(5, minmax(0, 1fr));
  gap: 10px;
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

.summary-joint-item.has-delta {
  border-color: #fcd34d;
  background: #fffdf5;
}

.summary-joint-top {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  color: #334155;
}

.summary-joint-label {
  font-weight: 600;
  color: #0f172a;
}

.summary-joint-val-row {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 6px;
}

.summary-joint-val {
  font-size: 18px;
  font-weight: 700;
  color: #0f172a;
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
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
  color: #334155;
  background: #e2e8f0;
  flex-shrink: 0;
}

.dir-chip {
  font-size: 10.5px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: 999px;
}

.dir-chip.reversed {
  color: #b45309;
  background: rgba(245, 158, 11, 0.14);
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
  white-space: nowrap;
}

.joint-gauge-track,
.telemetry-gauge {
  position: relative;
  height: 4px;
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

.has-delta .joint-gauge-fill {
  background: #d97706;
}

/* 3D 对照双栏布局 */
.posture-layout {
  display: grid;
  grid-template-columns: minmax(0, 1.24fr) minmax(320px, 0.96fr);
  gap: 28px;
  align-items: start;
}

.viewer-col {
  display: flex;
  flex-direction: column;
  gap: 11px;
}

.section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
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
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  backdrop-filter: blur(6px);
  pointer-events: none;
}

.pose-hud.muted {
  color: #cbd5e1;
  font-family: inherit;
}

.control-col {
  display: flex;
  flex-direction: column;
}

.side-block {
  display: flex;
  flex-direction: column;
  gap: 12px;
  padding: 16px 0;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.side-block:first-child {
  padding-top: 0;
}

.telemetry-list {
  display: flex;
  flex-direction: column;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.06);
  overflow: hidden;
}

.telemetry-row {
  display: grid;
  grid-template-columns: 108px minmax(52px, 1fr) auto;
  align-items: center;
  gap: 10px;
  padding: 8px 11px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.05);
}

.telemetry-row:last-child {
  border-bottom: none;
}

.telemetry-row.has-delta {
  background: #fffdf5;
}

.telemetry-left {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}

.telemetry-label {
  font-size: 12.5px;
  font-weight: 500;
  color: #0f172a;
  white-space: nowrap;
}

.telemetry-right {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 7px;
  min-width: 96px;
}

.telemetry-offset {
  font-size: 12.5px;
  font-weight: 600;
  color: #0f172a;
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
}

.telemetry-live {
  font-size: 11px;
  color: #94a3b8;
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  min-width: 44px;
  text-align: right;
}

.advanced-toggle {
  display: flex;
  align-items: center;
  justify-content: space-between;
  width: 100%;
  border: none;
  background: transparent;
  padding: 2px 0;
  font-size: 12.5px;
  font-weight: 500;
  color: #64748b;
  cursor: pointer;
  transition: color 0.15s ease;
}

.advanced-toggle:hover {
  color: #0f172a;
}

.advanced-toggle-left {
  display: inline-flex;
  align-items: center;
  gap: 8px;
}

.advanced-chevron {
  font-size: 12px;
  transition: transform 0.18s ease;
}

.advanced-chevron.open {
  transform: rotate(180deg);
}

.dirty-pill {
  padding: 1px 7px;
  border-radius: 999px;
  font-size: 10.5px;
  font-weight: 600;
  color: #b45309;
  background: rgba(245, 158, 11, 0.14);
}

.manual-list {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.manual-row {
  padding: 9px 11px;
  border-radius: 9px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.06);
}

.manual-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.manual-name {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 12.5px;
  font-weight: 600;
  color: #0f172a;
}

.manual-inputs {
  display: inline-flex;
  align-items: center;
  gap: 6px;
}

.deg-input {
  width: 78px;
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
  font-size: 11px;
  color: #64748b;
}

.wizard-footer {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding-top: 14px;
}

.footer-left {
  display: flex;
  align-items: center;
  gap: 8px;
}

@media (max-width: 980px) {
  .posture-layout {
    grid-template-columns: 1fr;
    gap: 20px;
  }

  .summary-joint-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}

@media (max-width: 600px) {
  .summary-joint-grid {
    grid-template-columns: 1fr;
  }
}
</style>
