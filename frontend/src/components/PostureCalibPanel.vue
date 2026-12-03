<template>
  <div class="posture-page">
    <div class="posture-layout">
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
              :ticks="robot.ticks"
              :calibration="calibration"
              :show-grid="true"
              :show-axes="true"
            />
            <div v-if="robot.pose" class="pose-hud">
              <span>X {{ robot.pose.x_mm }}</span>
              <span>Y {{ robot.pose.y_mm }}</span>
              <span>Z {{ robot.pose.z_mm }}</span>
              <span>Pitch {{ robot.pose.pitch_deg }}°</span>
              <span>Roll {{ robot.pose.roll_deg }}°</span>
            </div>
            <div v-else class="pose-hud muted">
              未连接机械臂，连接串口后可实时对照 3D 姿态
            </div>
          </div>

          <div class="guide-note">
            <strong>校准方法：</strong>开启顶部「示教模式」，把真机摆成标准基准姿态（底座正对前方、大臂竖直、小臂水平、腕部竖直向下且两爪左右平齐），微调右侧 J1~J5 零位偏移使 3D 模型与真机肉眼完全重合。<strong>修改姿态校准后，请重新做末端标定与手眼标定。</strong>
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
            <a-button size="small" type="text" :loading="loading" @click="loadCalibration(false)">
              重新读取
            </a-button>
          </template>

          <div class="joint-list">
            <div v-for="row in JOINT_ROWS" :key="row.sid" class="joint-row">
              <div class="joint-head">
                <span class="joint-name">
                  <span class="joint-id">{{ row.sid }}</span>
                  {{ row.label }}
                </span>
                <span class="joint-live">
                  {{ robot.ticks[String(row.sid)] ?? '—' }} tick · {{ currentDegText(row.sid) }}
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
                  :disabled="robot.ticks[String(row.sid)] == null"
                  @click="alignCurrentToDeg(row.sid, 0)"
                >
                  当前=0°
                </a-button>
                <a-button
                  v-else
                  size="small"
                  :disabled="robot.ticks['5'] == null"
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
              <a-button size="small" :disabled="robot.ticks['6'] == null" @click="captureGripperTick('closed_tick')">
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
              <a-button size="small" :disabled="robot.ticks['6'] == null" @click="captureGripperTick('open_tick')">
                取当前
              </a-button>
            </div>
          </div>

          <div class="wizard-footer">
            <a-button type="primary" :loading="saving" @click="saveCalibration">
              保存姿态校准
            </a-button>
            <a-button @click="goNextEndEffector">
              下一步：末端标定
            </a-button>
          </div>
        </a-card>
      </aside>
    </div>
  </div>
</template>

<script setup lang="ts">
import { onBeforeUnmount, onMounted, reactive, ref } from 'vue'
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
import RobotViewer from './RobotViewer.vue'
import {
  TICK_CENTER,
  calibratedDegFromTick,
  defaultArmViewCalibration,
  normalizeArmViewCalibration,
} from '../armCalibration'
import type { ArmViewCalibration } from '../armCalibration'
import { useTeachMode } from '../composables/useTeachMode'
import { api, errorMessage } from '../api'
import type { CalibrationStateResponse, TcpPose } from '../types'

interface ArmViewApiResponse {
  ok?: boolean
  configured?: boolean
  calibration: (ArmViewCalibration & { updated_at?: string | null }) | null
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

const viewerRef = ref<InstanceType<typeof RobotViewer> | null>(null)
const viewMode = ref<ViewMode>('iso')
const calibration = ref<ArmViewCalibration>(defaultArmViewCalibration())
const configured = ref(false)
const updatedAt = ref<string | null>(null)
const dirty = ref(false)
const loading = ref(false)
const saving = ref(false)
const showGripperView = ref(false)

const robot = reactive<{
  connected: boolean
  teach_mode: boolean
  ticks: Record<string, number>
  pose: TcpPose | null
}>({
  connected: false,
  teach_mode: false,
  ticks: {},
  pose: null,
})

let pollTimer: number | null = null

function toFiniteNumber(value: NumberInput): number | null {
  const raw = Array.isArray(value) ? value[0] : value
  const num = typeof raw === 'number' ? raw : Number(raw)
  return Number.isFinite(num) ? num : null
}

function clampDeg(v: number): number {
  return Math.round(Math.max(-180, Math.min(180, v)) * 10) / 10
}

function currentDegText(sid: number): string {
  const t = robot.ticks[String(sid)]
  if (typeof t !== 'number') return '—'
  return `${calibratedDegFromTick(sid, t, calibration.value).toFixed(1)}°`
}

function emitStatus(): void {
  emit('status-change', {
    connected: robot.connected,
    configured: configured.value,
    updated_at: updatedAt.value,
  })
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
  const t = robot.ticks[String(sid)]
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
  const t = robot.ticks['6']
  if (typeof t !== 'number') return
  setGripperTick(field, t)
}

function applyViewMode(): void {
  viewerRef.value?.setView(viewMode.value)
}

function fitView(): void {
  viewerRef.value?.fitView()
}

async function pollRobotState(): Promise<void> {
  try {
    const res = await api<CalibrationStateResponse>('/api/calibration/state')
    robot.connected = Boolean(res.robot?.connected)
    robot.teach_mode = Boolean(res.robot?.teach_mode)
    robot.ticks = res.robot?.ticks || {}
    robot.pose = res.robot?.pose || null
    setTeachModeLocal(robot.teach_mode, robot.connected)
    emitStatus()
  } catch {
    // 轮询静默忽略瞬时抖动
  }
}

async function loadCalibration(silent = false): Promise<void> {
  loading.value = true
  try {
    const res = await api<ArmViewApiResponse>('/api/settings/arm-view')
    configured.value = Boolean(res.configured ?? res.calibration)
    updatedAt.value = res.calibration?.updated_at ?? null
    calibration.value = normalizeArmViewCalibration(res.calibration)
    dirty.value = false
    emitStatus()
    if (!silent) message.success('已读取姿态校准')
  } catch (err) {
    if (!silent) message.error(`读取姿态校准失败: ${errorMessage(err)}`)
  } finally {
    loading.value = false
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
    dirty.value = false
    emitStatus()
    message.success('姿态校准已保存并立即生效（请继续确认末端标定与手眼标定）')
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
      content: '是否先保存当前关节零位偏移，再进入第 2 步「末端标定」？',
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

onMounted(async () => {
  await Promise.all([loadCalibration(true), pollRobotState()])
  pollTimer = window.setInterval(() => {
    void pollRobotState()
  }, 450)
})

onBeforeUnmount(() => {
  if (pollTimer !== null) window.clearInterval(pollTimer)
})
</script>

<style scoped>
.posture-page {
  max-width: 1120px;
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
  font-variant-numeric: tabular-nums;
}

.dirty-pill {
  font-size: 11px;
  font-weight: 500;
  padding: 1px 8px;
  border-radius: 999px;
  background: #fffbeb;
  color: #d97706;
}

.viewer-stage {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  border-radius: 12px;
  overflow: hidden;
  background: #e2e8f0;
}

.pose-hud {
  position: absolute;
  left: 12px;
  bottom: 12px;
  display: inline-flex;
  align-items: center;
  gap: 10px;
  padding: 5px 11px;
  border-radius: 8px;
  background: rgba(15, 23, 42, 0.72);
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
  padding: 10px 13px;
  border-radius: 10px;
  background: #f8f9fb;
  color: #475569;
  font-size: 12.5px;
  line-height: 1.6;
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.joint-row {
  padding: 10px 12px;
  border-radius: 10px;
  background: #f8f9fb;
}

.joint-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 6px;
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
  width: 18px;
  height: 18px;
  border-radius: 5px;
  background: #e2e8f0;
  color: #334155;
  font-size: 11px;
  font-weight: 700;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.joint-live {
  font-size: 11.5px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.joint-controls {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.deg-input {
  width: 84px;
}

.deg-unit {
  font-size: 12px;
  color: #64748b;
}

.joint-slider {
  margin: 6px 2px 2px;
}

.quick-row {
  margin-top: 4px;
  display: flex;
  align-items: center;
  gap: 6px;
}

.quick-label {
  font-size: 11.5px;
  color: #64748b;
}

.gripper-toggle-row {
  margin-top: 8px;
  display: flex;
  justify-content: flex-end;
}

.gripper-view-box {
  margin-top: 4px;
  padding: 10px 12px;
  border-radius: 10px;
  background: #f8f9fb;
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

.tick-input {
  width: 92px;
}

.wizard-footer {
  margin-top: 16px;
  padding-top: 14px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

@media (max-width: 1080px) {
  .posture-layout {
    grid-template-columns: 1fr;
  }
}
</style>
