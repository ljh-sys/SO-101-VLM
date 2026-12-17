<template>
  <div class="grip-root">
    <!-- 主卡片：单屏极简夹爪行程标定（已完成锁定时展示精简状态卡） -->
    <section v-if="initialLoaded" class="grip-card">
      <div class="grip-head">
        <div class="grip-head-left">
          <span class="grip-title">{{ isEeLocked ? '夹爪标定已完成' : '夹爪行程标定' }}</span>
          <span v-if="isEeLocked" class="grip-badge ok">已生效</span>
          <span v-else-if="calib.gripper_calibrated" class="grip-badge pending">待锁定</span>
          <span v-if="robot.gripper_tick != null" class="grip-live-meta">
            实时 {{ robot.gripper_tick }} tick · {{ robot.gripper_pct ?? 0 }}%
          </span>
        </div>
        <span class="hold-pill" :class="{ active: robot.gripper_holding }">
          {{ robot.connected ? (robot.gripper_holding ? '已夹持' : '未夹持') : '未连接' }}
        </span>
      </div>

      <!-- 实时行程可视化标尺 -->
      <div class="gauge-wrap">
        <div class="gauge-track">
          <div
            class="gauge-hold-band"
            :style="{ left: `${holdBandLeftPct}%`, width: `${holdBandWidthPct}%` }"
          />
          <div
            v-if="robot.gripper_tick != null"
            class="gauge-pointer"
            :style="{ left: `${livePointerPct}%` }"
          />
        </div>
        <div class="gauge-labels">
          <span>空闭 {{ calib.close_tick }} tick</span>
          <span class="gauge-hold-text">持物区间 {{ calib.hold_min_tick }} ~ {{ calib.hold_max_tick }} tick</span>
          <span>张开 {{ calib.open_tick }} tick</span>
        </div>
      </div>

      <!-- 行程异常提示 -->
      <div v-if="strokeWarning" class="grip-warn-box">
        {{ strokeWarning }}
      </div>

      <!-- 已锁定视图 -->
      <template v-if="isEeLocked">
        <div class="grip-kpi-row">
          <div class="grip-kpi">
            <span class="grip-kpi-k">有效行程跨度</span>
            <span class="grip-kpi-v">{{ Math.abs(calib.open_tick - calib.close_tick) }} tick</span>
          </div>
          <div class="grip-kpi">
            <span class="grip-kpi-k">指尖长度 |Z|</span>
            <span class="grip-kpi-v">{{ Math.abs(calib.tip_z_mm).toFixed(1) }} mm</span>
          </div>
          <div class="grip-kpi">
            <span class="grip-kpi-k">更新时间</span>
            <span class="grip-kpi-v muted">{{ calib.updated_at || '--' }}</span>
          </div>
        </div>

        <div class="grip-foot">
          <div class="grip-foot-left">
            <a-button
              size="small"
              :disabled="!robot.connected || robot.teach_mode"
              :loading="busy === 'test_open'"
              @click="testGripper(true)"
            >
              测试张开
            </a-button>
            <a-button
              size="small"
              :disabled="!robot.connected || robot.teach_mode"
              :loading="busy === 'test_close'"
              @click="testGripper(false)"
            >
              测试闭合
            </a-button>
            <span class="grip-foot-note">如需重标，请点击左下角「恢复默认」</span>
          </div>
          <a-button type="primary" @click="emit('go-handeye')">
            下一步：前往手眼标定
          </a-button>
        </div>
      </template>

      <!-- 未锁定视图：两步实机采集 + 一键测试 + 锁定 -->
      <template v-else>
        <p class="grip-desc">
          建议开启顶部「示教模式」手掰夹爪依次记录全开与空闭刻度，系统将自动推导防堵转限位与持物判断区间；装机仅需做一次，标准 SO-101 无需额外标定指尖 TCP。
        </p>

        <div class="capture-grid">
          <div class="capture-card">
            <div class="cap-top">
              <span class="cap-step">1</span>
              <span class="cap-title">最大张开位</span>
              <span class="cap-val">{{ calib.open_tick }} <small>tick</small></span>
            </div>
            <p class="cap-desc">将夹爪掰至最大张开状态后点击记录</p>
            <a-button
              block
              type="primary"
              :disabled="!robot.connected"
              :loading="busy === 'rec_open'"
              @click="recordGripper('open')"
            >
              记录当前为最大张开
            </a-button>
          </div>

          <div class="capture-card">
            <div class="cap-top">
              <span class="cap-step">2</span>
              <span class="cap-title">完全空闭位</span>
              <span class="cap-val">{{ calib.close_tick }} <small>tick</small></span>
            </div>
            <p class="cap-desc">松开物体让两爪轻贴闭合（勿用力过挤）</p>
            <a-button
              block
              type="primary"
              :disabled="!robot.connected"
              :loading="busy === 'rec_close'"
              @click="recordGripper('close')"
            >
              记录当前为空闭
            </a-button>
          </div>
        </div>

        <div class="grip-action-bar">
          <div class="grip-foot-left">
            <a-button
              size="small"
              :disabled="!robot.connected || robot.teach_mode"
              :loading="busy === 'test_open'"
              @click="testGripper(true)"
            >
              测试张开
            </a-button>
            <a-button
              size="small"
              :disabled="!robot.connected || robot.teach_mode"
              :loading="busy === 'test_close'"
              @click="testGripper(false)"
            >
              测试闭合
            </a-button>
            <button type="button" class="grip-link-btn" @click="showAdvanced = !showAdvanced">
              {{ showAdvanced ? '收起高级参数' : '高级参数（手动刻度 / 改装指尖）' }}
            </button>
          </div>
          <a-button
            type="primary"
            :disabled="!calib.gripper_calibrated"
            :loading="busy === 'finalize'"
            @click="finalizeGripper"
          >
            完成并锁定夹爪标定
          </a-button>
        </div>

        <!-- 折叠高级参数：仅在手动微调刻度或改装加长夹爪时展开 -->
        <div v-if="showAdvanced" class="adv-box">
          <div class="adv-grid">
            <label class="adv-field">
              <span>张开 (open)</span>
              <a-input-number v-model:value="form.open_tick" :min="0" :max="4095" size="small" class="adv-input" @change="formDirty = true" />
            </label>
            <label class="adv-field">
              <span>空闭 (close)</span>
              <a-input-number v-model:value="form.close_tick" :min="0" :max="4095" size="small" class="adv-input" @change="formDirty = true" />
            </label>
            <label class="adv-field">
              <span>持物下限</span>
              <a-input-number v-model:value="form.hold_min_tick" :min="0" :max="4095" size="small" class="adv-input" @change="formDirty = true" />
            </label>
            <label class="adv-field">
              <span>持物上限</span>
              <a-input-number v-model:value="form.hold_max_tick" :min="0" :max="4095" size="small" class="adv-input" @change="formDirty = true" />
            </label>
            <label class="adv-field">
              <span>指尖长度 Z (mm)</span>
              <a-input-number v-model:value="form.tip_z_mm" :min="-200" :max="-20" :step="0.5" size="small" class="adv-input" @change="formDirty = true" />
            </label>
          </div>
          <div class="adv-foot">
            <span class="adv-hint">标准 SO-101 默认指尖 Z 约 -98 ~ -100 mm，仅更换加长爪时需调整</span>
            <a-button size="small" type="primary" :loading="busy === 'save_adv'" @click="saveAdvancedParams">
              保存高级参数
            </a-button>
          </div>
        </div>
      </template>
    </section>
  </div>
</template>

<script setup lang="ts">
import { computed, onMounted, reactive, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  InputNumber as AInputNumber,
} from 'ant-design-vue'
import { api, errorMessage } from '../api'
import { useTeachMode } from '../composables/useTeachMode'
import { useSmartPoll } from '../composables/useSmartPoll'
import type { EndEffectorCalibrationData, EndEffectorStateResponse } from '../types'

const emit = defineEmits<{
  (e: 'status-change', payload: { connected: boolean; calibrated: boolean; finalized: boolean; updated_at: string | null }): void
  (e: 'go-handeye'): void
}>()

const { message, modal } = AntApp.useApp()
const { setTeachModeLocal } = useTeachMode()

const busy = ref<string | null>(null)
const initialLoaded = ref(false)
const showAdvanced = ref(false)
const formDirty = ref(false)
const strokeWarning = ref('')

const calib = reactive<EndEffectorCalibrationData>({
  calibrated: false,
  finalized: false,
  gripper_calibrated: false,
  tcp_calibrated: false,
  open_tick: 3065,
  close_tick: 1590,
  hold_min_tick: 1630,
  hold_max_tick: 2650,
  relief_ticks: 40,
  tip_x_mm: -7.9,
  tip_y_mm: -0.22,
  tip_z_mm: -98.13,
  tcp_samples: { T1: null, T2: null, T3: null, T4: null },
  tcp_fit_error_mm: null,
  updated_at: null,
})

const form = reactive({
  open_tick: 3065,
  close_tick: 1590,
  hold_min_tick: 1630,
  hold_max_tick: 2650,
  tip_z_mm: -98.13,
})

const robot = reactive<EndEffectorStateResponse['robot']>({
  connected: false,
  teach_mode: false,
  ticks: {},
  pose: null,
  gripper_tick: null,
  gripper_pct: null,
  gripper_load: 0,
  gripper_holding: false,
})

const isEeLocked = computed(() => Boolean(calib.finalized && calib.calibrated))

const hasExistingEeData = computed(() =>
  Boolean(calib.calibrated || calib.finalized || calib.gripper_calibrated),
)

const tickRange = computed(() => {
  const lo = Math.min(calib.close_tick, calib.open_tick)
  const hi = Math.max(calib.close_tick, calib.open_tick)
  return { lo, hi, span: Math.max(1, hi - lo) }
})

function tickToTrackPct(t: number): number {
  const { lo, span } = tickRange.value
  return Math.max(0, Math.min(100, ((t - lo) / span) * 100))
}

const holdBandLeftPct = computed(() => tickToTrackPct(Math.min(calib.hold_min_tick, calib.hold_max_tick)))
const holdBandWidthPct = computed(() => {
  const l = tickToTrackPct(Math.min(calib.hold_min_tick, calib.hold_max_tick))
  const r = tickToTrackPct(Math.max(calib.hold_min_tick, calib.hold_max_tick))
  return Math.max(2, r - l)
})
const livePointerPct = computed(() => (robot.gripper_tick == null ? 0 : tickToTrackPct(robot.gripper_tick)))

function syncFormFromCalib(src: EndEffectorCalibrationData): void {
  form.open_tick = src.open_tick
  form.close_tick = src.close_tick
  form.hold_min_tick = src.hold_min_tick
  form.hold_max_tick = src.hold_max_tick
  form.tip_z_mm = src.tip_z_mm
}

function emitStatus(): void {
  emit('status-change', {
    connected: robot.connected,
    calibrated: calib.calibrated,
    finalized: Boolean(calib.finalized),
    updated_at: calib.updated_at,
  })
}

async function fetchState(): Promise<void> {
  try {
    const res = await api<EndEffectorStateResponse>('/api/calibration/end-effector/state')
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    setTeachModeLocal(res.robot.teach_mode, res.robot.connected)
    if (!formDirty.value) syncFormFromCalib(res.calibration)
    emitStatus()
  } catch {
    // 轮询静默忽略瞬时抖动
  } finally {
    initialLoaded.value = true
  }
}

const poll = useSmartPoll(fetchState, {
  getIntervalMs: () => (robot.connected ? 900 : 2500),
  runOnResume: true,
})

onMounted(async () => {
  await fetchState()
  poll.start(false)
})

async function recordGripper(kind: 'open' | 'close'): Promise<void> {
  busy.value = `rec_${kind}`
  try {
    const res = await api<{
      recorded_tick: number
      stroke_health?: { ok: boolean; level: string; warning: string }
      calibration: EndEffectorCalibrationData
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/record-gripper', 'POST', { kind })
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    strokeWarning.value = res.stroke_health?.warning || ''
    emitStatus()
    message.success(kind === 'open' ? `已记录最大张开位：${res.recorded_tick} tick` : `已记录完全空闭位：${res.recorded_tick} tick`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function testGripper(open: boolean): Promise<void> {
  busy.value = open ? 'test_open' : 'test_close'
  try {
    const res = await api<{ robot: EndEffectorStateResponse['robot'] }>('/api/calibration/end-effector/test-gripper', 'POST', { open })
    Object.assign(robot, res.robot)
    message.success(open ? '夹爪已张开到位' : '夹爪已闭合到位')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function saveAdvancedParams(): Promise<void> {
  busy.value = 'save_adv'
  try {
    const res = await api<{
      stroke_health?: { warning: string }
      calibration: EndEffectorCalibrationData
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/save', 'POST', {
      open_tick: form.open_tick,
      close_tick: form.close_tick,
      hold_min_tick: form.hold_min_tick,
      hold_max_tick: form.hold_max_tick,
      tip_z_mm: form.tip_z_mm,
    })
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    strokeWarning.value = res.stroke_health?.warning || ''
    emitStatus()
    message.success('高级参数已保存')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function finalizeGripper(): Promise<void> {
  busy.value = 'finalize'
  try {
    const res = await api<{
      warning?: string
      calibration: EndEffectorCalibrationData
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/finalize', 'POST')
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    emitStatus()
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success('夹爪标定已锁定生效')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function resetAll(): Promise<void> {
  busy.value = 'reset'
  try {
    const res = await api<{ calibration: EndEffectorCalibrationData; robot: EndEffectorStateResponse['robot'] }>(
      '/api/calibration/end-effector/reset',
      'POST',
    )
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    strokeWarning.value = ''
    showAdvanced.value = false
    emitStatus()
    message.success('已恢复夹爪出厂默认参数')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function exportEndEffector(): Promise<void> {
  busy.value = 'export'
  try {
    const res = await api<{ schema: string; exported_at: string; calibration: EndEffectorCalibrationData }>(
      '/api/calibration/end-effector/export',
    )
    const d = new Date()
    const pad = (n: number) => String(n).padStart(2, '0')
    const stamp = `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`
    const blob = new Blob([JSON.stringify(res, null, 2)], { type: 'application/json;charset=utf-8' })
    const url = URL.createObjectURL(blob)
    const link = document.createElement('a')
    link.href = url
    link.download = `so101-gripper-calibration-${stamp}.json`
    document.body.appendChild(link)
    link.click()
    document.body.removeChild(link)
    URL.revokeObjectURL(url)
    message.success('已导出夹爪标定配置')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

function triggerImport(inputEl?: HTMLInputElement | null): void {
  modal.confirm({
    title: '导入夹爪标定配置',
    content: hasExistingEeData.value
      ? '请选择从本系统导出的末端/夹爪标定 .json 文件；检测到当前已有标定数据，选定文件后将进行覆盖二次确认。'
      : '请选择从本系统导出的末端/夹爪标定 .json 文件进行恢复。',
    okText: '选择 JSON 文件',
    cancelText: '取消',
    onOk: () => {
      inputEl?.click()
    },
  })
}

async function applyImport(parsed: unknown): Promise<void> {
  busy.value = 'import'
  try {
    const res = await api<{
      calibration: EndEffectorCalibrationData
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/import', 'POST', parsed)
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    emitStatus()
    message.success('夹爪标定导入成功')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function handleImportFileChange(ev: Event): Promise<void> {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return
  let parsed: unknown
  try {
    parsed = JSON.parse(await file.text())
  } catch {
    message.error('所选文件不是合法的 JSON 格式')
    return
  }
  if (hasExistingEeData.value) {
    modal.confirm({
      title: '确认覆盖已有夹爪标定？',
      content: `确认使用「${file.name}」覆盖当前夹爪标定参数吗？`,
      okText: '确认覆盖',
      okType: 'danger',
      cancelText: '取消',
      onOk: () => applyImport(parsed),
    })
    return
  }
  await applyImport(parsed)
}

defineExpose({ resetAll, exportEndEffector, triggerImport, handleImportFileChange })
</script>

<style scoped>
.grip-root {
  display: flex;
  flex-direction: column;
  gap: 16px;
}

.grip-card {
  background: transparent;
  border: none;
  border-radius: 0;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 18px;
}

.grip-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
  padding-bottom: 14px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.grip-head-left {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}

.grip-title {
  font-size: 16px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
}

.grip-badge {
  font-size: 11.5px;
  font-weight: 600;
  padding: 2px 9px;
  border-radius: 999px;
}

.grip-badge.ok {
  background: #ecfdf5;
  color: #15803d;
  border: 1px solid #bbf7d0;
}

.grip-badge.pending {
  background: #fffbeb;
  color: #b45309;
  border: 1px solid #fde68a;
}

.grip-live-meta {
  font-size: 12.5px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.hold-pill {
  font-size: 12px;
  font-weight: 500;
  padding: 3px 10px;
  border-radius: 999px;
  background: #f1f5f9;
  color: #475569;
}

.hold-pill.active {
  background: #dcfce7;
  color: #15803d;
}

.gauge-wrap {
  display: flex;
  flex-direction: column;
  gap: 7px;
}

.gauge-track {
  position: relative;
  height: 10px;
  border-radius: 999px;
  background: #f1f5f9;
  overflow: visible;
}

.gauge-hold-band {
  position: absolute;
  top: 0;
  bottom: 0;
  border-radius: 999px;
  background: linear-gradient(90deg, #86efac, #34d399);
}

.gauge-pointer {
  position: absolute;
  top: 50%;
  width: 14px;
  height: 14px;
  border-radius: 50%;
  background: #0f172a;
  border: 2.5px solid #ffffff;
  box-shadow: 0 1px 4px rgba(15, 23, 42, 0.3);
  transform: translate(-50%, -50%);
  transition: left 0.15s ease;
}

.gauge-labels {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 12px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.gauge-hold-text {
  color: #15803d;
  font-weight: 500;
}

.grip-warn-box {
  padding: 9px 12px;
  border-radius: 9px;
  background: #fffbeb;
  border: 1px solid #fde68a;
  color: #92400e;
  font-size: 12.5px;
}

.grip-desc {
  margin: 0;
  font-size: 13px;
  line-height: 1.55;
  color: #64748b;
}

.capture-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 12px;
}

.capture-card {
  padding: 14px 16px;
  border-radius: 10px;
  border: 1px solid #e2e8f0;
  background: #f8fafc;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.cap-top {
  display: flex;
  align-items: center;
  gap: 8px;
}

.cap-step {
  width: 22px;
  height: 22px;
  border-radius: 999px;
  background: #e2e8f0;
  color: #1e293b;
  font-size: 12px;
  font-weight: 700;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.cap-title {
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.cap-val {
  margin-left: auto;
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.cap-val small {
  font-weight: 400;
  color: #64748b;
}

.cap-desc {
  margin: 0;
  font-size: 12.5px;
  color: #64748b;
}

.grip-kpi-row {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 10px;
}

.grip-kpi {
  padding: 11px 14px;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid #f1f5f9;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.grip-kpi-k {
  font-size: 12px;
  color: #64748b;
}

.grip-kpi-v {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.grip-kpi-v.muted {
  font-size: 13px;
  font-weight: 500;
  color: #475569;
}

.grip-foot,
.grip-action-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
  padding-top: 14px;
  border-top: 1px solid rgba(15, 23, 42, 0.065);
}

.grip-foot-left {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.grip-foot-note {
  font-size: 12px;
  color: #94a3b8;
}

.grip-link-btn {
  border: none;
  background: transparent;
  color: #64748b;
  font-size: 12.5px;
  cursor: pointer;
  padding: 4px 6px;
  border-radius: 6px;
}

.grip-link-btn:hover {
  color: #0f172a;
  background: #f1f5f9;
}

.adv-box {
  padding: 12px 14px;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.adv-grid {
  display: grid;
  grid-template-columns: repeat(5, minmax(0, 1fr));
  gap: 10px;
}

.adv-field {
  display: flex;
  flex-direction: column;
  gap: 4px;
  font-size: 12px;
  color: #475569;
}

.adv-input {
  width: 100%;
}

.adv-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}

.adv-hint {
  font-size: 12px;
  color: #94a3b8;
}

@media (max-width: 768px) {
  .capture-grid,
  .grip-kpi-row {
    grid-template-columns: 1fr;
  }

  .adv-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}
</style>
