<template>
  <AppHeader
    :connected="sim.available"
    :status-text="sim.available ? 'MuJoCo 物理引擎就绪' : '仿真未就绪'"
  />

  <main class="page sim-page">
    <div class="sim-layout">
      <!-- 左侧：MuJoCo 双视角物理渲染舞台与场景遥测 -->
      <section class="stage-col">
        <div class="surface-card stage-card">
          <header class="stage-toolbar">
            <div class="stage-title-group">
              <span class="stage-title">物理仿真视口</span>
              <span class="phase-badge" :class="phaseBadgeClass">
                <span class="phase-dot" />
                {{ sim.ball_in_cup ? '网球已入杯' : sim.phase }}
              </span>
              <span class="sim-clock">{{ sim.sim_time.toFixed(2) }}s</span>
            </div>

            <a-radio-group v-model:value="viewMode" size="small" button-style="solid" class="view-switcher">
              <a-radio-button value="both">双视角</a-radio-button>
              <a-radio-button value="wrist">腕部相机</a-radio-button>
              <a-radio-button value="overview">全局视角</a-radio-button>
            </a-radio-group>
          </header>

          <div class="viewport-grid" :class="`mode-${viewMode}`">
            <div v-if="viewMode === 'both' || viewMode === 'overview'" class="viewport-frame">
              <div class="viewport-hud">
                <span class="hud-pill">
                  <span class="hud-dot" />
                  全局视角
                </span>
              </div>
              <img
                class="viewport-img"
                :src="`/api/sim/stream?camera=overview&v=${streamKey}`"
                alt="MuJoCo 全局物理视角"
              >
            </div>

            <div v-if="viewMode === 'both' || viewMode === 'wrist'" class="viewport-frame">
              <div class="viewport-hud">
                <span class="hud-pill">
                  <span class="hud-dot wrist" />
                  腕部视角
                </span>
              </div>
              <img
                class="viewport-img"
                :src="`/api/sim/stream?camera=wrist&v=${streamKey}`"
                alt="MuJoCo 腕部摄像头视角"
              >
            </div>
          </div>

          <div class="telemetry-strip">
            <div class="metric-tile">
              <span class="metric-label">网球位置 (m)</span>
              <span class="metric-value mono">
                {{ sim.ball_xyz[0].toFixed(3) }}, {{ sim.ball_xyz[1].toFixed(3) }}, {{ sim.ball_xyz[2].toFixed(3) }}
              </span>
            </div>
            <div class="metric-tile">
              <span class="metric-label">纸杯位置 (m)</span>
              <span class="metric-value mono">
                {{ sim.cup_xyz[0].toFixed(3) }}, {{ sim.cup_xyz[1].toFixed(3) }}, {{ sim.cup_xyz[2].toFixed(3) }}
              </span>
            </div>
            <div class="metric-tile" :class="{ highlight: sim.ball_in_cup }">
              <span class="metric-label">距杯心偏差</span>
              <span class="metric-value mono">{{ sim.xy_error_mm }} <small>mm</small></span>
            </div>
            <div class="metric-tile">
              <span class="metric-label">第 5 轴朝向</span>
              <span class="metric-value mono">{{ sim.wrist_roll_deg }}<small>°</small></span>
            </div>
          </div>
        </div>
      </section>

      <!-- 右侧：任务控制 + 末端位姿 + 6 轴微调 -->
      <aside class="control-col">
        <div class="surface-card">
          <header class="card-header">
            <span class="card-title">任务控制</span>
            <RouterLink to="/agent" class="jump-link">前往智能体闭环 →</RouterLink>
          </header>

          <div class="control-body">
            <div class="primary-actions">
              <a-button
                v-if="!sim.running_demo"
                type="primary"
                size="middle"
                block
                class="hero-btn"
                :loading="busyAction === 'start'"
                @click="startDemo(false)"
              >
                运行抓球入杯
              </a-button>
              <a-button
                v-else
                danger
                size="middle"
                block
                class="hero-btn"
                :loading="busyAction === 'stop'"
                @click="stopDemo"
              >
                停止当前演示
              </a-button>
            </div>

            <div class="secondary-actions">
              <a-button block :loading="busyAction === 'random'" @click="startDemo(true)">
                随机球位重抓
              </a-button>
              <a-button block :loading="busyAction === 'reset'" @click="resetScene">
                重置场景
              </a-button>
            </div>

            <div class="setting-list">
              <div class="setting-row">
                <span class="setting-label">自动循环演示</span>
                <a-switch v-model:checked="loopDemo" size="small" />
              </div>

              <div class="setting-row">
                <span class="setting-label">第 5 轴 (wrist_roll)</span>
                <a-radio-group v-model:value="wristRollDeg" size="small" @change="onWristRollChange">
                  <a-radio-button :value="-90">-90°</a-radio-button>
                  <a-radio-button :value="0">0°</a-radio-button>
                  <a-radio-button :value="90">+90°</a-radio-button>
                </a-radio-group>
              </div>
            </div>
          </div>
        </div>

        <div class="surface-card">
          <header class="card-header">
            <span class="card-title">末端状态 (TCP)</span>
            <span class="grip-pill" :class="{ holding: sim.holding }">
              {{ sim.holding ? '已夹持' : `开度 ${sim.pose.gripper_pct}%` }}
            </span>
          </header>

          <div class="coord-grid">
            <div class="coord-tile">
              <span class="coord-label">X 前方</span>
              <span class="coord-val mono">{{ sim.pose.x_mm }}<small>mm</small></span>
            </div>
            <div class="coord-tile">
              <span class="coord-label">Y +左/-右</span>
              <span class="coord-val mono">{{ sim.pose.y_mm }}<small>mm</small></span>
            </div>
            <div class="coord-tile">
              <span class="coord-label">Z 高度</span>
              <span class="coord-val mono">{{ sim.pose.z_mm }}<small>mm</small></span>
            </div>
            <div class="coord-tile">
              <span class="coord-label">Pitch 俯仰</span>
              <span class="coord-val mono">{{ sim.pose.pitch_deg }}<small>°</small></span>
            </div>
          </div>

          <div class="gripper-bar-wrap">
            <div class="gripper-bar-track">
              <div
                class="gripper-bar-fill"
                :class="{ holding: sim.holding }"
                :style="{ width: `${Math.max(4, Math.min(100, sim.pose.gripper_pct))}%` }"
              />
            </div>
          </div>
        </div>

        <div class="surface-card">
          <header class="card-header">
            <span class="card-title">6 轴手动微调</span>
          </header>

          <div class="joint-list">
            <div v-for="j in JOINT_CONTROLS" :key="j.id" class="joint-row">
              <div class="joint-meta">
                <span class="joint-name">
                  <span class="joint-badge">J{{ j.id }}</span>
                  {{ j.label }}
                </span>
                <span class="joint-readout mono">
                  {{ manualTicks[j.id] }}
                  <small>{{ tickToDegText(manualTicks[j.id]) }}</small>
                </span>
              </div>
              <a-slider
                :value="manualTicks[j.id]"
                :min="j.min"
                :max="j.max"
                :step="5"
                @change="(val: number | [number, number]) => onSliderChange(j.id, Array.isArray(val) ? val[0] : val)"
              />
            </div>
          </div>
        </div>
      </aside>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Slider as ASlider,
  Switch as ASwitch,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type { SimStatusResponse } from '../types'

const { message } = AntApp.useApp()

const JOINT_CONTROLS = [
  { id: 1, label: '底座旋转', min: 850, max: 3250 },
  { id: 2, label: '肩部俯仰', min: 960, max: 3050 },
  { id: 3, label: '肘部弯曲', min: 1000, max: 3130 },
  { id: 4, label: '腕部俯仰', min: 930, max: 3200 },
  { id: 5, label: '腕部旋转', min: 340, max: 3750 },
  { id: 6, label: '夹爪开合', min: 1400, max: 3000 },
] as const

const viewMode = ref<'both' | 'wrist' | 'overview'>('both')
const streamKey = ref(Date.now())
const loopDemo = ref(true)
const wristRollDeg = ref(-90)
const busyAction = ref<string | null>(null)
const isDragging = ref(false)
let pollTimer: number | null = null
let sliderTimer: number | null = null

const sim = reactive<SimStatusResponse>({
  available: true,
  running_demo: false,
  loop_demo: true,
  phase: '就绪',
  wrist_roll_deg: -90,
  sim_time: 0,
  ticks: { '1': 2048, '2': 1624, '3': 2602, '4': 2537, '5': 1024, '6': 2850 },
  joints_rad: [0, -0.65, 0.85, 0.75, -1.5708, 1.35],
  pose: { x_mm: 0, y_mm: 0, z_mm: 0, pitch_deg: 0, roll_deg: -90, gripper_pct: 100, gripper_tick: 2850 },
  holding: false,
  ball_in_cup: false,
  ball_xyz: [0.22, -0.08, 0.0315],
  cup_xyz: [0.21, 0.09, 0],
  xy_error_mm: 0,
})

const manualTicks = reactive<Record<number, number>>({
  1: 2048,
  2: 1624,
  3: 2602,
  4: 2537,
  5: 1024,
  6: 2850,
})

const phaseBadgeClass = computed(() => {
  if (sim.ball_in_cup) return 'is-success'
  if (sim.running_demo) return 'is-running'
  return 'is-idle'
})

function tickToDegText(tick: number): string {
  const deg = ((tick - 2048) / 4096) * 360
  return `${deg >= 0 ? '+' : ''}${deg.toFixed(0)}°`
}

function applyStatus(data: SimStatusResponse) {
  Object.assign(sim, data)
  if (!isDragging.value && data.ticks) {
    for (let i = 1; i <= 6; i += 1) {
      const v = data.ticks[String(i)]
      if (typeof v === 'number') manualTicks[i] = v
    }
  }
}

async function fetchStatus() {
  try {
    const data = await api<SimStatusResponse>('/api/sim/status')
    applyStatus(data)
  } catch {
    sim.available = false
  }
}

async function startDemo(randomize: boolean) {
  busyAction.value = randomize ? 'random' : 'start'
  try {
    const data = await api<SimStatusResponse>('/api/sim/demo/start', 'POST', {
      randomize_ball: randomize,
      wrist_roll_deg: wristRollDeg.value,
      loop_demo: loopDemo.value,
    })
    applyStatus(data)
    message.success(randomize ? '已随机重置球位并启动抓取' : '已启动抓球入杯物理演示')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busyAction.value = null
  }
}

async function stopDemo() {
  busyAction.value = 'stop'
  try {
    const data = await api<SimStatusResponse>('/api/sim/demo/stop', 'POST')
    applyStatus(data)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busyAction.value = null
  }
}

async function resetScene() {
  busyAction.value = 'reset'
  try {
    const data = await api<SimStatusResponse>('/api/sim/reset', 'POST', {
      randomize_ball: false,
      wrist_roll_deg: wristRollDeg.value,
    })
    applyStatus(data)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busyAction.value = null
  }
}

async function onWristRollChange() {
  if (sim.running_demo) {
    await startDemo(false)
  } else {
    await resetScene()
  }
}

function onSliderChange(jointId: number, val: number) {
  isDragging.value = true
  manualTicks[jointId] = val
  if (sliderTimer !== null) window.clearTimeout(sliderTimer)
  sliderTimer = window.setTimeout(async () => {
    try {
      const data = await api<SimStatusResponse>('/api/sim/joints', 'POST', { ticks: { [jointId]: val } })
      applyStatus(data)
    } catch (err) {
      message.error(errorMessage(err))
    } finally {
      isDragging.value = false
    }
  }, 60)
}

onMounted(async () => {
  await fetchStatus()
  pollTimer = window.setInterval(fetchStatus, 350)
})

onBeforeUnmount(() => {
  if (pollTimer !== null) window.clearInterval(pollTimer)
  if (sliderTimer !== null) window.clearTimeout(sliderTimer)
})
</script>

<style scoped>
.sim-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 356px;
  gap: 18px;
  align-items: start;
}

.stage-col,
.control-col {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.surface-card {
  background: var(--surface);
  border: 1px solid var(--border);
  border-radius: 14px;
  padding: 16px;
  box-shadow: 0 2px 8px rgba(15, 23, 42, 0.04);
}

.stage-card {
  padding: 16px 18px 18px;
}

.stage-toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
  margin-bottom: 14px;
}

.stage-title-group {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}

.stage-title {
  font-size: 15px;
  font-weight: 700;
  color: var(--text);
  letter-spacing: -0.01em;
}

.phase-badge {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 3px 10px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 500;
  background: #f1f5f9;
  color: #475569;
}

.phase-badge .phase-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #94a3b8;
}

.phase-badge.is-running {
  background: #eff6ff;
  color: #1d4ed8;
}

.phase-badge.is-running .phase-dot {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.18);
  animation: pulseDot 1.6s ease-in-out infinite;
}

.phase-badge.is-success {
  background: #ecfdf5;
  color: #047857;
}

.phase-badge.is-success .phase-dot {
  background: #10b981;
}

@keyframes pulseDot {
  0%, 100% { opacity: 1; transform: scale(1); }
  50% { opacity: 0.55; transform: scale(0.85); }
}

.sim-clock {
  font-size: 12px;
  font-weight: 500;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
  padding: 2px 8px;
  border-radius: 6px;
  background: var(--surface-muted);
}

.viewport-grid {
  display: grid;
  gap: 14px;
}

.viewport-grid.mode-both {
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

.viewport-grid.mode-wrist,
.viewport-grid.mode-overview {
  grid-template-columns: 1fr;
}

.viewport-frame {
  position: relative;
  border-radius: 12px;
  overflow: hidden;
  background: #0b1120;
  border: 1px solid rgba(15, 23, 42, 0.12);
  box-shadow: inset 0 1px 0 rgba(255, 255, 255, 0.04);
}

.viewport-hud {
  position: absolute;
  top: 10px;
  left: 10px;
  right: 10px;
  z-index: 2;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  pointer-events: none;
}

.hud-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 10px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.68);
  backdrop-filter: blur(8px);
  color: #f8fafc;
  font-size: 11px;
  font-weight: 500;
  border: 1px solid rgba(255, 255, 255, 0.12);
}

.hud-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #38bdf8;
}

.hud-dot.wrist {
  background: #a78bfa;
}

.hud-spec {
  padding: 3px 8px;
  border-radius: 6px;
  background: rgba(15, 23, 42, 0.52);
  backdrop-filter: blur(6px);
  color: #cbd5e1;
  font-size: 11px;
}

.viewport-img {
  width: 100%;
  aspect-ratio: 4 / 3;
  object-fit: cover;
  display: block;
  background: #0b1120;
}

.telemetry-strip {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 10px;
  margin-top: 14px;
}

.metric-tile {
  padding: 10px 12px;
  border-radius: 10px;
  background: var(--surface-muted);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 4px;
  transition: border-color 0.2s, background-color 0.2s;
}

.metric-tile.highlight {
  background: #ecfdf5;
  border-color: #a7f3d0;
}

.metric-label {
  font-size: 11px;
  color: var(--text-tertiary);
}

.metric-value {
  font-size: 13px;
  font-weight: 600;
  color: var(--text);
}

.metric-tile.highlight .metric-value {
  color: #047857;
}

.metric-value small {
  font-size: 11px;
  font-weight: 500;
  color: var(--text-secondary);
}

.mono {
  font-variant-numeric: tabular-nums;
}

.card-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 12px;
}

.card-title {
  font-size: 14px;
  font-weight: 700;
  color: var(--text);
}

.jump-link {
  font-size: 12px;
  font-weight: 500;
  color: var(--primary);
  text-decoration: none;
}

.jump-link:hover {
  text-decoration: underline;
}

.control-body {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.hero-btn {
  height: 38px;
  font-weight: 600;
  border-radius: 9px;
}

.secondary-actions {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}

.secondary-actions :deep(.ant-btn) {
  border-radius: 8px;
}

.setting-list {
  margin-top: 2px;
  border-top: 1px solid var(--border);
  padding-top: 6px;
}

.setting-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 7px 0;
}

.setting-label {
  font-size: 13px;
  color: var(--text-secondary);
}

.grip-pill {
  padding: 2px 9px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  background: #eff6ff;
  color: #1d4ed8;
}

.grip-pill.holding {
  background: #ecfdf5;
  color: #047857;
}

.coord-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}

.coord-tile {
  background: var(--surface-muted);
  border: 1px solid var(--border);
  border-radius: 10px;
  padding: 9px 11px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.coord-label {
  font-size: 11px;
  color: var(--text-tertiary);
}

.coord-val {
  font-size: 17px;
  font-weight: 700;
  color: var(--text);
  line-height: 1.25;
}

.coord-val small {
  font-size: 11px;
  font-weight: 500;
  color: var(--text-secondary);
  margin-left: 2px;
}

.gripper-bar-wrap {
  margin-top: 10px;
}

.gripper-bar-track {
  height: 5px;
  border-radius: 999px;
  background: #e2e8f0;
  overflow: hidden;
}

.gripper-bar-fill {
  height: 100%;
  border-radius: 999px;
  background: linear-gradient(90deg, #3b82f6, #60a5fa);
  transition: width 0.2s ease;
}

.gripper-bar-fill.holding {
  background: linear-gradient(90deg, #10b981, #34d399);
}

.hint-text {
  font-size: 11px;
  color: var(--text-tertiary);
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.joint-row {
  display: flex;
  flex-direction: column;
}

.joint-meta {
  display: flex;
  justify-content: space-between;
  align-items: center;
  font-size: 12px;
}

.joint-name {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  color: var(--text-secondary);
}

.joint-badge {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  min-width: 22px;
  height: 18px;
  padding: 0 5px;
  border-radius: 5px;
  background: #eef2ff;
  color: #3730a3;
  font-size: 11px;
  font-weight: 700;
}

.joint-readout {
  font-weight: 600;
  color: var(--text);
}

.joint-readout small {
  margin-left: 5px;
  font-size: 11px;
  font-weight: 500;
  color: var(--text-tertiary);
}

.joint-row :deep(.ant-slider) {
  margin: 4px 2px 7px;
}

@media (max-width: 1100px) {
  .sim-layout {
    grid-template-columns: 1fr;
  }
  .telemetry-strip {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}

@media (max-width: 640px) {
  .viewport-grid.mode-both {
    grid-template-columns: 1fr;
  }
}
</style>
