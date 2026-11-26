<template>
  <AppHeader
    :connected="sim.available"
    :status-text="sim.available ? 'MuJoCo 物理引擎就绪' : '仿真未就绪'"
  >
    <a-space :size="8">
      <a-button size="small" type="primary" :loading="busyAction === 'start'" @click="startDemo(false)">
        运行抓球入杯
      </a-button>
      <a-button size="small" :loading="busyAction === 'random'" @click="startDemo(true)">
        随机球位
      </a-button>
      <a-button size="small" :loading="busyAction === 'reset'" @click="resetScene">
        重置
      </a-button>
    </a-space>
  </AppHeader>

  <main class="page sim-page">
    <div class="sim-layout">
      <!-- 左侧：实时物理相机视图（单腕部摄像头 + 全局观察视角） -->
      <section class="stage-col">
        <a-card :bordered="false" size="small" class="panel-card stage-card">
          <template #title>
            <div class="stage-head">
              <span class="card-title">MuJoCo 物理仿真实时视图</span>
              <a-tag :color="sim.ball_in_cup ? 'success' : 'processing'" class="status-pill">
                {{ sim.ball_in_cup ? '网球已入杯 ✓' : sim.phase }}
              </a-tag>
              <span class="sim-clock">t = {{ sim.sim_time.toFixed(2) }}s</span>
            </div>
          </template>
          <template #extra>
            <a-radio-group v-model:value="viewMode" size="small">
              <a-radio-button value="both">双视角</a-radio-button>
              <a-radio-button value="wrist">单腕部相机</a-radio-button>
              <a-radio-button value="overview">全局视角</a-radio-button>
            </a-radio-group>
          </template>

          <div class="viewport-grid" :class="`mode-${viewMode}`">
            <div v-if="viewMode === 'both' || viewMode === 'overview'" class="viewport-box">
              <div class="viewport-label">
                <span>全局物理视角 (Observer)</span>
                <a-tag color="default" class="mini-tag">6.3cm 网球 · 9.2cm 单层纸杯</a-tag>
              </div>
              <img
                class="viewport-img"
                :src="`/api/sim/stream?camera=overview&v=${streamKey}`"
                alt="MuJoCo 全局物理视角"
              >
            </div>

            <div v-if="viewMode === 'both' || viewMode === 'wrist'" class="viewport-box">
              <div class="viewport-label">
                <span>单腕部摄像头 (Eye-in-Hand)</span>
                <a-tag color="green" class="mini-tag">Sim-to-Real 主视觉</a-tag>
              </div>
              <img
                class="viewport-img"
                :src="`/api/sim/stream?camera=wrist&v=${streamKey}`"
                alt="MuJoCo 腕部摄像头视角"
              >
            </div>
          </div>

          <div class="scene-meta">
            <div class="meta-chip">
              <span class="meta-k">网球 XYZ</span>
              <span class="meta-v">
                ({{ sim.ball_xyz[0].toFixed(3) }}, {{ sim.ball_xyz[1].toFixed(3) }}, {{ sim.ball_xyz[2].toFixed(3) }}) m
              </span>
            </div>
            <div class="meta-chip">
              <span class="meta-k">纸杯 XYZ</span>
              <span class="meta-v">
                ({{ sim.cup_xyz[0].toFixed(3) }}, {{ sim.cup_xyz[1].toFixed(3) }}, {{ sim.cup_xyz[2].toFixed(3) }}) m
              </span>
            </div>
            <div class="meta-chip">
              <span class="meta-k">距杯心误差</span>
              <span class="meta-v" :class="{ good: sim.ball_in_cup }">{{ sim.xy_error_mm }} mm</span>
            </div>
            <div class="meta-chip">
              <span class="meta-k">第 5 轴角度</span>
              <span class="meta-v">{{ sim.wrist_roll_deg }}°</span>
            </div>
          </div>
        </a-card>
      </section>

      <!-- 右侧：任务控制 + Sim-to-Real 遥测 + 6 轴手动微调 -->
      <aside class="control-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <span class="card-title">抓取任务控制</span>
          </template>
          <template #extra>
            <RouterLink to="/agent" class="jump-link">前往智能体闭环 →</RouterLink>
          </template>

          <div class="action-grid">
            <a-button type="primary" block :loading="busyAction === 'start'" @click="startDemo(false)">
              运行抓球入杯
            </a-button>
            <a-button block :loading="busyAction === 'random'" @click="startDemo(true)">
              随机球位重抓
            </a-button>
            <a-button block :loading="busyAction === 'reset'" @click="resetScene">
              重置场景
            </a-button>
            <a-button block danger :disabled="!sim.running_demo" :loading="busyAction === 'stop'" @click="stopDemo">
              停止演示
            </a-button>
          </div>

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
        </a-card>

        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="stage-head">
              <span class="card-title">末端状态 (与真机同刻度)</span>
              <a-tag v-if="sim.holding" color="success" class="mini-tag">已夹持 Holding</a-tag>
              <a-tag v-else color="blue" class="mini-tag">开度 {{ sim.pose.gripper_pct }}%</a-tag>
            </div>
          </template>

          <div class="coord-grid">
            <div class="coord-box">
              <span class="coord-label">X 前方</span>
              <span class="coord-val">{{ sim.pose.x_mm }}<small>mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Y +左/-右</span>
              <span class="coord-val">{{ sim.pose.y_mm }}<small>mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Z 高度</span>
              <span class="coord-val">{{ sim.pose.z_mm }}<small>mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Pitch</span>
              <span class="coord-val">{{ sim.pose.pitch_deg }}<small>°</small></span>
            </div>
          </div>
        </a-card>

        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <span class="card-title">6 轴手动微调 (Ticks)</span>
          </template>
          <template #extra>
            <span class="hint-text">拖动即切换手动</span>
          </template>

          <div class="joint-list">
            <div v-for="j in JOINT_CONTROLS" :key="j.id" class="joint-row">
              <div class="joint-meta">
                <span class="joint-name">J{{ j.id }} {{ j.label }}</span>
                <span class="joint-tick">{{ manualTicks[j.id] }}</span>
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
        </a-card>
      </aside>
    </div>
  </main>
</template>

<script setup lang="ts">
import { onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Card as ACard,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Slider as ASlider,
  Space as ASpace,
  Switch as ASwitch,
  Tag as ATag,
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
  grid-template-columns: minmax(0, 1fr) 360px;
  gap: 16px;
  align-items: start;
}

.stage-col,
.control-col {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.stage-head {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 14px;
  font-weight: 600;
  color: var(--text);
}

.status-pill,
.mini-tag {
  margin: 0;
  font-size: 11px;
}

.sim-clock {
  font-size: 12px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.viewport-grid {
  display: grid;
  gap: 12px;
}

.viewport-grid.mode-both {
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

.viewport-grid.mode-wrist,
.viewport-grid.mode-overview {
  grid-template-columns: 1fr;
}

.viewport-box {
  background: #0f172a;
  border-radius: 8px;
  overflow: hidden;
  border: 1px solid #1e293b;
}

.viewport-label {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 6px 10px;
  background: #1e293b;
  color: #e2e8f0;
  font-size: 12px;
  font-weight: 500;
}

.viewport-img {
  width: 100%;
  aspect-ratio: 4 / 3;
  object-fit: contain;
  display: block;
  background: #0b1220;
}

.scene-meta {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 8px;
  margin-top: 12px;
}

.meta-chip {
  padding: 8px 10px;
  border-radius: 8px;
  background: var(--surface-muted);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.meta-k {
  font-size: 11px;
  color: var(--text-tertiary);
}

.meta-v {
  font-size: 12px;
  font-weight: 600;
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.meta-v.good {
  color: #16a34a;
}

.action-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
  margin-bottom: 12px;
}

.setting-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 8px 0;
  border-top: 1px solid var(--border);
}

.setting-label {
  font-size: 13px;
  color: var(--text-secondary);
}

.jump-link {
  font-size: 12px;
  color: var(--primary);
  text-decoration: none;
}

.coord-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}

.coord-box {
  background: var(--surface-muted);
  border: 1px solid var(--border);
  border-radius: 8px;
  padding: 8px 10px;
  display: flex;
  flex-direction: column;
}

.coord-label {
  font-size: 11px;
  color: var(--text-tertiary);
}

.coord-val {
  font-size: 16px;
  font-weight: 700;
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.coord-val small {
  font-size: 11px;
  font-weight: 500;
  color: var(--text-secondary);
  margin-left: 2px;
}

.hint-text {
  font-size: 11px;
  color: var(--text-tertiary);
}

.joint-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.joint-row {
  display: flex;
  flex-direction: column;
}

.joint-meta {
  display: flex;
  justify-content: space-between;
  font-size: 12px;
}

.joint-name {
  color: var(--text-secondary);
}

.joint-tick {
  font-weight: 600;
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.joint-row :deep(.ant-slider) {
  margin: 4px 2px 6px;
}

@media (max-width: 1080px) {
  .sim-layout {
    grid-template-columns: 1fr;
  }
  .scene-meta {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}

@media (max-width: 640px) {
  .viewport-grid.mode-both {
    grid-template-columns: 1fr;
  }
}
</style>
