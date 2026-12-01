<template>
  <AppHeader :connected="connected" :status-text="connected ? '串口已连接' : '未连接'" />

  <main class="policy-workspace">
    <!-- 左侧边栏：腕部实时画面 + 本地模型列表 -->
    <aside class="sidebar-rail">
      <div class="rail-vision">
        <CameraPanel :index="1" title="腕部相机" compact />
      </div>

      <div class="rail-divider" />

      <div class="rail-models">
        <header class="rail-head">
          <span class="rail-label">本地策略模型</span>
          <a-tooltip title="刷新模型列表">
            <button type="button" class="rail-icon-btn" aria-label="刷新模型" @click="loadPolicies">
              <ReloadOutlined />
            </button>
          </a-tooltip>
        </header>

        <div v-if="models.length" class="model-list">
          <button
            v-for="m in models"
            :key="m.id"
            type="button"
            class="model-row"
            :class="{ active: activeModelId === m.id }"
            @click="activeModelId = m.id"
          >
            <div class="model-row-top">
              <span class="model-name">{{ m.id }}</span>
              <span class="model-type">{{ m.type.toUpperCase() }}</span>
            </div>
            <div class="model-sub">
              <span>{{ m.vision_backbone }}</span>
              <span>·</span>
              <span>{{ m.chunk_size }} 步块</span>
              <span>·</span>
              <span>{{ m.size_mb }} MB</span>
            </div>
          </button>
        </div>

        <div v-else class="rail-empty">
          未在 backend/models/ 发现模型
        </div>
      </div>
    </aside>

    <!-- 右侧纯净控制画布 -->
    <section class="policy-canvas">
      <template v-if="activeModel">
        <header class="canvas-header">
          <div class="header-identity">
            <div class="title-line">
              <h1 class="policy-title">{{ activeModel.id }}</h1>
              <span class="type-badge">{{ activeModel.type.toUpperCase() }} · CPU 推理</span>
            </div>
            <div class="meta-line">
              <span>{{ activeModel.vision_backbone }}</span>
              <span class="meta-sep">·</span>
              <span v-if="activeModel.image_shape">
                {{ activeModel.image_shape[2] }}×{{ activeModel.image_shape[1] }}
              </span>
              <span class="meta-sep">·</span>
              <span>动作块 {{ activeModel.chunk_size }} 步</span>
              <span class="meta-sep">·</span>
              <span>{{ activeModel.size_mb }} MB</span>
            </div>
          </div>

          <div class="header-actions">
            <button
              type="button"
              class="ghost-btn"
              :disabled="runner.running || !connected || resetting"
              @click="safeResetArm"
            >
              <HomeOutlined />
              <span>{{ resetting ? '归位中...' : '安全归位' }}</span>
            </button>
          </div>
        </header>

        <!-- 核心指标与一键执行 -->
        <section class="hero-strip">
          <div class="kpi-row">
            <div class="kpi-item">
              <span class="kpi-value">{{ runner.chunk_count }}</span>
              <span class="kpi-label">推理块数</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value">
                {{ runner.avg_infer_ms > 0 ? Math.round(runner.avg_infer_ms) : '—' }}
                <span v-if="runner.avg_infer_ms > 0" class="kpi-sub">ms</span>
              </span>
              <span class="kpi-label">平均推理耗时</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value">
                {{ runner.elapsed_s > 0 ? runner.elapsed_s.toFixed(1) : '0.0' }}
                <span class="kpi-sub">s</span>
              </span>
              <span class="kpi-label">本次耗时</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value" :class="{ held: runner.holding }">
                {{ runner.holding ? '已夹持' : '空爪' }}
              </span>
              <span class="kpi-label">夹爪状态</span>
            </div>
          </div>

          <div class="hero-right">
            <a-tooltip :title="!connected && !runner.running ? '请先连接机械臂串口' : ''">
              <button
                v-if="!runner.running"
                type="button"
                class="cta-btn start"
                :disabled="starting || !connected"
                @click="startPolicy"
              >
                <PlayCircleOutlined />
                <span>{{ starting ? '启动中...' : '运行 ACT 策略' }}</span>
              </button>
              <button
                v-else
                type="button"
                class="cta-btn stop"
                @click="stopPolicy"
              >
                <StopOutlined />
                <span>立即停止</span>
              </button>
            </a-tooltip>
          </div>
        </section>

        <!-- 极简参数栏 -->
        <section class="rules-bar">
          <a-tooltip title="启动前先平滑移动到标定扫描位并张开夹爪，与训练集第 0 帧分布严格对齐">
            <label class="opt-toggle">
              <a-switch size="small" v-model:checked="opts.auto_scan_start" :disabled="runner.running" />
              <span>启动前归扫描位</span>
            </label>
          </a-tooltip>

          <a-tooltip title="检测到夹爪稳定夹持物体并抬离桌面后自动结束并泄压防过热">
            <label class="opt-toggle">
              <a-switch size="small" v-model:checked="opts.stop_on_hold" :disabled="runner.running" />
              <span>抓稳自动收口</span>
            </label>
          </a-tooltip>

          <div class="param-group">
            <span class="param-label">重规划周期</span>
            <div class="seg-group">
              <button
                v-for="n in [15, 25, 40]"
                :key="n"
                type="button"
                class="seg-btn"
                :class="{ active: opts.n_action_steps === n }"
                :disabled="runner.running"
                @click="opts.n_action_steps = n"
              >
                {{ n }} 步
              </button>
            </div>
          </div>

          <div class="param-group">
            <span class="param-label">速度上限</span>
            <div class="seg-group">
              <button
                v-for="s in [0.6, 0.85, 1.0]"
                :key="s"
                type="button"
                class="seg-btn"
                :class="{ active: opts.speed_scale === s }"
                :disabled="runner.running"
                @click="opts.speed_scale = s"
              >
                {{ Math.round(s * 100) }}%
              </button>
            </div>
          </div>
        </section>

        <!-- 实时运行反馈条 -->
        <section v-if="runner.phase !== 'idle'" class="status-strip" :class="statusClass">
          <div class="status-strip-main">
            <span class="phase-dot" :class="runner.phase" />
            <span class="phase-label">{{ phaseLabel }}</span>
            <span class="status-detail">{{ runner.detail || runner.summary || runner.error }}</span>
          </div>
          <span v-if="runner.step_count > 0" class="metric-mono">
            {{ runner.step_count }} 步
          </span>
        </section>

        <!-- 6 轴实时观测 vs ACT 动作输出 -->
        <section class="telemetry-section">
          <header class="section-head">
            <h2>实时 6 轴状态与策略动作</h2>
            <span class="section-sub">J1~J5 单位：度 (°) · 夹爪：开度 (%)</span>
          </header>

          <div class="joint-grid">
            <div v-for="(label, idx) in JOINT_LABELS" :key="label" class="joint-cell">
              <span class="joint-name">{{ label }}</span>
              <div class="joint-vals">
                <span class="val-main">
                  {{ runner.last_action.length === 6 ? runner.last_action[idx].toFixed(1) : '—' }}
                  <span class="val-unit">{{ idx === 5 ? '%' : '°' }}</span>
                </span>
                <span class="val-state">
                  实测 {{ runner.last_state.length === 6 ? runner.last_state[idx].toFixed(1) : '—' }}{{ idx === 5 ? '%' : '°' }}
                </span>
              </div>
            </div>
          </div>
        </section>

        <!-- 模型说明 -->
        <section v-if="activeModel.readme" class="readme-section">
          <header class="section-head">
            <h2>模型说明</h2>
          </header>
          <pre class="readme-body">{{ activeModel.readme }}</pre>
        </section>
      </template>

      <div v-else class="empty-workspace">
        <h2>ACT 策略部署</h2>
        <p>请将训练好的 LeRobot ACT 模型目录放入 <code>backend/models/</code> 后刷新。</p>
      </div>
    </section>
  </main>
</template>

<script setup lang="ts">
import { computed, onMounted, onUnmounted, reactive, ref } from 'vue'
import { App as AntApp, Switch as ASwitch, Tooltip as ATooltip } from 'ant-design-vue'
import {
  HomeOutlined,
  PlayCircleOutlined,
  ReloadOutlined,
  StopOutlined,
} from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
import type { PolicyModelInfo, PolicyRunnerStatus, StatusResponse } from '../types'

const JOINT_LABELS = ['J1 底座', 'J2 大臂', 'J3 小臂', 'J4 腕俯仰', 'J5 腕翻转', 'J6 夹爪']

const { message } = AntApp.useApp()

const connected = ref(false)
const models = ref<PolicyModelInfo[]>([])
const activeModelId = ref<string | null>(null)
const starting = ref(false)
const resetting = ref(false)

const opts = reactive({
  auto_scan_start: true,
  stop_on_hold: true,
  n_action_steps: 25,
  speed_scale: 0.85,
  max_duration_s: 20,
})

const runner = ref<PolicyRunnerStatus>({
  running: false,
  model_id: null,
  phase: 'idle',
  detail: '',
  chunk_count: 0,
  step_count: 0,
  fps: 30,
  last_infer_ms: 0,
  avg_infer_ms: 0,
  elapsed_s: 0,
  holding: false,
  last_state: [],
  last_action: [],
  summary: '',
  error: '',
})

let pollTimer: number | null = null
let prevRunning = false

const activeModel = computed(() => models.value.find((m) => m.id === activeModelId.value) || null)

const statusClass = computed(() => {
  const p = runner.value.phase
  if (p === 'loading' || p === 'moving_scan' || p === 'running') return 'running'
  if (p === 'success') return 'success'
  if (p === 'error' || p === 'stopped' || p === 'timeout') return 'warn'
  return ''
})

const phaseLabel = computed(() => {
  const map: Record<string, string> = {
    idle: '待机',
    loading: '加载权重',
    moving_scan: '归扫描位',
    running: '30Hz 闭环运行',
    success: '已完成',
    stopped: '已停止',
    timeout: '已到时停机',
    error: '异常',
  }
  return map[runner.value.phase] || runner.value.phase
})

async function syncHardwareStatus() {
  try {
    const st = await api<StatusResponse>('/api/status')
    connected.value = Boolean(st.connected)
  } catch {
    connected.value = false
  }
}

async function loadPolicies() {
  try {
    const res = await api<{ ok: boolean; models: PolicyModelInfo[]; runner: PolicyRunnerStatus }>('/api/policies')
    models.value = res.models || []
    runner.value = res.runner
    if (!activeModelId.value && models.value.length > 0) {
      activeModelId.value = models.value[0].id
    }
  } catch (err) {
    message.error(errorMessage(err))
  }
}

async function pollStatus() {
  try {
    const res = await api<{ ok: boolean; runner: PolicyRunnerStatus }>('/api/policies/status')
    runner.value = res.runner
    if (prevRunning && !res.runner.running) {
      if (res.runner.phase === 'success') {
        message.success(res.runner.summary || 'ACT 执行完成')
      } else if (res.runner.phase === 'error') {
        message.error(res.runner.error || 'ACT 运行异常')
      }
    }
    prevRunning = Boolean(res.runner.running)
  } catch {
    // 忽略短暂抖动
  }
}

async function startPolicy() {
  if (!activeModelId.value) return
  starting.value = true
  try {
    await api(`/api/policies/${encodeURIComponent(activeModelId.value)}/start`, 'POST', {
      fps: 30,
      n_action_steps: opts.n_action_steps,
      max_duration_s: opts.max_duration_s,
      speed_scale: opts.speed_scale,
      auto_scan_start: opts.auto_scan_start,
      stop_on_hold: opts.stop_on_hold,
    })
    prevRunning = true
    await pollStatus()
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    starting.value = false
  }
}

async function stopPolicy() {
  try {
    await api('/api/policies/stop', 'POST')
    message.warning('已发送停止信号')
  } catch (err) {
    message.error(errorMessage(err))
  }
}

async function safeResetArm() {
  resetting.value = true
  try {
    const res = await api<{ ok: boolean; message?: string }>('/api/agent/reset', 'POST')
    message.success(res.message || '已安全归位')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    resetting.value = false
  }
}

onMounted(async () => {
  await Promise.all([syncHardwareStatus(), loadPolicies()])
  prevRunning = Boolean(runner.value.running)
  pollTimer = window.setInterval(() => {
    void pollStatus()
    void syncHardwareStatus()
  }, 450)
})

onUnmounted(() => {
  if (pollTimer !== null) {
    window.clearInterval(pollTimer)
    pollTimer = null
  }
})
</script>

<style scoped>
.policy-workspace {
  display: grid;
  grid-template-columns: 272px minmax(0, 1fr);
  height: calc(100vh - 56px);
  overflow: hidden;
  background: var(--bg, #ffffff);
}

.sidebar-rail {
  display: flex;
  flex-direction: column;
  border-right: 1px solid var(--border, #e5e7eb);
  background: #fafafa;
  overflow: hidden;
}

.rail-vision {
  padding: 12px 14px 10px;
}

.rail-divider {
  height: 1px;
  background: var(--border, #e5e7eb);
  margin: 0 14px;
}

.rail-models {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
  padding: 12px 10px;
  overflow: hidden;
}

.rail-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 0 6px 8px;
}

.rail-label {
  font-size: 11.5px;
  font-weight: 600;
  color: #64748b;
  letter-spacing: 0.04em;
}

.rail-icon-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 26px;
  height: 26px;
  border: none;
  border-radius: 6px;
  background: transparent;
  color: #64748b;
  cursor: pointer;
}

.rail-icon-btn:hover {
  background: rgba(15, 23, 42, 0.06);
  color: #0f172a;
}

.model-list {
  flex: 1;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.model-row {
  text-align: left;
  width: 100%;
  padding: 10px 11px;
  border: 1px solid transparent;
  border-radius: 9px;
  background: transparent;
  cursor: pointer;
  transition: background 0.15s, border-color 0.15s, box-shadow 0.15s;
}

.model-row:hover {
  background: rgba(15, 23, 42, 0.035);
}

.model-row.active {
  background: #ffffff;
  border-color: rgba(15, 23, 42, 0.1);
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.05);
}

.model-row-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.model-name {
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.model-type {
  font-size: 10.5px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: 99px;
  background: #f1f5f9;
  color: #475569;
}

.model-sub {
  margin-top: 4px;
  display: flex;
  gap: 5px;
  font-size: 11.5px;
  color: #64748b;
}

.rail-empty {
  padding: 24px 10px;
  text-align: center;
  font-size: 12px;
  color: #94a3b8;
}

.policy-canvas {
  display: flex;
  flex-direction: column;
  min-width: 0;
  height: 100%;
  overflow-y: auto;
  padding: 0 32px 36px;
}

.canvas-header {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 16px;
  padding: 20px 0 16px;
  border-bottom: 1px solid var(--border, #e5e7eb);
}

.header-identity {
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.title-line {
  display: flex;
  align-items: center;
  gap: 10px;
}

.policy-title {
  margin: 0;
  font-size: 20px;
  font-weight: 650;
  letter-spacing: -0.015em;
  color: #0f172a;
}

.type-badge {
  padding: 2px 8px;
  border-radius: 99px;
  font-size: 11px;
  font-weight: 600;
  background: #f1f5f9;
  color: #334155;
}

.meta-line {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 12.5px;
  color: #64748b;
}

.meta-sep {
  color: #cbd5e1;
}

.ghost-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 30px;
  padding: 0 10px;
  border: none;
  border-radius: 7px;
  background: transparent;
  color: #64748b;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
}

.ghost-btn:hover:not(:disabled) {
  background: rgba(15, 23, 42, 0.05);
  color: #0f172a;
}

.ghost-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.hero-strip {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 24px;
  padding: 22px 0 20px;
}

.kpi-row {
  display: flex;
  align-items: center;
  gap: 24px;
}

.kpi-item {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.kpi-value {
  font-size: 20px;
  font-weight: 650;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.02em;
}

.kpi-value.held {
  color: #059669;
}

.kpi-sub {
  font-size: 13px;
  font-weight: 500;
  color: #94a3b8;
  margin-left: 2px;
}

.kpi-label {
  font-size: 11.5px;
  color: #64748b;
}

.kpi-sep {
  width: 1px;
  height: 28px;
  background: #e5e7eb;
}

.cta-btn {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  height: 44px;
  padding: 0 24px;
  border: none;
  border-radius: 10px;
  font-size: 14px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.15s, transform 0.1s, box-shadow 0.15s;
}

.cta-btn.start {
  background: #0f172a;
  color: #ffffff;
  box-shadow: 0 2px 6px rgba(15, 23, 42, 0.16);
}

.cta-btn.start:hover:not(:disabled) {
  background: #1e293b;
  transform: translateY(-1px);
}

.cta-btn.stop {
  background: #dc2626;
  color: #ffffff;
}

.cta-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
  box-shadow: none;
  transform: none;
}

.rules-bar {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 20px;
  padding: 12px 0 14px;
  border-top: 1px solid #f1f5f9;
  border-bottom: 1px solid var(--border, #e5e7eb);
}

.opt-toggle {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  font-size: 12.5px;
  color: #475569;
  cursor: pointer;
}

.param-group {
  display: inline-flex;
  align-items: center;
  gap: 8px;
}

.param-label {
  font-size: 12px;
  color: #64748b;
}

.seg-group {
  display: inline-flex;
  padding: 2px;
  border-radius: 7px;
  background: #f1f5f9;
  gap: 2px;
}

.seg-btn {
  border: none;
  background: transparent;
  padding: 3px 9px;
  border-radius: 5px;
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
  cursor: pointer;
}

.seg-btn.active {
  background: #ffffff;
  color: #0f172a;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.08);
}

.seg-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.status-strip {
  margin-top: 14px;
  padding: 11px 14px;
  border-radius: 9px;
  border: 1px solid #e5e7eb;
  background: #f8fafc;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
}

.status-strip.running {
  background: #f0f7ff;
  border-color: #bfdbfe;
}

.status-strip.success {
  background: #f0fdf4;
  border-color: #bbf7d0;
}

.status-strip.warn {
  background: #fffbeb;
  border-color: #fde68a;
}

.status-strip-main {
  display: flex;
  align-items: center;
  gap: 9px;
  min-width: 0;
}

.phase-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: #94a3b8;
  flex-shrink: 0;
}

.phase-dot.running,
.phase-dot.loading,
.phase-dot.moving_scan {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.18);
}

.phase-dot.success {
  background: #10b981;
}

.phase-dot.error,
.phase-dot.stopped,
.phase-dot.timeout {
  background: #f59e0b;
}

.phase-label {
  font-size: 12.5px;
  font-weight: 600;
  color: #0f172a;
  flex-shrink: 0;
}

.status-detail {
  font-size: 12.5px;
  color: #475569;
}

.metric-mono {
  font-size: 12.5px;
  font-variant-numeric: tabular-nums;
  color: #475569;
}

.telemetry-section,
.readme-section {
  margin-top: 22px;
}

.section-head {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  margin-bottom: 10px;
}

.section-head h2 {
  margin: 0;
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.section-sub {
  font-size: 12px;
  color: #94a3b8;
}

.joint-grid {
  display: grid;
  grid-template-columns: repeat(6, minmax(0, 1fr));
  gap: 10px;
}

.joint-cell {
  padding: 12px 12px 10px;
  border-radius: 9px;
  border: 1px solid #e5e7eb;
  background: #fafafa;
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.joint-name {
  font-size: 11.5px;
  font-weight: 600;
  color: #64748b;
}

.joint-vals {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.val-main {
  font-size: 16px;
  font-weight: 650;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.val-unit {
  font-size: 11.5px;
  font-weight: 500;
  color: #94a3b8;
  margin-left: 1px;
}

.val-state {
  font-size: 11px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.readme-body {
  margin: 0;
  padding: 14px 16px;
  border-radius: 9px;
  border: 1px solid #e5e7eb;
  background: #fafafa;
  font-family: inherit;
  font-size: 12.5px;
  line-height: 1.7;
  color: #475569;
  white-space: pre-wrap;
}

.empty-workspace {
  margin: 80px auto 0;
  text-align: center;
  color: #64748b;
}
</style>
