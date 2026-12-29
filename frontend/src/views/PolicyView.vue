<template>
  <div class="mobile-drawer-backdrop" :class="{ 'is-open': mobileSidebarOpen }" @click="closeMobileSidebar" />

  <main class="policy-workspace">
    <!-- 左侧边栏：腕部实时画面 + 本地模型列表 -->
    <aside class="sidebar-rail mobile-drawer-rail" :class="{ 'is-open': mobileSidebarOpen }">
      <div class="mobile-drawer-head">
        <span class="mobile-drawer-title">策略模型</span>
        <button type="button" class="mobile-drawer-close" aria-label="收起侧边栏" @click="closeMobileSidebar">&times;</button>
      </div>
      <div class="rail-vision">
        <CameraPanel :index="1" title="腕部相机" compact />
      </div>

      <div class="rail-divider" />

      <div class="rail-models">
        <header class="rail-head">
          <span class="rail-label">策略模型</span>
          <div class="rail-head-actions">
            <a-tooltip title="上传 ACT 模型 (.zip)">
              <button type="button" class="rail-icon-btn" aria-label="上传模型" @click="openUploadModal">
                <PlusOutlined />
              </button>
            </a-tooltip>
            <a-tooltip title="刷新模型列表">
              <button type="button" class="rail-icon-btn" aria-label="刷新模型" @click="loadPolicies">
                <ReloadOutlined />
              </button>
            </a-tooltip>
          </div>
        </header>

        <div v-if="models.length" class="model-list">
          <button
            v-for="m in models"
            :key="m.id"
            type="button"
            class="model-row"
            :class="{ active: activeModelId === m.id }"
            @click="activeModelId = m.id; closeMobileSidebar()"
          >
            <div class="model-row-top">
              <span class="model-name">{{ m.id }}</span>
              <span v-if="runner.running && runner.model_id === m.id" class="model-live-dot" />
            </div>
            <div class="model-sub">
              <span>{{ m.size_mb }} MB</span>
              <template v-if="m.uploaded_by">
                <span>·</span>
                <span>{{ m.uploaded_by }}</span>
              </template>
            </div>
          </button>
        </div>

        <div v-else-if="policiesLoaded" class="rail-empty">
          暂无模型
        </div>
      </div>
    </aside>

    <!-- 右侧纯净无卡片策略工作台（与数采页统一视觉与排版节奏） -->
    <section class="policy-canvas">
      <div v-if="activeModel" class="canvas-inner">
        <!-- 顶部信息栏 -->
        <header class="canvas-header">
          <div class="header-identity">
            <div class="title-line">
              <h1 class="policy-title">{{ activeModel.id }}</h1>
              <span class="meta-status" :class="headerStatusClass">
                <span class="status-dot-sm" :class="headerStatusClass" />
                <span>{{ headerStatusLabel }}</span>
              </span>
            </div>
            <div class="meta-line">
              <span class="meta-chip">{{ activeModel.vision_backbone }}</span>
              <span>{{ activeModel.size_mb }} MB</span>
              <template v-if="activeModel.uploaded_by">
                <span class="meta-sep">·</span>
                <span>{{ activeModel.uploaded_by }}</span>
              </template>
              <span class="meta-sep">·</span>
              <span>{{ Math.round(opts.speed_scale * 100) }}% 速度</span>
            </div>
          </div>

          <div class="header-actions">
            <button
              v-if="activeModel.readme"
              type="button"
              class="ghost-btn"
              @click="readmeModalOpen = true"
            >
              <FileTextOutlined />
              <span>说明</span>
            </button>
            <button
              type="button"
              class="ghost-btn"
              :disabled="runner.running"
              @click="paramsModalOpen = true"
            >
              <SlidersOutlined />
              <span>参数</span>
            </button>
            <button
              type="button"
              class="ghost-btn"
              :disabled="runner.running || !connected || resetting"
              @click="safeResetArm"
            >
              <HomeOutlined />
              <span>{{ resetting ? '归位中' : '归位' }}</span>
            </button>
            <a-popconfirm
              v-if="canDeleteActiveModel"
              title="确认彻底删除该模型？"
              ok-text="删除"
              cancel-text="取消"
              ok-type="danger"
              @confirm="removeActiveModel"
            >
              <button
                type="button"
                class="ghost-btn danger"
                :disabled="runner.running"
              >
                <DeleteOutlined />
                <span>删除</span>
              </button>
            </a-popconfirm>
          </div>
        </header>

        <!-- 核心统计与运行按钮 -->
        <section class="hero-strip">
          <div class="kpi-row">
            <div class="kpi-item">
              <span class="kpi-value"><NumberFlow :value="activeRunner.chunk_count" /></span>
              <span class="kpi-label">推理块数</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value">
                <NumberFlow v-if="activeRunner.avg_infer_ms > 0" :value="Math.round(activeRunner.avg_infer_ms)" /><template v-else>—</template><span v-if="activeRunner.avg_infer_ms > 0" class="kpi-sub">ms</span>
              </span>
              <span class="kpi-label">推理耗时</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value">
                <NumberFlow :value="activeRunner.elapsed_s > 0 ? activeRunner.elapsed_s : 0" :format="{ minimumFractionDigits: 1, maximumFractionDigits: 1 }" /><span class="kpi-sub">s</span>
              </span>
              <span class="kpi-label">本次时长</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value" :class="{ held: activeRunner.holding }">
                {{ activeRunner.holding ? '已夹持' : '空爪' }}
              </span>
              <span class="kpi-label">夹爪状态</span>
            </div>
          </div>

          <div class="hero-right">
            <a-tooltip
              :title="
                otherPolicyRunning
                  ? `策略 ${runner.model_id} 正在运行中`
                  : (!connected && !activeRunner.running ? '请先在顶栏或主页连接机械臂串口' : '')
              "
            >
              <button
                v-if="!activeRunner.running"
                type="button"
                class="cta-btn start"
                :disabled="starting || !connected || otherPolicyRunning"
                @click="startPolicy"
              >
                <PlayCircleOutlined />
                <span>{{ starting ? '启动中...' : '运行策略' }}</span>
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

        <!-- 紧凑实时状态条（仅展示当前选中策略自身的运行结果） -->
        <section v-if="activeRunner.phase !== 'idle'" class="status-strip" :class="statusClass">
          <div class="status-strip-main">
            <span class="phase-dot" :class="activeRunner.phase" />
            <span class="phase-label">{{ phaseLabel }}</span>
            <span v-if="activeRunner.phase === 'error' && activeRunner.error" class="status-detail">{{ activeRunner.error }}</span>
          </div>
          <div class="status-strip-metrics">
            <span v-if="activeRunner.step_count > 0" class="metric-mono">{{ activeRunner.step_count }} 步</span>
          </div>
        </section>

        <!-- 6 轴实时动作表格（与数采页 episodes-table 同款结构与视觉） -->
        <section class="joints-section">
          <header class="joints-head">
            <div class="joints-title-group">
              <h2>关节实时轨迹</h2>
              <span class="count-chip">6 轴</span>
            </div>
          </header>

          <div class="joints-table">
            <div class="jt-row jt-header">
              <span>关节</span>
              <span>目标</span>
              <span>实测</span>
              <span>偏差</span>
              <span>行程</span>
            </div>

            <div v-for="(j, idx) in JOINT_META" :key="j.code" class="jt-row jt-body-row">
              <span class="jt-name-cell">
                <span class="joint-code">{{ j.code }}</span>
                <span class="joint-name">{{ j.name }}</span>
              </span>
              <span class="jt-mono">
                <strong>{{ activeRunner.last_action.length === 6 ? `${activeRunner.last_action[idx].toFixed(1)}${idx === 5 ? '%' : '°'}` : '—' }}</strong>
              </span>
              <span class="jt-mono">
                {{ activeRunner.last_state.length === 6 ? `${activeRunner.last_state[idx].toFixed(1)}${idx === 5 ? '%' : '°'}` : '—' }}
              </span>
              <span class="jt-mono jt-delta" :class="jointDeltaClass(idx)">
                {{ jointDeltaText(idx) }}
              </span>
              <div class="jt-gauge-cell">
                <div class="joint-bar-track">
                  <span v-if="idx < 5" class="joint-bar-zero" />
                  <div
                    class="joint-bar-fill"
                    :class="{ active: activeRunner.running }"
                    :style="{ width: `${jointActualPct(idx)}%` }"
                  />
                  <span
                    v-if="activeRunner.last_action.length === 6"
                    class="joint-bar-target"
                    :style="{ left: `${jointTargetPct(idx)}%` }"
                  />
                </div>
              </div>
            </div>
          </div>
        </section>
      </div>

      <div v-else-if="policiesLoaded" class="empty-workspace">
        <h2>ACT 策略部署</h2>
        <button type="button" class="cta-btn start empty-upload-btn" @click="openUploadModal">
          <CloudUploadOutlined />
          <span>上传模型 (.zip)</span>
        </button>
      </div>
    </section>

    <!-- 运行参数弹窗（对标数采页「配置」弹窗） -->
    <a-modal
      v-model:open="paramsModalOpen"
      title="运行参数"
      :footer="null"
      width="400px"
    >
      <div class="params-modal-body">
        <label class="param-modal-row">
          <span>启动前归扫描位</span>
          <a-switch size="small" v-model:checked="opts.auto_scan_start" :disabled="runner.running" />
        </label>
        <label class="param-modal-row">
          <span>抓稳自动收口</span>
          <a-switch size="small" v-model:checked="opts.stop_on_hold" :disabled="runner.running" />
        </label>
        <div class="param-modal-divider" />
        <div class="param-modal-row">
          <span>重规划步数</span>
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
        <div class="param-modal-row">
          <span>运行速度</span>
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
      </div>
    </a-modal>

    <!-- 模型说明弹窗 -->
    <a-modal
      v-model:open="readmeModalOpen"
      :title="activeModel ? `${activeModel.id} · 说明` : '模型说明'"
      :footer="null"
      width="540px"
    >
      <pre class="readme-modal-body">{{ activeModel?.readme }}</pre>
    </a-modal>

    <!-- 上传策略模型弹窗 -->
    <a-modal
      v-model:open="uploadOpen"
      title="上传 ACT 策略模型 (.zip)"
      :confirm-loading="uploading"
      :mask-closable="!uploading"
      ok-text="上传至云端 OSS"
      cancel-text="取消"
      @ok="submitUpload"
    >
      <div class="upload-modal-body">
        <label class="zip-dropzone" :class="{ selected: Boolean(uploadFile) }">
          <input
            ref="fileInputRef"
            type="file"
            accept=".zip"
            class="zip-hidden-input"
            @change="onFilePicked"
          />
          <CloudUploadOutlined class="dropzone-icon" />
          <div v-if="uploadFile" class="dropzone-selected">
            <strong>{{ uploadFile.name }}</strong>
            <span>{{ (uploadFile.size / (1024 * 1024)).toFixed(1) }} MB · 点击重新选择</span>
          </div>
          <div v-else class="dropzone-placeholder">
            <strong>点击选择 .zip 模型压缩包</strong>
            <span>需包含 config.json 与 model.safetensors（LeRobot ACT 导出包）</span>
          </div>
        </label>

        <div class="upload-field">
          <label class="upload-label">模型标识（可选，默认取压缩包名）</label>
          <a-input
            v-model:value="uploadModelId"
            placeholder="例如 tennis_pick_act_v2"
            :disabled="uploading"
          />
        </div>
      </div>
    </a-modal>
  </main>
</template>

<script setup lang="ts">
import NumberFlow from '@number-flow/vue'
import { computed, onMounted, reactive, ref } from 'vue'
import { useRouter } from 'vue-router'
import {
  App as AntApp,
  Input as AInput,
  Modal as AModal,
  Popconfirm as APopconfirm,
  Switch as ASwitch,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  CloudUploadOutlined,
  DeleteOutlined,
  FileTextOutlined,
  HomeOutlined,
  PlayCircleOutlined,
  PlusOutlined,
  ReloadOutlined,
  SlidersOutlined,
  StopOutlined,
} from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import CameraPanel from '../components/CameraPanel.vue'
import { useAuth } from '../composables/useAuth'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useMobileSidebar } from '../composables/useMobileSidebar'
import { useSmartPoll } from '../composables/useSmartPoll'
import type { PolicyModelInfo, PolicyRunnerStatus } from '../types'

const JOINT_META = [
  { code: 'J1', name: '底座' },
  { code: 'J2', name: '大臂' },
  { code: 'J3', name: '小臂' },
  { code: 'J4', name: '腕俯仰' },
  { code: 'J5', name: '腕翻转' },
  { code: 'J6', name: '夹爪' },
] as const

function jointValToPct(idx: number, val: number | undefined): number {
  if (typeof val !== 'number' || !Number.isFinite(val)) return 0
  if (idx === 5) return Math.max(0, Math.min(100, val))
  return Math.max(0, Math.min(100, ((val + 150) / 300) * 100))
}

function jointActualPct(idx: number): number {
  return jointValToPct(idx, activeRunner.value.last_state[idx])
}

function jointTargetPct(idx: number): number {
  return jointValToPct(idx, activeRunner.value.last_action[idx])
}

function jointDeltaText(idx: number): string {
  if (activeRunner.value.last_action.length !== 6 || activeRunner.value.last_state.length !== 6) return '—'
  const diff = activeRunner.value.last_action[idx] - activeRunner.value.last_state[idx]
  const sign = diff > 0.05 ? '+' : ''
  return `${sign}${diff.toFixed(1)}${idx === 5 ? '%' : '°'}`
}

function jointDeltaClass(idx: number): string {
  if (activeRunner.value.last_action.length !== 6 || activeRunner.value.last_state.length !== 6) return ''
  const abs = Math.abs(activeRunner.value.last_action[idx] - activeRunner.value.last_state[idx])
  return abs >= (idx === 5 ? 10 : 8) ? 'warn' : ''
}

const { message, modal } = AntApp.useApp()
const router = useRouter()
const { user: authUser } = useAuth()
const { liveConnected: connected, refreshSharedRobotStatus } = useRobotStatus()
const { mobileSidebarOpen, closeMobileSidebar } = useMobileSidebar()

const models = ref<PolicyModelInfo[]>([])
const policiesLoaded = ref(false)
const activeModelId = ref<string | null>(null)
const starting = ref(false)
const resetting = ref(false)
const paramsModalOpen = ref(false)
const readmeModalOpen = ref(false)
const uploadOpen = ref(false)
const uploading = ref(false)
const uploadFile = ref<File | null>(null)
const uploadModelId = ref('')
const fileInputRef = ref<HTMLInputElement | null>(null)

const opts = reactive({
  auto_scan_start: true,
  stop_on_hold: true,
  n_action_steps: 25,
  speed_scale: 0.85,
  max_duration_s: 20,
})

const IDLE_RUNNER: PolicyRunnerStatus = {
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
}

const runner = ref<PolicyRunnerStatus>({ ...IDLE_RUNNER })

let prevRunning = false

const activeModel = computed(() => models.value.find((m) => m.id === activeModelId.value) || null)

/** 仅当后端 runner 的 model_id 与当前选中策略一致时才展示其运行态/指标，避免跨策略串显 */
const activeRunner = computed<PolicyRunnerStatus>(() => {
  if (runner.value.model_id && activeModelId.value && runner.value.model_id === activeModelId.value) {
    return runner.value
  }
  return IDLE_RUNNER
})

const otherPolicyRunning = computed(() =>
  Boolean(runner.value.running && runner.value.model_id && runner.value.model_id !== activeModelId.value)
)

const canDeleteActiveModel = computed(() => {
  const m = activeModel.value
  if (!m) return false
  if (typeof m.can_delete === 'boolean') return m.can_delete
  if (authUser.value?.is_admin) return true
  return Boolean(m.user_id && authUser.value?.id && m.user_id === authUser.value.id)
})

const statusClass = computed(() => {
  const p = activeRunner.value.phase
  if (p === 'loading' || p === 'moving_scan' || p === 'running') return 'running'
  if (p === 'success') return 'success'
  if (p === 'error' || p === 'stopped' || p === 'timeout') return 'warn'
  return ''
})

const phaseLabel = computed(() => {
  const map: Record<string, string> = {
    idle: '待机',
    loading: '加载中',
    moving_scan: '归位中',
    running: '运行中',
    success: '已完成',
    stopped: '已停止',
    timeout: '已超时',
    error: '异常',
  }
  return map[activeRunner.value.phase] || activeRunner.value.phase
})

const headerStatusClass = computed(() => {
  if (activeRunner.value.running) return 'running'
  if (activeRunner.value.phase === 'error') return 'warn'
  return connected.value ? 'ok' : 'idle'
})

const headerStatusLabel = computed(() => {
  if (activeRunner.value.running) return phaseLabel.value
  if (activeRunner.value.phase === 'success') return '已完成'
  if (activeRunner.value.phase === 'error') return '异常'
  return connected.value ? '已就绪' : '未连机'
})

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
  } finally {
    policiesLoaded.value = true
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
    statusPoller.kick(false)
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
    statusPoller.kick(true)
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
    const detail = errorMessage(err)
    if (detail.includes('初始位姿')) {
      modal.confirm({
        title: '尚未示教初始位姿',
        content: detail,
        okText: '前往主页示教',
        cancelText: '稍后再说',
        onOk() {
          void router.push('/')
        },
      })
    } else {
      message.error(detail)
    }
  } finally {
    resetting.value = false
  }
}

function openUploadModal() {
  uploadFile.value = null
  uploadModelId.value = ''
  if (fileInputRef.value) fileInputRef.value.value = ''
  uploadOpen.value = true
}

function onFilePicked(e: Event) {
  const input = e.target as HTMLInputElement
  const f = input.files?.[0] || null
  uploadFile.value = f
  if (f && !uploadModelId.value.trim()) {
    uploadModelId.value = f.name.replace(/\.zip$/i, '').replace(/[^a-zA-Z0-9_.-]+/g, '_')
  }
}

async function submitUpload() {
  if (!uploadFile.value) {
    message.warning('请先选择 .zip 模型压缩包')
    return
  }
  uploading.value = true
  try {
    const fd = new FormData()
    fd.append('file', uploadFile.value)
    if (uploadModelId.value.trim()) {
      fd.append('model_id', uploadModelId.value.trim())
    }
    const resp = await fetch('/api/policies/upload', { method: 'POST', body: fd })
    const data = await resp.json().catch(() => ({}))
    if (!resp.ok) {
      throw new Error(typeof data.detail === 'string' ? data.detail : `HTTP ${resp.status}`)
    }
    message.success(`模型 ${data.model?.id || ''} 已上传至云端 OSS`)
    uploadOpen.value = false
    await loadPolicies()
    if (data.model?.id) activeModelId.value = data.model.id
  } catch (err) {
    message.error(`上传失败：${errorMessage(err)}`)
  } finally {
    uploading.value = false
  }
}

async function removeActiveModel() {
  if (!activeModelId.value) return
  const targetId = activeModelId.value
  try {
    await api(`/api/policies/${encodeURIComponent(targetId)}`, 'DELETE')
    message.success(`已删除模型 ${targetId}`)
    activeModelId.value = null
    await loadPolicies()
  } catch (err) {
    message.error(`删除失败：${errorMessage(err)}`)
  }
}

const statusPoller = useSmartPoll(pollStatus, {
  getIntervalMs: () => (runner.value.running || starting.value ? 450 : 2500),
})

onMounted(async () => {
  await Promise.all([refreshSharedRobotStatus(false), loadPolicies()])
  prevRunning = Boolean(runner.value.running)
  statusPoller.start(false)
})
</script>

<style scoped>
.policy-workspace {
  display: grid;
  grid-template-columns: var(--sidebar-rail-width, 288px) minmax(0, 1fr);
  height: calc(100vh - var(--header-height, 58px));
  overflow: hidden;
  background: #ffffff;
}

.sidebar-rail {
  display: flex;
  flex-direction: column;
  min-height: 0;
  border-right: 1px solid var(--sidebar-rail-border, rgba(15, 23, 42, 0.065));
  background: var(--sidebar-rail-bg, #f8f9fb);
  overflow: hidden;
}

.rail-vision {
  padding: 14px 16px 12px;
  flex-shrink: 0;
}

.rail-divider {
  height: 1px;
  background: var(--sidebar-rail-border, rgba(15, 23, 42, 0.065));
  margin: 0 16px;
  flex-shrink: 0;
}

.rail-models {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
  padding: 12px 10px 8px;
  overflow: hidden;
}

.rail-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 0 6px 8px;
}

.rail-label {
  font-size: 12px;
  font-weight: 600;
  color: #64748b;
  letter-spacing: 0.02em;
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

.model-live-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.16);
  flex-shrink: 0;
}

.model-sub {
  margin-top: 3px;
  display: flex;
  gap: 5px;
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.rail-empty {
  padding: 24px 10px;
  text-align: center;
  font-size: 12px;
  color: #94a3b8;
}

/* 右侧居中画布 */
.policy-canvas {
  min-width: 0;
  height: 100%;
  overflow-y: auto;
  padding: 0 36px 40px;
}

.canvas-inner {
  max-width: 960px;
  width: 100%;
  margin: 0 auto;
  display: flex;
  flex-direction: column;
}

.canvas-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  padding: 24px 0 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.07);
}

.header-identity {
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.title-line {
  display: flex;
  align-items: center;
  gap: 8px;
}

.policy-title {
  margin: 0;
  font-size: 21px;
  font-weight: 650;
  letter-spacing: -0.02em;
  color: #0f172a;
}

.meta-status {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 12.5px;
  font-weight: 500;
  color: #64748b;
}

.meta-status.ok {
  color: #059669;
}

.meta-status.running {
  color: #2563eb;
}

.meta-status.warn {
  color: #b45309;
}

.status-dot-sm {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #94a3b8;
}

.status-dot-sm.ok {
  background: #10b981;
}

.status-dot-sm.running {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.16);
}

.status-dot-sm.warn {
  background: #f59e0b;
}

.meta-line {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 7px;
  font-size: 12.5px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.meta-chip {
  font-size: 11px;
  font-weight: 600;
  color: #475569;
  background: #f1f5f9;
  padding: 1px 7px;
  border-radius: 6px;
}

.meta-sep {
  color: #cbd5e1;
}

.header-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.ghost-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  height: 32px;
  padding: 0 12px;
  border: 1px solid rgba(15, 23, 42, 0.1);
  border-radius: 8px;
  background: #ffffff;
  color: #334155;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  transition: background 0.15s, border-color 0.15s, color 0.15s, transform 0.12s;
}

.ghost-btn:hover:not(:disabled) {
  background: #f8fafc;
  border-color: rgba(15, 23, 42, 0.22);
  color: #0f172a;
}

.ghost-btn:not(:disabled):active {
  transform: scale(0.97);
}

.ghost-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
}

/* 核心执行带 */
.hero-strip {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 24px;
  padding: 24px 0 22px;
}

.kpi-row {
  display: flex;
  align-items: center;
  gap: 26px;
}

.kpi-item {
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.kpi-value {
  font-size: 22px;
  font-weight: 650;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.025em;
  line-height: 1.15;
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
  height: 30px;
  background: rgba(15, 23, 42, 0.08);
}

.cta-btn {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  height: 42px;
  padding: 0 22px;
  border: none;
  border-radius: 10px;
  font-size: 14px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.15s, transform 0.12s, box-shadow 0.15s;
}

.cta-btn.start {
  background: #0f172a;
  color: #ffffff;
  box-shadow: 0 2px 6px rgba(15, 23, 42, 0.16);
}

.cta-btn.start:hover:not(:disabled) {
  background: #1e293b;
  transform: translateY(-1px);
  box-shadow: 0 4px 10px rgba(15, 23, 42, 0.2);
}

.cta-btn.stop {
  background: #dc2626;
  color: #ffffff;
  box-shadow: 0 2px 6px rgba(220, 38, 38, 0.22);
}

.cta-btn.stop:hover {
  background: #b91c1c;
}

.cta-btn:not(:disabled):active {
  transform: scale(0.97);
}

.cta-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
  box-shadow: none;
  transform: none;
}

/* 紧凑状态条（对标数采页 status-strip） */
.status-strip {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 10px 14px;
  border-radius: 10px;
  border: 1px solid rgba(15, 23, 42, 0.08);
  background: #f8fafc;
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
  width: 7px;
  height: 7px;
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
  color: #b91c1c;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.status-strip-metrics {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 12.5px;
  color: #475569;
  flex-shrink: 0;
}

.metric-mono {
  font-variant-numeric: tabular-nums;
}

/* 关节实时轨迹表（对标数采页 episodes-table） */
.joints-section {
  margin-top: 26px;
}

.joints-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  margin-bottom: 10px;
}

.joints-title-group {
  display: flex;
  align-items: center;
  gap: 8px;
}

.joints-head h2 {
  margin: 0;
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.count-chip {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  min-width: 22px;
  height: 19px;
  padding: 0 7px;
  border-radius: 99px;
  background: #f1f5f9;
  color: #475569;
  font-size: 11.5px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
}

.joints-table {
  border: 1px solid rgba(15, 23, 42, 0.08);
  border-radius: 11px;
  overflow: hidden;
  background: #ffffff;
}

.jt-row {
  display: grid;
  grid-template-columns: minmax(112px, 1fr) minmax(88px, 0.85fr) minmax(88px, 0.85fr) minmax(82px, 0.8fr) minmax(160px, 1.8fr);
  align-items: center;
  gap: 12px;
  padding: 11px 14px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.055);
  font-size: 13px;
}

.jt-row:last-child {
  border-bottom: none;
}

.jt-header {
  background: #fafafa;
  font-size: 11.5px;
  font-weight: 600;
  color: #64748b;
  border-bottom: 1px solid rgba(15, 23, 42, 0.075);
  padding: 9px 14px;
}

.jt-body-row {
  transition: background 0.12s;
}

.jt-body-row:hover {
  background: #f8fafc;
}

.jt-name-cell {
  display: inline-flex;
  align-items: center;
  gap: 7px;
}

.joint-code {
  font-size: 11px;
  font-weight: 650;
  color: #475569;
  background: #f1f5f9;
  padding: 1px 6px;
  border-radius: 5px;
  font-variant-numeric: tabular-nums;
}

.joint-name {
  font-size: 13px;
  font-weight: 500;
  color: #0f172a;
}

.jt-mono {
  font-variant-numeric: tabular-nums;
  color: #334155;
}

.jt-mono strong {
  font-weight: 600;
  color: #0f172a;
}

.jt-delta {
  color: #64748b;
}

.jt-delta.warn {
  color: #b45309;
  font-weight: 500;
}

.jt-gauge-cell {
  display: flex;
  align-items: center;
}

.joint-bar-track {
  position: relative;
  width: 100%;
  height: 5px;
  border-radius: 99px;
  background: rgba(15, 23, 42, 0.075);
}

.joint-bar-zero {
  position: absolute;
  left: 50%;
  top: -2px;
  bottom: -2px;
  width: 1px;
  background: rgba(15, 23, 42, 0.18);
  pointer-events: none;
}

.joint-bar-fill {
  height: 100%;
  border-radius: 99px;
  background: #94a3b8;
  transition: width 0.14s ease, background-color 0.16s ease;
}

.joint-bar-fill.active {
  background: #0f172a;
}

.joint-bar-target {
  position: absolute;
  top: 50%;
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: #0f172a;
  border: 1.5px solid #ffffff;
  box-shadow: 0 0 0 1px rgba(15, 23, 42, 0.22);
  transform: translate(-50%, -50%);
  transition: left 0.14s ease;
}

/* 参数配置弹窗 */
.params-modal-body {
  display: flex;
  flex-direction: column;
  gap: 14px;
  padding-top: 6px;
}

.param-modal-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  font-size: 13.5px;
  color: #0f172a;
}

.param-modal-divider {
  height: 1px;
  background: rgba(15, 23, 42, 0.07);
}

.seg-group {
  display: inline-flex;
  padding: 2px;
  border-radius: 7px;
  background: rgba(15, 23, 42, 0.055);
  gap: 2px;
}

.seg-btn {
  border: none;
  background: transparent;
  padding: 4px 10px;
  border-radius: 5px;
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
  cursor: pointer;
  transition: background 0.14s, color 0.14s, box-shadow 0.14s;
}

.seg-btn.active {
  background: #ffffff;
  color: #0f172a;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.08);
}

.seg-btn:disabled {
  opacity: 0.48;
  cursor: not-allowed;
}

.readme-modal-body {
  margin: 0;
  padding: 12px 14px;
  border-radius: 9px;
  background: #f8fafc;
  font-family: inherit;
  font-size: 12.5px;
  line-height: 1.7;
  color: #334155;
  white-space: pre-wrap;
  max-height: 60vh;
  overflow-y: auto;
}

.empty-workspace {
  margin: 96px auto 0;
  text-align: center;
  color: #64748b;
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 10px;
}

.empty-upload-btn {
  margin-top: 8px;
}

.rail-head-actions {
  display: flex;
  align-items: center;
  gap: 2px;
}

.ghost-btn.danger:hover:not(:disabled) {
  color: #dc2626;
  border-color: rgba(220, 38, 38, 0.25);
  background: #fef2f2;
}

.upload-modal-body {
  display: flex;
  flex-direction: column;
  gap: 14px;
  padding-top: 4px;
}

.zip-dropzone {
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 8px;
  padding: 24px 16px;
  border-radius: 12px;
  border: 1.5px dashed rgba(15, 23, 42, 0.16);
  background: #f8fafc;
  cursor: pointer;
  text-align: center;
  transition: border-color 0.16s ease, background-color 0.16s ease;
}

.zip-dropzone:hover,
.zip-dropzone.selected {
  border-color: #0f172a;
  background: #f1f5f9;
}

.zip-hidden-input {
  display: none;
}

.dropzone-icon {
  font-size: 26px;
  color: #0f172a;
}

.dropzone-selected,
.dropzone-placeholder {
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.dropzone-selected strong,
.dropzone-placeholder strong {
  font-size: 13.5px;
  color: #0f172a;
}

.dropzone-selected span,
.dropzone-placeholder span {
  font-size: 12px;
  color: #64748b;
}

.upload-field {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.upload-label {
  font-size: 12.5px;
  font-weight: 500;
  color: #475569;
}

@media (max-width: 900px) {
  .policy-workspace {
    grid-template-columns: minmax(0, 1fr);
    height: auto;
    min-height: calc(100dvh - 92px);
    overflow: visible;
  }
  .policy-canvas {
    height: auto;
    overflow: visible;
    padding: 0 14px 28px;
  }
  .canvas-header {
    flex-direction: column;
    align-items: flex-start;
    gap: 10px;
    padding: 16px 0 14px;
  }
  .title-line,
  .meta-line {
    flex-wrap: wrap;
  }
  .spec-pill {
    white-space: nowrap;
  }
  .header-actions {
    width: 100%;
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
  }
  .ghost-btn {
    white-space: nowrap;
  }
  .hero-strip {
    flex-direction: column;
    align-items: stretch;
    gap: 14px;
    padding: 16px 0;
  }
  .kpi-row {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 12px 16px;
  }
  .kpi-sep {
    display: none;
  }
  .kpi-value,
  .kpi-label {
    white-space: nowrap;
  }
  .cta-btn {
    width: 100%;
    justify-content: center;
  }
  .joints-table {
    overflow-x: auto;
    -webkit-overflow-scrolling: touch;
  }
  .jt-row {
    min-width: 560px;
  }
}
</style>
