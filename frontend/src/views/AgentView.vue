<template>
  <AppHeader :connected="connected" :status-text="connected ? '串口已连接' : '未连接'">
    <a-button size="small" :disabled="!connected || busy" :loading="resetting" @click="safeResetArm">
      安全归位
    </a-button>
  </AppHeader>

  <main class="page agent-page">
    <div class="agent-layout">
      <!-- 左栏（吸顶硬件工作坞）：腕部实时画面 + 末端遥测与点动 -->
      <aside class="left-col">
        <section class="surface vision-surface">
          <div v-if="dryRun" class="sim-stage">
            <header class="vision-head">
              <span class="vision-title">
                <span class="live-dot sim" />
                腕部仿真相机
              </span>
              <a-tooltip title="打开物理工作台">
                <RouterLink to="/sim" class="subtle-link">工作台</RouterLink>
              </a-tooltip>
            </header>
            <div class="sim-cam-frame">
              <img :src="'/api/sim/stream?camera=wrist'" alt="MuJoCo 腕部仿真相机" class="sim-cam-img">
            </div>
          </div>
          <CameraPanel v-else :index="1" title="腕部相机" compact />
        </section>

        <section class="surface telemetry-surface">
          <header class="surface-head">
            <span class="surface-title">末端状态</span>
            <div class="head-right">
              <span class="gripper-pill" :class="{ holding }">
                {{ holding ? '持物' : `开度 ${Math.round(gripperPct)}%` }}
              </span>
              <a-tooltip :title="showManualJog ? '收起手动微调' : '展开手动微调'">
                <a-button
                  size="small"
                  type="text"
                  shape="circle"
                  class="icon-action"
                  :class="{ active: showManualJog }"
                  @click="showManualJog = !showManualJog"
                >
                  <template #icon><ControlOutlined /></template>
                </a-button>
              </a-tooltip>
            </div>
          </header>

          <div class="metric-strip">
            <div class="metric-cell">
              <span class="metric-k">X</span>
              <span class="metric-v">{{ cartesian.x }}<small>mm</small></span>
            </div>
            <div class="metric-cell">
              <span class="metric-k">Y</span>
              <span class="metric-v">{{ cartesian.y }}<small>mm</small></span>
            </div>
            <div class="metric-cell">
              <span class="metric-k">Z</span>
              <span class="metric-v">{{ cartesian.z }}<small>mm</small></span>
            </div>
            <div class="metric-cell">
              <span class="metric-k">Pitch</span>
              <span class="metric-v">{{ posePitch }}<small>°</small></span>
            </div>
          </div>

          <ManualJogDrawer
            v-if="showManualJog"
            :disabled="!connected"
            :busy="busy"
            :active-action="jogAction"
            :execute-action="manualMove"
          />
        </section>
      </aside>

      <!-- 右栏：指令台 + 执行轨迹 + 历史记录 -->
      <section class="right-col">
        <!-- 指令下发台 -->
        <section class="surface composer-surface">
          <div class="composer-meta">
            <div class="meta-pills">
              <RouterLink to="/calibration" class="meta-pill" :class="handeyeCalibrated ? 'ok' : 'warn'">
                <span class="pill-dot" />
                <template v-if="handeyeCalibrated">
                  已标定 · Z {{ handeyeSurfaceZ }}mm
                </template>
                <template v-else>未手眼标定</template>
              </RouterLink>

              <RouterLink to="/settings?tab=llm" class="meta-pill" :class="llmReady ? 'neutral' : 'warn'">
                <span class="pill-dot" />
                {{ llmReady ? (llmModel || '模型就绪') : '未配置模型' }}
              </RouterLink>
            </div>

            <label class="sim-switch">
              <span>仿真</span>
              <a-switch v-model:checked="dryRun" size="small" :disabled="loopRunning" />
            </label>
          </div>

          <div class="composer-input-row">
            <a-textarea
              v-model:value="instruction"
              :auto-size="{ minRows: 2, maxRows: 4 }"
              :bordered="false"
              :disabled="loopRunning"
              placeholder="输入视觉抓取指令，例如：把桌上的小球放到杯子里（Ctrl + Enter 执行）"
              class="composer-textarea"
              @keydown.ctrl.enter.prevent="onHotkeyRun"
              @keydown.meta.enter.prevent="onHotkeyRun"
            />
            <div class="composer-cta">
              <a-tooltip v-if="loopRunning" title="急停中断当前任务">
                <a-button danger type="primary" shape="circle" size="large" @click="emergencyStop">
                  <template #icon><PauseOutlined /></template>
                </a-button>
              </a-tooltip>
              <a-tooltip v-else :title="dryRun ? '启动仿真闭环 (Ctrl+Enter)' : '开始执行 (Ctrl+Enter)'">
                <a-button
                  type="primary"
                  shape="circle"
                  size="large"
                  class="run-btn"
                  :disabled="!instruction.trim() || !llmReady || (!connected && !dryRun)"
                  @click="startClosedLoop"
                >
                  <template #icon><ThunderboltFilled /></template>
                </a-button>
              </a-tooltip>
            </div>
          </div>
        </section>

        <!-- 执行轨迹流 -->
        <section v-if="displayedStatus.status !== 'idle'" class="surface stream-surface">
          <header class="stream-head">
            <div class="stream-title-group">
              <span class="surface-title">{{ historyView ? '历史回放' : '执行轨迹' }}</span>
              <span class="status-chip" :class="displayedStatus.status">
                <span class="chip-dot" />
                {{ statusLabel(displayedStatus.status) }}
              </span>
              <span v-if="displayedStatus.dry_run" class="mode-chip">仿真</span>
            </div>

            <div class="stream-stats">
              <span>{{ displayedStatus.step_count }} 步</span>
              <template v-if="!historyView">
                <span class="stat-sep">·</span>
                <span>运动 {{ displayedStatus.motion_s }}s</span>
                <span class="stat-sep">·</span>
                <span>总计 {{ displayedStatus.elapsed_s }}s</span>
              </template>
              <a-tooltip v-if="historyView" title="返回实时视图">
                <a-button size="small" type="text" shape="circle" @click="historyView = null">
                  <template #icon><CloseOutlined /></template>
                </a-button>
              </a-tooltip>
            </div>
          </header>

          <div
            v-if="displayedStatus.summary || displayedStatus.error"
            class="summary-banner"
            :class="displayedStatus.status"
          >
            {{ displayedStatus.summary || displayedStatus.error }}
          </div>

          <div v-if="displayedStatus.steps.length === 0 && displayedStatus.running" class="waiting-step">
            正在采集腕部实拍画面并等待大模型首轮决策...
          </div>

          <div v-else class="step-stream">
            <article
              v-for="s in displayedStatus.steps"
              :key="s.step"
              class="step-item"
              :class="{ 'is-failed': Boolean(failureBadge(s)) }"
            >
              <div class="step-rail">
                <span class="step-index" :class="stepDotClass(s)">
                  {{ String(s.step).padStart(2, '0') }}
                </span>
                <span class="rail-line" />
              </div>

              <div class="step-content">
                <div class="step-top">
                  <div class="step-ident">
                    <span class="step-action">{{ toolTitle(s.tool) }}</span>
                    <span class="step-tool-code">{{ s.tool }}</span>
                    <span v-if="s.holding" class="badge ok">已夹住</span>
                    <span v-if="s.result && s.result.placed" class="badge placed">已放置</span>
                    <a-tooltip v-if="failureBadge(s)" :title="failureBadge(s)!.tip">
                      <span class="badge err">{{ failureBadge(s)!.label }}</span>
                    </a-tooltip>
                    <span v-if="mismatchVal(s.result) > 5" class="badge warn">
                      偏差 {{ mismatchVal(s.result) }}mm
                    </span>
                  </div>

                  <div class="step-timing">
                    <span>{{ formatLatency(s.latency_ms) }}</span>
                    <template v-if="s.move_s !== undefined">
                      <span class="stat-sep">/</span>
                      <span>{{ s.move_s }}s</span>
                    </template>
                    <a-tooltip v-if="formatArgs(s.args)" title="展开 / 收起调用参数">
                      <button
                        type="button"
                        class="args-btn"
                        :class="{ open: expandedArgs[s.step] }"
                        @click="toggleArgs(s.step)"
                      >
                        <CodeOutlined />
                      </button>
                    </a-tooltip>
                  </div>
                </div>

                <p class="step-reason" :class="{ expanded: expandedThoughts[s.step] }">
                  {{ stepReason(s) }}
                </p>
                <button
                  v-if="thoughtNeedsToggle(stepReason(s))"
                  type="button"
                  class="text-toggle"
                  @click="toggleThought(s.step)"
                >
                  {{ expandedThoughts[s.step] ? '收起' : '全文' }}
                </button>

                <code v-if="expandedArgs[s.step] && formatArgs(s.args)" class="args-drawer">
                  {{ formatArgs(s.args) }}
                </code>

                <div v-if="stepFailureDetail(s)" class="step-error-box">
                  {{ stepFailureDetail(s) }}
                </div>

                <div class="step-foot">
                  <span>({{ s.xyz.x }}, {{ s.xyz.y }}, {{ s.xyz.z }}) mm</span>
                  <template v-if="stepGripperPct(s) !== null">
                    <span class="stat-sep">·</span>
                    <span>开度 {{ stepGripperPct(s) }}%</span>
                  </template>
                </div>
              </div>

              <div v-if="s.image_url" class="step-media">
                <img
                  :src="s.image_url"
                  class="step-thumb"
                  alt="腕部画面"
                  title="点击放大查看"
                  @click="previewImageUrl = s.image_url"
                >
              </div>
            </article>
          </div>
        </section>

        <!-- 最近运行记录 -->
        <section v-if="sessions.length" class="surface history-surface">
          <header class="surface-head">
            <span class="surface-title">最近记录</span>
            <a-tooltip title="刷新记录">
              <a-button size="small" type="text" shape="circle" class="icon-action" @click="loadSessions">
                <template #icon><ReloadOutlined /></template>
              </a-button>
            </a-tooltip>
          </header>

          <div class="session-list">
            <div
              v-for="item in sessions"
              :key="item.id"
              class="session-row"
              :class="{ active: historyView?.session_id === item.id }"
              @click="openHistorySession(item.id)"
            >
              <span class="session-dot" :class="item.status" />
              <span class="session-inst" :title="item.instruction">{{ item.instruction }}</span>
              <span class="session-meta">{{ item.total_steps }} 步</span>
              <span class="session-time">{{ item.started_at }}</span>
            </div>
          </div>
        </section>
      </section>
    </div>

    <a-modal
      v-model:open="previewOpen"
      :footer="null"
      :width="760"
      title="腕部画面"
      centered
    >
      <img v-if="previewImageUrl" :src="previewImageUrl" alt="大图预览" class="preview-full">
    </a-modal>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Modal as AModal,
  Switch as ASwitch,
  Textarea as ATextarea,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  CloseOutlined,
  CodeOutlined,
  ControlOutlined,
  PauseOutlined,
  ReloadOutlined,
  ThunderboltFilled,
} from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
import ManualJogDrawer from '../components/ManualJogDrawer.vue'
import { api, errorMessage } from '../api'
import type {
  AgentLoopStep,
  AgentRunStatusResponse,
  AgentSessionDetailResponse,
  AgentSessionRecord,
  AgentSessionsResponse,
  AgentStateResponse,
  LlmConfigResponse,
  ManualCommandResponse,
  StatusResponse,
} from '../types'

const { message } = AntApp.useApp()

const connected = ref(false)
const llmModel = ref('')
const llmReady = ref(false)

const cartesian = ref({ x: 0, y: 0, z: 0 })
const posePitch = ref(90)
const gripperOpen = ref(true)
const gripperPct = ref(100)
const holding = ref(false)

const showManualJog = ref(false)
const jogAction = ref<string | null>(null)
const resetting = ref(false)

const instruction = ref('把小球放到杯子里')
const dryRun = ref(false)
const handeyeCalibrated = ref(false)
const handeyeSurfaceZ = ref<number | null>(null)

const previewImageUrl = ref<string | null>(null)
const previewOpen = computed({
  get: () => Boolean(previewImageUrl.value),
  set: (v: boolean) => {
    if (!v) previewImageUrl.value = null
  },
})

const expandedThoughts = ref<Record<number, boolean>>({})
const expandedArgs = ref<Record<number, boolean>>({})

function toggleThought(step: number): void {
  expandedThoughts.value[step] = !expandedThoughts.value[step]
}

function toggleArgs(step: number): void {
  expandedArgs.value[step] = !expandedArgs.value[step]
}

function thoughtNeedsToggle(text: string | undefined): boolean {
  if (!text) return false
  return text.length > 76 || text.includes('\n')
}

const runStatus = ref<AgentRunStatusResponse>({
  session_id: null,
  running: false,
  status: 'idle',
  instruction: '',
  dry_run: false,
  step_count: 0,
  motion_s: 0,
  max_motion_s: 45,
  elapsed_s: 0,
  summary: '',
  error: '',
  steps: [],
})

const historyView = ref<AgentRunStatusResponse | null>(null)
const displayedStatus = computed(() => historyView.value ?? runStatus.value)
const sessions = ref<AgentSessionRecord[]>([])

const loopRunning = computed(() => runStatus.value.running)
const busy = computed(() => loopRunning.value || jogAction.value !== null || resetting.value)

const TOOL_TITLES: Record<string, string> = {
  hover_pixel: '悬停对准',
  descend_and_pick: '垂降抓取',
  pick_pixel: '直接抓取',
  place_pixel: '精准投放',
  place_here: '原地轻放',
  move_relative: '方向微调',
  move_to: '坐标移动',
  scan_tabletop: '回扫描位',
  open_gripper: '张开夹爪',
  close_gripper: '闭合夹爪',
  go_home: '安全归位',
  done: '任务收尾',
  no_tool: '未调用工具',
}

function toolTitle(tool: string): string {
  return TOOL_TITLES[tool] || tool
}

function statusLabel(status: string): string {
  switch (status) {
    case 'running':
      return '运行中'
    case 'success':
      return '成功'
    case 'aborted':
      return '已急停'
    case 'failed':
      return '未完成'
    case 'error':
      return '异常'
    default:
      return '空闲'
  }
}

function formatLatency(ms: number): string {
  if (ms >= 1000) return `${(ms / 1000).toFixed(1)}s`
  return `${ms}ms`
}

function formatArgs(args: Record<string, unknown> | undefined): string {
  if (!args || Object.keys(args).length === 0) return ''
  return Object.entries(args)
    .filter(([k]) => k !== 'why' && k !== 'summary')
    .map(([k, v]) => `${k}=${v}`)
    .join(', ')
}

function mismatchVal(result: Record<string, unknown> | undefined): number {
  const v = result?.position_mismatch_mm
  return typeof v === 'number' ? v : 0
}

function stepGripperPct(step: AgentLoopStep): number | null {
  const achieved = step.result?.achieved as Record<string, unknown> | undefined
  if (typeof achieved?.gripper_pct === 'number') return achieved.gripper_pct
  if (typeof step.result?.gripper_pct === 'number') return step.result.gripper_pct
  return null
}

interface FailureBadgeInfo {
  label: string
  tip: string
}

const FAILURE_TAG_MAP: Record<string, FailureBadgeInfo> = {
  empty_grasp: { label: '空夹未抓到', tip: '下探闭爪后未检测到物体持物信号' },
  slip_after_lift: { label: '抬升滑落', tip: '抓取抬升后二次复核发现物体滑落' },
  blocked: { label: '运动受阻', tip: '舵机到达超时或遇到物理阻挡' },
  unreachable: { label: 'IK不可达', tip: '目标坐标超出机械臂运动学可达范围' },
  timeout: { label: '动作超时', tip: '舵机或夹爪执行超时' },
  guardrail: { label: '护栏拦截', tip: '后端物理安全或防遮挡护栏拦截了该调用' },
  ungraspable: { label: '超夹持极限', tip: '目标尺寸超过夹爪最大张开宽度 (105mm)' },
  verify_rejected: { label: '验收未通过', tip: '完成条件校验未满足（如未持物或未放置）' },
  error: { label: '执行异常', tip: '工具执行返回错误或未输出有效工具调用' },
}

function failureTagOf(step: AgentLoopStep): string {
  if (step.failure_tag) return step.failure_tag
  const resTag = step.result?.failure_tag
  if (typeof resTag === 'string' && resTag) return resTag
  if (step.result?.slipped_after_lift) return 'slip_after_lift'
  if (step.result?.ungraspable) return 'ungraspable'
  if (step.result?.guardrail_blocked) return 'guardrail'
  if (step.result?.unreachable) return 'unreachable'
  if (step.result?.timed_out) return 'timeout'
  if (step.blocked) return 'blocked'
  if (step.tool === 'done' && step.result?.verify_ok === false) return 'verify_rejected'
  if (
    ['descend_and_pick', 'pick_pixel', 'pick_xy', 'close_gripper'].includes(step.tool) &&
    step.result &&
    step.result.holding === false
  ) {
    return 'empty_grasp'
  }
  return ''
}

function failureBadge(step: AgentLoopStep): FailureBadgeInfo | null {
  const tag = failureTagOf(step)
  return tag ? FAILURE_TAG_MAP[tag] || { label: tag, tip: tag } : null
}

function stepDotClass(step: AgentLoopStep): string {
  if (failureTagOf(step)) return 'err'
  if (step.result?.placed || step.tool === 'done') return 'done'
  if (step.holding) return 'ok'
  return 'neutral'
}

function stepReason(step: AgentLoopStep): string {
  const rawWhy = step.args?.why
  if (typeof rawWhy === 'string' && rawWhy.trim()) return rawWhy.trim()
  const rawSummary = step.args?.summary
  if (typeof rawSummary === 'string' && rawSummary.trim()) return rawSummary.trim()
  return step.thought || ''
}

function stepFailureDetail(step: AgentLoopStep): string {
  // 仅在确实发生失败/拦截时显示错误说明，避免把正常成功的 reason（如“已稳稳夹起”）误染红
  const hasFailure = Boolean(failureTagOf(step)) || step.result?.ok === false
  if (!hasFailure) return ''
  const err = step.result?.error || step.result?.reason
  return typeof err === 'string' ? err.trim() : ''
}

let pollTimer: ReturnType<typeof setTimeout> | null = null
let unmounted = false

async function loadHandeyeStatus(): Promise<void> {
  try {
    const res = await api<{ calibration: { calibrated: boolean; surface_z_mm: number | null } }>('/api/calibration/state')
    handeyeCalibrated.value = !!res.calibration?.calibrated
    handeyeSurfaceZ.value = res.calibration?.surface_z_mm ?? null
  } catch {
    handeyeCalibrated.value = false
  }
}

async function loadMeta(): Promise<void> {
  try {
    const llm = await api<LlmConfigResponse>('/api/llm/config')
    llmModel.value = llm.model
    llmReady.value = llm.api_key_set
  } catch {
    // 保留默认值
  }
}

async function loadSessions(): Promise<void> {
  try {
    const res = await api<AgentSessionsResponse>('/api/agent/sessions')
    sessions.value = res.sessions || []
  } catch {
    // 静默处理
  }
}

async function openHistorySession(sessionId: string): Promise<void> {
  try {
    const res = await api<AgentSessionDetailResponse>(`/api/agent/sessions/${sessionId}`)
    const s = res.session
    const steps: AgentLoopStep[] = res.steps.map((row) => {
      let parsedArgs: Record<string, unknown> = {}
      let parsedRes: Record<string, unknown> = {}
      try { parsedArgs = JSON.parse(row.tool_args || '{}') } catch { /* 忽略 */ }
      try { parsedRes = JSON.parse(row.result || '{}') } catch { /* 忽略 */ }
      return {
        step: row.step_index,
        tool: row.tool_name,
        args: parsedArgs,
        thought: row.thought,
        result: parsedRes,
        failure_tag: typeof parsedRes.failure_tag === 'string' ? parsedRes.failure_tag : undefined,
        xyz: { x: row.tcp_x, y: row.tcp_y, z: row.tcp_z },
        holding: Boolean(row.holding),
        blocked: Boolean(row.blocked),
        latency_ms: row.latency_ms,
        move_s: typeof parsedRes.elapsed_s === 'number' ? parsedRes.elapsed_s : undefined,
      }
    })
    historyView.value = {
      session_id: s.id,
      running: false,
      status: s.status,
      instruction: s.instruction,
      dry_run: Boolean(s.dry_run),
      step_count: s.total_steps,
      motion_s: 0,
      max_motion_s: 45,
      elapsed_s: 0,
      summary: s.summary,
      error: '',
      steps,
    }
  } catch (err) {
    message.error(`加载历史会话失败: ${errorMessage(err)}`)
  }
}

async function fetchState(): Promise<void> {
  if (jogAction.value || resetting.value) return
  try {
    const wasRunning = loopRunning.value
    const statusData = await api<StatusResponse>('/api/status')
    connected.value = statusData.connected

    if (connected.value) {
      const stateData = await api<AgentStateResponse>('/api/agent/state')
      cartesian.value = stateData.cartesian
      gripperOpen.value = stateData.gripper_open
      holding.value = Boolean(stateData.holding)
      if (stateData.pose) {
        posePitch.value = stateData.pose.pitch_deg
        gripperPct.value = stateData.pose.gripper_pct
      }
    }

    const loopData = await api<AgentRunStatusResponse>('/api/agent/run/status')
    if (loopData.status !== 'idle' || runStatus.value.status === 'running') {
      runStatus.value = loopData
    }
    if (wasRunning && !loopData.running) {
      void loadSessions()
    }
  } catch {
    // 轮询失败静默处理
  }
}

function scheduleNextPoll(): void {
  if (unmounted) return
  const delayMs = loopRunning.value ? 700 : 2500
  pollTimer = setTimeout(async () => {
    await fetchState()
    scheduleNextPoll()
  }, delayMs)
}

function onHotkeyRun(): void {
  if (loopRunning.value || !instruction.value.trim() || !llmReady.value || (!connected.value && !dryRun.value)) return
  void startClosedLoop()
}

async function startClosedLoop(): Promise<void> {
  if (loopRunning.value) return
  historyView.value = null
  try {
    await api('/api/agent/run', 'POST', {
      instruction: instruction.value.trim(),
      max_motion_s: 45,
      dry_run: dryRun.value,
      camera_view: 'wrist_eye_in_hand',
    })
    message.success(dryRun.value ? '已启动仿真闭环' : '已启动闭环任务')
    await fetchState()
  } catch (err) {
    message.error(`启动失败: ${errorMessage(err)}`)
  }
}

async function safeResetArm(): Promise<void> {
  resetting.value = true
  try {
    const res = await api<{ ok: boolean; message?: string }>('/api/agent/reset', 'POST')
    message.success(res.message || '机械臂已安全归位')
  } catch (err) {
    message.error(`安全归位失败: ${errorMessage(err)}`)
  } finally {
    resetting.value = false
    await fetchState()
  }
}

async function manualMove(action: string, stepMm = 15, silent = false): Promise<boolean> {
  if (busy.value) return false
  jogAction.value = action
  try {
    const val = action.includes('爪') || action === '下探' || action === '抬起' ? 0 : stepMm
    const res = await api<ManualCommandResponse>('/api/agent/manual_command', 'POST', {
      action,
      value_mm: val,
    })
    if (!silent) message.success(res.description)
    cartesian.value = res.after
    if (res.holding !== undefined) holding.value = res.holding
    if (action.includes('张爪') || action.includes('松爪') || action === '下探') gripperOpen.value = true
    if (action.includes('闭爪') || action.includes('抓爪') || action === '抬起') gripperOpen.value = false
    return true
  } catch (err) {
    message.error(`执行失败: ${errorMessage(err)}`)
    return false
  } finally {
    jogAction.value = null
    await fetchState()
  }
}

async function emergencyStop(): Promise<void> {
  try {
    await api('/api/agent/stop', 'POST')
    message.warning('已触发急停中断')
    await fetchState()
  } catch (err) {
    message.error(`急停失败: ${errorMessage(err)}`)
  }
}

onMounted(async () => {
  void loadHandeyeStatus()
  await Promise.all([loadMeta(), loadSessions(), fetchState()])
  scheduleNextPoll()
})

onBeforeUnmount(() => {
  unmounted = true
  if (pollTimer) clearTimeout(pollTimer)
})
</script>

<style scoped>
.agent-page {
  max-width: 1340px;
}

.agent-layout {
  display: grid;
  grid-template-columns: 380px minmax(0, 1fr);
  gap: 20px;
  align-items: start;
}

.left-col {
  position: sticky;
  top: 74px;
  display: flex;
  flex-direction: column;
  gap: 16px;
}

.right-col {
  display: flex;
  flex-direction: column;
  gap: 16px;
  min-width: 0;
}

/* 统一高级感容器表面（无嵌套双边框） */
.surface {
  background: #ffffff;
  border: 1px solid rgba(15, 23, 42, 0.065);
  border-radius: 16px;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.03), 0 6px 20px rgba(15, 23, 42, 0.025);
}

.vision-surface {
  padding: 14px;
}

.vision-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  margin-bottom: 10px;
}

.vision-title {
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.live-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #10b981;
}

.live-dot.sim {
  background: #8b5cf6;
}

.subtle-link {
  font-size: 12px;
  color: #64748b;
  text-decoration: none;
}

.subtle-link:hover {
  color: #1677ff;
}

.sim-cam-frame {
  aspect-ratio: 4 / 3;
  border-radius: 12px;
  overflow: hidden;
  background: #0f172a;
}

.sim-cam-img {
  width: 100%;
  height: 100%;
  object-fit: cover;
  display: block;
}

/* 末端遥测区 */
.telemetry-surface {
  padding: 14px 16px;
}

.surface-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.surface-title {
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
}

.head-right {
  display: flex;
  align-items: center;
  gap: 6px;
}

.gripper-pill {
  padding: 2px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 500;
  color: #475569;
  background: #f1f5f9;
  font-variant-numeric: tabular-nums;
}

.gripper-pill.holding {
  color: #059669;
  background: #d1fae5;
}

.icon-action {
  color: #64748b;
}

.icon-action:hover,
.icon-action.active {
  color: #1677ff;
  background: rgba(22, 119, 255, 0.08);
}

.metric-strip {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  margin-top: 12px;
  padding-top: 12px;
  border-top: 1px solid rgba(15, 23, 42, 0.055);
}

.metric-cell {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 2px;
  position: relative;
}

.metric-cell + .metric-cell::before {
  content: '';
  position: absolute;
  left: 0;
  top: 4px;
  bottom: 4px;
  width: 1px;
  background: rgba(15, 23, 42, 0.06);
}

.metric-k {
  font-size: 11px;
  font-weight: 500;
  color: #94a3b8;
}

.metric-v {
  font-size: 14.5px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.02em;
}

.metric-v small {
  font-size: 10.5px;
  font-weight: 400;
  color: #94a3b8;
  margin-left: 1px;
}

/* 顶部极简指令台 */
.composer-surface {
  padding: 14px 16px 14px;
}

.composer-meta {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  margin-bottom: 10px;
  flex-wrap: wrap;
}

.meta-pills {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.meta-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 3px 10px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 500;
  text-decoration: none;
  transition: background-color 0.15s, color 0.15s;
}

.meta-pill .pill-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
}

.meta-pill.ok {
  color: #047857;
  background: #ecfdf5;
}

.meta-pill.ok .pill-dot {
  background: #10b981;
}

.meta-pill.neutral {
  color: #334155;
  background: #f1f5f9;
}

.meta-pill.neutral .pill-dot {
  background: #64748b;
}

.meta-pill.warn {
  color: #b45309;
  background: #fffbeb;
}

.meta-pill.warn .pill-dot {
  background: #f59e0b;
}

.meta-pill:hover {
  filter: brightness(0.96);
}

.sim-switch {
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-size: 12px;
  color: #64748b;
  cursor: pointer;
  user-select: none;
}

.composer-input-row {
  display: flex;
  align-items: flex-end;
  gap: 12px;
  padding: 10px 12px 10px 14px;
  border-radius: 12px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.07);
  transition: border-color 0.18s, background-color 0.18s, box-shadow 0.18s;
}

.composer-input-row:focus-within {
  background: #ffffff;
  border-color: rgba(22, 119, 255, 0.45);
  box-shadow: 0 0 0 3px rgba(22, 119, 255, 0.08);
}

.composer-textarea {
  flex: 1;
  padding: 0 !important;
  font-size: 14px;
  line-height: 1.55;
  color: #0f172a;
  background: transparent !important;
  resize: none;
}

.composer-cta {
  flex-shrink: 0;
}

.run-btn {
  box-shadow: 0 4px 12px rgba(22, 119, 255, 0.28);
}

/* 执行轨迹流 */
.stream-surface {
  padding: 16px 18px;
}

.stream-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  margin-bottom: 14px;
}

.stream-title-group {
  display: flex;
  align-items: center;
  gap: 8px;
}

.status-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 9px;
  border-radius: 999px;
  font-size: 11.5px;
  font-weight: 600;
}

.status-chip .chip-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
}

.status-chip.success {
  color: #047857;
  background: #ecfdf5;
}
.status-chip.success .chip-dot { background: #10b981; }

.status-chip.running {
  color: #1d4ed8;
  background: #eff6ff;
}
.status-chip.running .chip-dot { background: #3b82f6; }

.status-chip.aborted {
  color: #b45309;
  background: #fffbeb;
}
.status-chip.aborted .chip-dot { background: #f59e0b; }

.status-chip.failed,
.status-chip.error {
  color: #b91c1c;
  background: #fef2f2;
}
.status-chip.failed .chip-dot,
.status-chip.error .chip-dot { background: #ef4444; }

.mode-chip {
  padding: 2px 7px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  color: #6d28d9;
  background: #f5f3ff;
}

.stream-stats {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.stat-sep {
  color: #cbd5e1;
}

.summary-banner {
  margin-bottom: 16px;
  padding: 10px 14px;
  border-radius: 10px;
  font-size: 13px;
  line-height: 1.55;
  color: #334155;
  background: #f8fafc;
}

.summary-banner.success {
  color: #065f46;
  background: #f0fdf4;
}

.summary-banner.failed,
.summary-banner.error {
  color: #991b1b;
  background: #fef2f2;
}

.summary-banner.aborted {
  color: #92400e;
  background: #fffbeb;
}

.waiting-step {
  padding: 28px 16px;
  text-align: center;
  font-size: 13px;
  color: #94a3b8;
}

/* 干净无嵌套框的轨迹行 */
.step-stream {
  display: flex;
  flex-direction: column;
}

.step-item {
  display: grid;
  grid-template-columns: 28px minmax(0, 1fr) auto;
  gap: 14px;
  padding: 12px 10px;
  border-radius: 12px;
  transition: background-color 0.15s ease;
}

.step-item:hover {
  background: #f8fafc;
}

.step-rail {
  display: flex;
  flex-direction: column;
  align-items: center;
}

.step-index {
  width: 24px;
  height: 24px;
  border-radius: 50%;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 11px;
  font-weight: 700;
  font-variant-numeric: tabular-nums;
  flex-shrink: 0;
  color: #475569;
  background: #f1f5f9;
}

.step-index.ok {
  color: #047857;
  background: #d1fae5;
}

.step-index.done {
  color: #1d4ed8;
  background: #dbeafe;
}

.step-index.err {
  color: #b91c1c;
  background: #fee2e2;
}

.rail-line {
  width: 1.5px;
  flex: 1;
  min-height: 18px;
  margin-top: 6px;
  background: rgba(15, 23, 42, 0.08);
}

.step-item:last-child .rail-line {
  display: none;
}

.step-content {
  min-width: 0;
}

.step-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  margin-bottom: 5px;
  flex-wrap: wrap;
}

.step-ident {
  display: flex;
  align-items: center;
  gap: 7px;
  flex-wrap: wrap;
}

.step-action {
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
}

.step-tool-code {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 11.5px;
  color: #64748b;
  background: #f1f5f9;
  padding: 1px 6px;
  border-radius: 5px;
}

.badge {
  padding: 1px 7px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
}

.badge.ok {
  color: #047857;
  background: #d1fae5;
}

.badge.placed {
  color: #0369a1;
  background: #e0f2fe;
}

.badge.warn {
  color: #b45309;
  background: #fef3c7;
}

.badge.err {
  color: #b91c1c;
  background: #fee2e2;
}

.step-timing {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.args-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 22px;
  height: 22px;
  margin-left: 2px;
  border: none;
  border-radius: 6px;
  background: transparent;
  color: #94a3b8;
  cursor: pointer;
  transition: color 0.15s, background-color 0.15s;
}

.args-btn:hover,
.args-btn.open {
  color: #0f172a;
  background: rgba(15, 23, 42, 0.06);
}

.step-reason {
  margin: 0;
  font-size: 13.5px;
  line-height: 1.55;
  color: #334155;
  display: -webkit-box;
  -webkit-line-clamp: 2;
  -webkit-box-orient: vertical;
  overflow: hidden;
  word-break: break-word;
}

.step-reason.expanded {
  display: block;
  overflow: visible;
}

.text-toggle {
  margin-top: 2px;
  padding: 0;
  border: none;
  background: transparent;
  font-size: 11.5px;
  color: #1677ff;
  cursor: pointer;
}

.args-drawer {
  display: block;
  margin-top: 6px;
  padding: 6px 9px;
  border-radius: 8px;
  background: #f1f5f9;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 11.5px;
  color: #334155;
  word-break: break-word;
}

.step-error-box {
  margin-top: 6px;
  padding: 6px 10px;
  border-radius: 8px;
  font-size: 12px;
  line-height: 1.45;
  color: #b91c1c;
  background: #fef2f2;
  word-break: break-word;
}

.step-foot {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-top: 6px;
  font-size: 11.5px;
  color: #94a3b8;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-variant-numeric: tabular-nums;
}

.step-media {
  align-self: center;
}

.step-thumb {
  width: 88px;
  height: 66px;
  object-fit: cover;
  border-radius: 10px;
  display: block;
  cursor: zoom-in;
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.12);
  transition: transform 0.16s ease, box-shadow 0.16s ease;
}

.step-thumb:hover {
  transform: scale(1.04);
  box-shadow: 0 4px 12px rgba(15, 23, 42, 0.16);
}

/* 历史记录精简列表 */
.history-surface {
  padding: 14px 18px;
}

.session-list {
  display: flex;
  flex-direction: column;
  margin-top: 8px;
}

.session-row {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 9px 10px;
  border-radius: 9px;
  cursor: pointer;
  transition: background-color 0.14s ease;
}

.session-row:hover {
  background: #f8fafc;
}

.session-row.active {
  background: #eff6ff;
}

.session-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
  background: #cbd5e1;
}

.session-dot.success { background: #10b981; }
.session-dot.running { background: #3b82f6; }
.session-dot.aborted { background: #f59e0b; }
.session-dot.failed,
.session-dot.error { background: #ef4444; }

.session-inst {
  flex: 1;
  min-width: 0;
  font-size: 13px;
  color: #1e293b;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.session-meta,
.session-time {
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
  flex-shrink: 0;
}

.preview-full {
  width: 100%;
  display: block;
  border-radius: 10px;
}

@media (max-width: 1024px) {
  .agent-layout {
    grid-template-columns: 1fr;
  }
  .left-col {
    position: static;
  }
}
</style>
