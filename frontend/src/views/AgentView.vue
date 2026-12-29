<template>
  <div class="mobile-drawer-backdrop" :class="{ 'is-open': mobileSidebarOpen }" @click="closeMobileSidebar" />

  <main class="agent-workspace">
    <!-- 左侧无卡片边栏：腕部视野 + 最近记录 -->
    <aside class="sidebar-rail mobile-drawer-rail" :class="{ 'is-open': mobileSidebarOpen }">
      <div class="mobile-drawer-head">
        <span class="mobile-drawer-title">智能体</span>
        <button type="button" class="mobile-drawer-close" aria-label="收起侧边栏" @click="closeMobileSidebar">&times;</button>
      </div>
      <div class="rail-vision">
        <CameraPanel :index="1" title="腕部相机" compact />
      </div>

      <div class="rail-divider" />

      <div class="rail-history">
        <header class="rail-history-head">
          <span class="rail-label">最近记录</span>
          <div class="rail-head-actions">
            <button
              v-if="displayedTurn && !loopRunning"
              type="button"
              class="rail-icon-btn"
              aria-label="新对话"
              @click="startNewChat"
            >
              <PlusOutlined />
            </button>
            <button
              type="button"
              class="rail-icon-btn"
              aria-label="刷新记录"
              @click="loadSessions"
            >
              <ReloadOutlined />
            </button>
          </div>
        </header>

        <div v-if="sessions.length" class="session-list">
          <button
            v-for="item in sessions"
            :key="item.id"
            type="button"
            class="session-row"
            :class="{ active: activeSessionId === item.id }"
            @click="openHistorySession(item.id)"
          >
            <div class="session-main">
              <span class="session-dot" :class="item.status" />
              <span class="session-inst">{{ item.instruction }}</span>
            </div>
            <div class="session-sub">
              <span>{{ formatSessionTime(item.started_at) }}</span>
              <span>{{ item.total_steps }} 步</span>
            </div>
          </button>
        </div>

        <div v-else-if="sessionsLoaded" class="history-empty">
          暂无历史记录
        </div>
      </div>
    </aside>

    <!-- 右侧纯净无卡片对话画布 -->
    <section class="chat-canvas">
      <header class="chat-header">
        <div class="header-left">
          <a-dropdown
            :trigger="['click']"
            :disabled="loopRunning || switchingModel"
            placement="bottomLeft"
          >
            <button
              type="button"
              class="model-link"
              :class="{ warn: metaLoaded && !llmReady, disabled: loopRunning || switchingModel }"
              :disabled="loopRunning || switchingModel"
            >
              <span v-if="metaLoaded && !llmReady" class="warn-dot" />
              <span class="model-link-label">
                {{ switchingModel ? '切换中...' : (!metaLoaded ? '视觉模型' : (llmReady ? (llmModel || '视觉模型') : '未配置模型')) }}
              </span>
              <DownOutlined class="model-caret" />
            </button>
            <template #overlay>
              <a-menu class="model-dropdown-menu" @click="onModelMenuClick">
                <template v-if="llmProfiles.length">
                  <a-menu-item
                    v-for="item in llmProfiles"
                    :key="item.id"
                    :disabled="!item.api_key_set"
                  >
                    <div class="model-option">
                      <div class="model-option-main">
                        <span class="model-option-name">{{ item.model || item.name }}</span>
                        <span v-if="item.name && item.name !== item.model" class="model-option-sub">
                          {{ item.name }}
                        </span>
                      </div>
                      <span v-if="!item.api_key_set" class="model-option-warn">缺密钥</span>
                      <CheckOutlined v-else-if="item.id === activeProfileId || item.is_active" class="model-option-check" />
                    </div>
                  </a-menu-item>
                </template>
                <a-menu-item v-else key="__empty" disabled>
                  <span class="model-option-empty">暂无已配置模型</span>
                </a-menu-item>
                <a-menu-divider />
                <a-menu-item key="__manage">
                  <div class="model-option-manage">
                    <SettingOutlined />
                    <span>管理 / 添加模型配置</span>
                  </div>
                </a-menu-item>
              </a-menu>
            </template>
          </a-dropdown>

          <RouterLink
            v-if="handeyeLoaded && !handeyeCalibrated"
            to="/calibration"
            class="calib-warn-link"
          >
            未完成手眼标定
          </RouterLink>
        </div>

        <div class="header-right">
          <template v-if="historyView">
            <span class="replay-tag">历史回放</span>
            <button v-if="loopRunning" type="button" class="text-action-btn" @click="exitHistoryView">
              <RollbackOutlined />
              <span>返回运行中任务</span>
            </button>
            <button v-else type="button" class="text-action-btn" @click="startNewChat">
              <PlusOutlined />
              <span>新对话</span>
            </button>
          </template>
          <button
            v-else-if="liveTurn && !loopRunning"
            type="button"
            class="text-action-btn"
            @click="startNewChat"
          >
            <PlusOutlined />
            <span>新对话</span>
          </button>

          <button
            type="button"
            class="text-action-btn"
            :disabled="!connected || loopRunning || resetting"
            @click="safeResetArm"
          >
            <HomeOutlined />
            <span>{{ resetting ? '归位中...' : '安全归位' }}</span>
          </button>
        </div>
      </header>

      <!-- 可滚动对话流（每个对话仅执行单次任务） -->
      <div ref="chatThreadEl" class="chat-scroll">
        <div class="chat-inner" :class="{ empty: !displayedTurn }">
          <div v-if="!displayedTurn" class="chat-welcome">
            <h1 class="welcome-title">想让机械臂做什么？</h1>
            <div class="quick-prompts">
              <button
                v-for="prompt in QUICK_PROMPTS"
                :key="prompt"
                type="button"
                class="prompt-chip"
                @click="fillPrompt(prompt)"
              >
                {{ prompt }}
              </button>
            </div>
          </div>

          <div v-else class="turn-list">
            <section class="chat-turn">
              <!-- 用户消息 -->
              <div class="msg-user">
                <div class="user-bubble">{{ displayedTurn.instruction }}</div>
              </div>

              <!-- 智能体回复与执行流程（无卡片外框，直接铺在纯白画布） -->
              <div class="msg-assistant">
                <div class="assistant-mark" :class="{ running: displayedTurn.running }">
                  <RobotOutlined />
                </div>

                <div class="assistant-content">
                  <div class="assistant-meta">
                    <span class="assistant-name">SO-101</span>
                    <span class="status-pill" :class="displayedTurn.status">
                      <span class="status-dot" />
                      {{ statusLabel(displayedTurn.status) }}
                    </span>
                    <span class="meta-stats">
                      <NumberFlow :value="displayedTurn.step_count" /> 步<template v-if="!historyView && displayedTurn.elapsed_s > 0"> · <NumberFlow :value="Number(displayedTurn.elapsed_s)" :format="{ minimumFractionDigits: 1, maximumFractionDigits: 1 }" suffix="s" /></template>
                    </span>
                  </div>

                  <AgentPlanBar v-if="displayedTurn.plan?.length" :steps="displayedTurn.plan" />

                  <div v-if="displayedTurn.steps.length === 0 && displayedTurn.running" class="thinking-row">
                    <span class="thinking-dots"><i /><i /><i /></span>
                    <span>正在观察桌面画面并规划动作...</span>
                  </div>

                  <div v-if="displayedTurn.steps.length > 0" class="step-stream">
                    <article
                      v-for="s in displayedTurn.steps"
                      :key="`${displayedTurn.key}-${s.step}`"
                      class="step-item"
                      :class="{ 'is-failed': Boolean(failureBadge(s)) }"
                    >
                      <div class="step-rail">
                        <span class="step-index" :class="stepDotClass(s)">
                          {{ String(s.step).padStart(2, '0') }}
                        </span>
                        <span class="rail-line" />
                      </div>

                      <div class="step-body">
                        <div class="step-top">
                          <div class="step-ident">
                            <span class="step-action">{{ toolTitle(s.tool) }}</span>
                            <span v-if="s.holding" class="badge ok">已夹住</span>
                            <span v-if="s.result && s.result.placed" class="badge placed">已放置</span>
                            <span v-if="failureBadge(s)" class="badge err">{{ failureBadge(s)!.label }}</span>
                            <span v-else-if="softBlockedWarn(s)" class="badge warn">运动受阻</span>
                            <span v-if="mismatchVal(s.result) > 5" class="badge warn">
                              偏差 {{ mismatchVal(s.result) }}mm
                            </span>
                          </div>

                          <div class="step-timing">
                            <span>{{ formatLatency(s.latency_ms) }}</span>
                            <template v-if="s.move_s !== undefined">
                              <span class="sep">/</span>
                              <span>{{ s.move_s }}s</span>
                            </template>
                            <button
                              v-if="formatArgs(s.args) || s.tool"
                              type="button"
                              class="args-btn"
                              aria-label="展开或收起调用参数"
                              :class="{ open: isArgsOpen(displayedTurn.key, s.step) }"
                              @click="toggleArgs(displayedTurn.key, s.step)"
                            >
                              <CodeOutlined />
                            </button>
                          </div>
                        </div>

                        <p v-if="stepReason(s)" class="step-reason" :class="{ expanded: isThoughtExpanded(displayedTurn.key, s.step) }">
                          {{ stepReason(s) }}
                        </p>
                        <button
                          v-if="thoughtNeedsToggle(stepReason(s))"
                          type="button"
                          class="text-toggle"
                          @click="toggleThought(displayedTurn.key, s.step)"
                        >
                          {{ isThoughtExpanded(displayedTurn.key, s.step) ? '收起' : '展开全文' }}
                        </button>

                        <code v-if="isArgsOpen(displayedTurn.key, s.step)" class="args-drawer">
                          {{ s.tool }}({{ formatArgs(s.args) }})
                        </code>

                        <div v-if="stepFailureDetail(s)" class="step-error-box">
                          {{ stepFailureDetail(s) }}
                        </div>

                        <div class="step-foot">
                          <span>({{ s.xyz.x }}, {{ s.xyz.y }}, {{ s.xyz.z }}) mm</span>
                          <template v-if="stepGripperPct(s) !== null">
                            <span class="sep">·</span>
                            <span>开度 {{ stepGripperPct(s) }}%</span>
                          </template>
                        </div>
                      </div>

                      <div v-if="s.image_url" class="step-media">
                        <img
                          :src="s.image_url"
                          class="step-thumb"
                          alt="腕部画面"
                          @click="previewImageUrl = s.image_url"
                        >
                      </div>
                    </article>
                  </div>

                  <div
                    v-if="displayedTurn.summary || displayedTurn.error"
                    class="turn-summary"
                    :class="displayedTurn.status"
                  >
                    {{ displayedTurn.summary || formatHumanError(displayedTurn.error) }}
                  </div>
                </div>
              </div>
            </section>
          </div>
        </div>
      </div>

      <!-- 底部输入区：仅在新对话空态可输入；已发送/回放后不可连续对话 -->
      <footer class="chat-composer-wrap">
        <div class="chat-composer-inner">
          <template v-if="!displayedTurn">
            <div class="composer-pill">
              <a-textarea
                ref="composerInputRef"
                v-model:value="instruction"
                :auto-size="{ minRows: 1, maxRows: 5 }"
                :bordered="false"
                placeholder="给机械臂下达指令，例如：把桌上的小球放到杯子里"
                class="composer-textarea"
                @keydown="onComposerKeydown"
              />

              <button
                type="button"
                class="composer-btn send"
                aria-label="发送指令"
                :disabled="!canSend"
                @click="startClosedLoop"
              >
                <ArrowUpOutlined />
              </button>
            </div>

            <div class="composer-caption" :class="{ warn: Boolean(composerWarn) }">
              {{ composerWarn || 'Enter 发送 · Shift + Enter 换行 · 每次对话仅执行单个任务' }}
            </div>
          </template>

          <div v-else class="single-task-bar">
            <template v-if="!historyView && loopRunning">
              <span class="single-task-hint">
                <span class="live-pulse-dot" />
                任务正在执行中，结束后可开启新对话
              </span>
              <button type="button" class="bar-action-btn danger" @click="emergencyStop">
                <PauseOutlined />
                <span>急停中断</span>
              </button>
            </template>

            <template v-else-if="historyView && loopRunning">
              <span class="single-task-hint">当前为历史任务回放</span>
              <button type="button" class="bar-action-btn" @click="exitHistoryView">
                <RollbackOutlined />
                <span>返回运行中任务</span>
              </button>
            </template>

            <template v-else>
              <span class="single-task-hint">
                {{ historyView ? '当前为历史任务回放，不支持继续对话' : '本次任务已结束，请开启新对话下达下一条指令' }}
              </span>
              <button type="button" class="bar-action-btn primary" @click="startNewChat">
                <PlusOutlined />
                <span>开启新对话</span>
              </button>
            </template>
          </div>
        </div>
      </footer>
    </section>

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
import NumberFlow from '@number-flow/vue'
import { computed, nextTick, onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import {
  App as AntApp,
  Dropdown as ADropdown,
  Menu as AMenu,
  MenuDivider as AMenuDivider,
  MenuItem as AMenuItem,
  Modal as AModal,
  Textarea as ATextarea,
} from 'ant-design-vue'
import {
  ArrowUpOutlined,
  CheckOutlined,
  CodeOutlined,
  DownOutlined,
  HomeOutlined,
  PauseOutlined,
  PlusOutlined,
  ReloadOutlined,
  RobotOutlined,
  RollbackOutlined,
  SettingOutlined,
} from '@ant-design/icons-vue'
import AgentPlanBar from '../components/AgentPlanBar.vue'
import CameraPanel from '../components/CameraPanel.vue'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useMobileSidebar } from '../composables/useMobileSidebar'
import { useSmartPoll } from '../composables/useSmartPoll'
import { api, errorMessage } from '../api'
import type {
  AgentLoopStep,
  AgentPlanStep,
  AgentRunStatusResponse,
  AgentSessionDetailResponse,
  AgentSessionRecord,
  AgentSessionsResponse,
  LlmConfigResponse,
  LlmProfile,
  LlmProfilesResponse,
} from '../types'

interface AgentTurn {
  key: string
  sessionId: string | null
  instruction: string
  running: boolean
  status: AgentRunStatusResponse['status']
  step_count: number
  motion_s: number
  elapsed_s: number
  summary: string
  error: string
  steps: AgentLoopStep[]
  plan?: AgentPlanStep[]
}

const QUICK_PROMPTS = [
  '把桌上的小球放到杯子里',
  '把桌上的小球拿起来',
  '识别桌面物体并归位',
]

const { message, modal } = AntApp.useApp()
const router = useRouter()
const { liveConnected: connected, statusLoaded, refreshSharedRobotStatus } = useRobotStatus()
const { mobileSidebarOpen, closeMobileSidebar } = useMobileSidebar()

const llmModel = ref('')
const llmReady = ref(false)
const metaLoaded = ref(false)
const sessionsLoaded = ref(false)
const llmProfiles = ref<LlmProfile[]>([])
const activeProfileId = ref('')
const switchingModel = ref(false)
const handeyeLoaded = ref(false)
const handeyeCalibrated = ref(false)

const resetting = ref(false)
const instruction = ref('')

const chatThreadEl = ref<HTMLElement | null>(null)
const composerInputRef = ref<{ focus?: () => void } | null>(null)
const previewImageUrl = ref<string | null>(null)
const previewOpen = computed({
  get: () => Boolean(previewImageUrl.value),
  set: (v: boolean) => {
    if (!v) previewImageUrl.value = null
  },
})

const expandedThoughts = ref<Record<string, boolean>>({})
const expandedArgs = ref<Record<string, boolean>>({})

function stepKey(turnKey: string, step: number): string {
  return `${turnKey}::${step}`
}

function isThoughtExpanded(turnKey: string, step: number): boolean {
  return Boolean(expandedThoughts.value[stepKey(turnKey, step)])
}

function toggleThought(turnKey: string, step: number): void {
  const k = stepKey(turnKey, step)
  expandedThoughts.value[k] = !expandedThoughts.value[k]
}

function isArgsOpen(turnKey: string, step: number): boolean {
  return Boolean(expandedArgs.value[stepKey(turnKey, step)])
}

function toggleArgs(turnKey: string, step: number): void {
  const k = stepKey(turnKey, step)
  expandedArgs.value[k] = !expandedArgs.value[k]
}

function thoughtNeedsToggle(text: string | undefined): boolean {
  if (!text) return false
  return text.length > 84 || text.includes('\n')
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

const liveTurn = ref<AgentTurn | null>(null)
const clearedRunSignature = ref<string | null>(null)
const historyView = ref<AgentRunStatusResponse | null>(null)
let historyLoadSeq = 0
const sessions = ref<AgentSessionRecord[]>([])

const loopRunning = computed(() => runStatus.value.running)
const canSend = computed(() =>
  !displayedTurn.value && !loopRunning.value && Boolean(instruction.value.trim()) && llmReady.value && connected.value,
)

const composerWarn = computed(() => {
  if (metaLoaded.value && !llmReady.value) return '请先在设置页配置视觉模型'
  if (statusLoaded.value && !connected.value) return '机械臂未连接，连接串口后即可发送指令'
  return ''
})

function turnFromStatus(res: AgentRunStatusResponse, key: string): AgentTurn {
  return {
    key,
    sessionId: res.session_id,
    instruction: res.instruction,
    running: res.running,
    status: res.status,
    step_count: res.step_count,
    motion_s: res.motion_s,
    elapsed_s: res.elapsed_s,
    summary: res.summary,
    error: res.error,
    steps: res.steps || [],
    plan: res.plan || [],
  }
}

const displayedTurn = computed<AgentTurn | null>(() => {
  if (historyView.value) {
    return turnFromStatus(historyView.value, `history-${historyView.value.session_id || '0'}`)
  }
  return liveTurn.value
})

const activeSessionId = computed(() => {
  if (historyView.value?.session_id) return historyView.value.session_id
  return liveTurn.value?.sessionId ?? null
})

function runSignature(res: AgentRunStatusResponse): string {
  return `${res.session_id || 'pending'}::${res.instruction}`
}

async function scrollThreadToBottom(): Promise<void> {
  await nextTick()
  const el = chatThreadEl.value
  if (!el) return
  el.scrollTo({ top: el.scrollHeight, behavior: 'smooth' })
}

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
  task_planner: '任务规划',
  done: '任务收尾',
  no_tool: '未调用工具',
}

function toolTitle(tool: string): string {
  return TOOL_TITLES[tool] || tool
}

function statusLabel(status: string): string {
  switch (status) {
    case 'running':
      return '执行中'
    case 'success':
      return '已完成'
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

function formatSessionTime(raw: string): string {
  if (!raw) return ''
  return raw.length >= 16 ? raw.slice(5, 16) : raw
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

const FAILURE_TAG_MAP: Record<string, { label: string }> = {
  empty_grasp: { label: '空夹未抓到' },
  slip_after_lift: { label: '抬升滑落' },
  blocked: { label: '运动受阻' },
  unreachable: { label: '超出可达范围' },
  timeout: { label: '动作超时' },
  guardrail: { label: '护栏拦截' },
  ungraspable: { label: '超夹持极限' },
  verify_rejected: { label: '验收未通过' },
  infeasible: { label: '物理不可行' },
  aborted: { label: '已急停' },
  error: { label: '执行异常' },
}

function isNonErrorBlocked(step: AgentLoopStep): boolean {
  return Boolean(step.blocked) && step.result?.ok !== false && !step.result?.error
}

function softBlockedWarn(step: AgentLoopStep): boolean {
  // 已成功放置且无报错时，不再显示任何受阻告警标签；其他无报错的瞬时受阻仅用柔和琥珀色提示
  if (step.result?.placed && !step.result?.error) return false
  return isNonErrorBlocked(step) && !failureTagOf(step)
}

function failureTagOf(step: AgentLoopStep): string {
  const rawTag =
    step.failure_tag ||
    (typeof step.result?.failure_tag === 'string' ? step.result.failure_tag : '')
  if (rawTag) {
    // 兼容历史落库记录：仅在真正失败/报错时把 blocked 作为红色错误展示
    if (rawTag === 'blocked' && isNonErrorBlocked(step)) return ''
    return rawTag
  }
  if (step.result?.slipped_after_lift) return 'slip_after_lift'
  if (step.result?.ungraspable) return 'ungraspable'
  if (step.result?.guardrail_blocked) return 'guardrail'
  if (step.result?.unreachable) return 'unreachable'
  if (step.result?.timed_out) return 'timeout'
  if (step.blocked && !isNonErrorBlocked(step)) return 'blocked'
  if (step.tool === 'done' && step.result?.verify_ok === false) return 'verify_rejected'
  if (
    ['descend_and_pick', 'pick_pixel', 'pick_xy', 'close_gripper'].includes(step.tool) &&
    step.result &&
    step.result.holding === false &&
    !step.result.placed
  ) {
    return 'empty_grasp'
  }
  if (step.result?.ok === false && step.result?.error) return 'error'
  return ''
}

function failureBadge(step: AgentLoopStep): { label: string } | null {
  const tag = failureTagOf(step)
  return tag ? FAILURE_TAG_MAP[tag] || { label: tag } : null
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

const HUMAN_ERROR_TERM_MAP: Array<[RegExp, string]> = [
  [/\bhover_pixel\b/gi, '悬停对准'],
  [/\bdescend_and_pick\b/gi, '垂降抓取'],
  [/\bpick_pixel\b/gi, '直接抓取'],
  [/\bplace_pixel\b/gi, '精准投放'],
  [/\bplace_here\b/gi, '原地轻放'],
  [/\bscan_tabletop\b/gi, '回扫描位'],
  [/\bgo_home\b/gi, '安全归位'],
  [/\bclose_gripper\b/gi, '闭合夹爪'],
  [/\bopen_gripper\b/gi, '张开夹爪'],
  [/\bholding\s*=\s*false\b/gi, '未夹住'],
  [/\bholding\s*=\s*true\b/gi, '已夹住'],
  [/\bplaced\s*=\s*true\b/gi, '已放置'],
  [/\btimed_out\b|\btimeout\b/gi, '超时'],
  [/\bunreachable\b/gi, '超出可达范围'],
  [/\bblocked\b/gi, '受阻'],
  [/\baborted\b/gi, '已中断'],
  [/\bdone\b/gi, '结束任务'],
  [/\bIK\b/g, '逆解'],
  [/\bmm\b/gi, '毫米'],
]

function formatHumanError(raw: string): string {
  if (!raw) return ''
  let text = raw.trim()
  // 移除括号内包含英文键值的调试片段，如（holding=false）、（tick=600, holding=false）
  text = text.replace(/（[^）]*[A-Za-z_]+\s*=[^）]*）/g, '')
  text = text.replace(/\([^)]*[A-Za-z_]+\s*=[^)]*\)/g, '')
  // 移除仅面向模型的引导尾句
  text = text.replace(/[，,；;]?\s*请重新识别目标继续抓取/g, '')
  text = text.replace(/[，,；;]?\s*请确认画面落位后立即调用.*$/g, '')
  text = text.replace(/[，,；;]?\s*请重新对准并闭爪/g, '')
  for (const [pattern, replacement] of HUMAN_ERROR_TERM_MAP) {
    text = text.replace(pattern, replacement)
  }
  text = text.replace(/`/g, '').replace(/[，,；;]{2,}/g, '，').replace(/^[，,；;\s]+|[，,；;\s]+$/g, '')
  return text.trim() || raw.trim()
}

function stepFailureDetail(step: AgentLoopStep): string {
  const explicitErr = typeof step.result?.error === 'string' ? step.result.error.trim() : ''
  if (explicitErr) return formatHumanError(explicitErr)
  const tag = failureTagOf(step)
  const failed = Boolean(tag) || step.result?.ok === false
  if (!failed) return ''
  // 若步骤本身已成功（ok=true）且无 error，不要把正常提示 reason 当作红色报错框渲染
  if (step.result?.ok === true && tag !== 'verify_rejected') return ''
  const reason = step.result?.reason
  return typeof reason === 'string' ? formatHumanError(reason) : ''
}

async function loadHandeyeStatus(): Promise<void> {
  try {
    const res = await api<{ calibration: { calibrated: boolean } }>('/api/calibration/state')
    handeyeCalibrated.value = !!res.calibration?.calibrated
  } catch {
    handeyeCalibrated.value = false
  } finally {
    handeyeLoaded.value = true
  }
}

function applyProfilesState(res: LlmProfilesResponse): void {
  llmProfiles.value = res.profiles || []
  activeProfileId.value = res.active_id || ''
  const active =
    llmProfiles.value.find((p) => p.id === activeProfileId.value) ||
    llmProfiles.value.find((p) => p.is_active)
  if (active) {
    llmModel.value = active.model || active.name
    llmReady.value = Boolean(active.api_key_set && active.model)
  }
}

async function loadMeta(): Promise<void> {
  const [cfgRes, profRes] = await Promise.allSettled([
    api<LlmConfigResponse>('/api/llm/config'),
    api<LlmProfilesResponse>('/api/llm/profiles'),
  ])
  if (cfgRes.status === 'fulfilled') {
    llmModel.value = cfgRes.value.model
    llmReady.value = cfgRes.value.api_key_set
  }
  if (profRes.status === 'fulfilled') {
    applyProfilesState(profRes.value)
  }
  metaLoaded.value = true
}

async function onModelMenuClick(info: { key: string | number }): Promise<void> {
  const key = String(info.key)
  if (key === '__empty') return
  if (key === '__manage') {
    void router.push('/settings?tab=llm')
    return
  }
  if (key === activeProfileId.value && llmReady.value) return
  switchingModel.value = true
  try {
    const res = await api<LlmProfilesResponse>(`/api/llm/profiles/${encodeURIComponent(key)}/activate`, 'POST', {})
    applyProfilesState(res)
    const active = llmProfiles.value.find((p) => p.id === key)
    message.success(`已切换模型：${active?.model || active?.name || llmModel.value}`)
  } catch (err) {
    message.error(`切换模型失败: ${errorMessage(err)}`)
  } finally {
    switchingModel.value = false
  }
}

async function loadSessions(): Promise<void> {
  try {
    const res = await api<AgentSessionsResponse>('/api/agent/sessions')
    sessions.value = res.sessions || []
  } catch {
    // 静默处理
  } finally {
    sessionsLoaded.value = true
  }
}

function syncLoopIntoTurn(loopData: AgentRunStatusResponse): void {
  if (loopData.status === 'idle' || !loopData.instruction) return

  const sig = runSignature(loopData)
  if (clearedRunSignature.value === sig && !loopData.running) {
    return
  }

  const prev = liveTurn.value
  const sameTurn =
    prev !== null &&
    (
      (loopData.session_id !== null && prev.sessionId === loopData.session_id) ||
      (prev.sessionId === null && (prev.running || prev.instruction === loopData.instruction))
    )

  if (sameTurn && prev) {
    const prevSteps = prev.steps.length
    const prevStatus = prev.status
    liveTurn.value = {
      ...prev,
      sessionId: loopData.session_id ?? prev.sessionId,
      running: loopData.running,
      status: loopData.status,
      step_count: loopData.step_count,
      motion_s: loopData.motion_s,
      elapsed_s: loopData.elapsed_s,
      summary: loopData.summary,
      error: loopData.error,
      steps: loopData.steps || [],
      plan: loopData.plan || [],
    }
    if (!historyView.value && ((loopData.steps?.length || 0) > prevSteps || prevStatus !== loopData.status)) {
      void scrollThreadToBottom()
    }
    return
  }

  clearedRunSignature.value = null
  liveTurn.value = turnFromStatus(loopData, `turn-${Date.now()}-${Math.random().toString(36).slice(2, 6)}`)
  if (!historyView.value) {
    void scrollThreadToBottom()
  }
}

function buildHistoryDetailResponse(res: AgentSessionDetailResponse): AgentRunStatusResponse {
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
  return {
    session_id: s.id,
    running: s.status === 'running',
    status: s.status,
    instruction: s.instruction,
    dry_run: Boolean(s.dry_run),
    step_count: Math.max(s.total_steps, steps.length),
    motion_s: 0,
    max_motion_s: 45,
    elapsed_s: 0,
    summary: s.summary,
    error: '',
    steps,
  }
}

async function openHistorySession(sessionId: string): Promise<void> {
  closeMobileSidebar()
  // 若点击的正是当前正在运行（或当前实时视图已持有）的会话，直接切回实时流，绝不锁死在静态历史快照中
  if (
    runStatus.value.session_id === sessionId &&
    (runStatus.value.running || liveTurn.value?.sessionId === sessionId)
  ) {
    historyLoadSeq += 1
    historyView.value = null
    syncLoopIntoTurn(runStatus.value)
    void fetchState()
    agentPoller.kick(false)
    void scrollThreadToBottom()
    return
  }

  const reqSeq = ++historyLoadSeq
  try {
    const res = await api<AgentSessionDetailResponse>(`/api/agent/sessions/${sessionId}`)
    if (reqSeq !== historyLoadSeq) return
    const detail = buildHistoryDetailResponse(res)
    // 请求返回期间实时轮询已同步到同一会话时，同样交由实时视图展示
    if (
      runStatus.value.session_id === detail.session_id &&
      (runStatus.value.running || liveTurn.value?.sessionId === detail.session_id)
    ) {
      historyView.value = null
      syncLoopIntoTurn(runStatus.value)
      void scrollThreadToBottom()
      return
    }
    historyView.value = detail
    if (detail.status === 'running') {
      // 左侧点击了一条刚启动的运行中记录但 runStatus 尚未追上时，立即拉取实时状态接管
      void fetchState()
      agentPoller.kick(false)
    }
    await nextTick()
    chatThreadEl.value?.scrollTo({ top: 0, behavior: 'smooth' })
  } catch (err) {
    if (reqSeq !== historyLoadSeq) return
    message.error(`加载历史会话失败: ${errorMessage(err)}`)
  }
}

function exitHistoryView(): void {
  historyLoadSeq += 1
  historyView.value = null
  void fetchState()
  void scrollThreadToBottom()
}

function startNewChat(): void {
  closeMobileSidebar()
  if (loopRunning.value) return
  historyLoadSeq += 1
  if (runStatus.value.status !== 'idle' && runStatus.value.instruction) {
    clearedRunSignature.value = runSignature(runStatus.value)
  }
  liveTurn.value = null
  historyView.value = null
  instruction.value = ''
  void nextTick(() => {
    composerInputRef.value?.focus?.()
  })
}

function fillPrompt(prompt: string): void {
  if (displayedTurn.value) return
  instruction.value = prompt
  composerInputRef.value?.focus?.()
}

async function fetchState(): Promise<void> {
  if (resetting.value) return
  try {
    const wasRunning = loopRunning.value
    const prevSessionId = runStatus.value.session_id
    const loopData = await api<AgentRunStatusResponse>('/api/agent/run/status')
    if (loopData.status !== 'idle' || runStatus.value.status === 'running') {
      runStatus.value = loopData
      syncLoopIntoTurn(loopData)
    }
    // 1) 若当前 historyView 展示的正好就是正在运行/刚同步的实时会话，立即自动切回实时流，杜绝卡死在「执行中 0 步」
    // 2) 若后台刚启动了全新运行中任务（例如从数采页启动后切回智能体页），自动退出旧的「历史回放」展示实时进度
    if (historyView.value) {
      const hvSid = historyView.value.session_id
      const isSameAsLive = Boolean(hvSid && loopData.session_id && hvSid === loopData.session_id)
      const startedNewLiveRun = Boolean(
        loopData.running && loopData.session_id && loopData.session_id !== prevSessionId,
      )
      if (isSameAsLive || startedNewLiveRun) {
        historyLoadSeq += 1
        historyView.value = null
        syncLoopIntoTurn(loopData)
        void scrollThreadToBottom()
      } else if (historyView.value.status === 'running' && hvSid) {
        // 兜底：若回放中的非当前会话在库里仍标记为 running，持续刷新详情直到终态
        const refreshSeq = historyLoadSeq
        void api<AgentSessionDetailResponse>(`/api/agent/sessions/${hvSid}`)
          .then((detailRes) => {
            if (refreshSeq !== historyLoadSeq || historyView.value?.session_id !== hvSid) return
            historyView.value = buildHistoryDetailResponse(detailRes)
          })
          .catch(() => { /* 忽略 */ })
      }
    }
    const staleSession =
      Boolean(loopData.session_id) &&
      sessions.value.some(
        (s) =>
          s.id === loopData.session_id &&
          (s.status !== loopData.status || s.total_steps !== loopData.step_count),
      )
    const missingActiveSession =
      Boolean(loopData.session_id) &&
      !sessions.value.some((s) => s.id === loopData.session_id)
    const staleRunningInList = sessions.value.some(
      (s) => s.status === 'running' && s.id !== loopData.session_id,
    )
    if ((wasRunning && !loopData.running) || staleSession || missingActiveSession || staleRunningInList) {
      void loadSessions()
    }
  } catch {
    // 轮询失败静默处理
  }
}

const agentPoller = useSmartPoll(fetchState, {
  getIntervalMs: () => (loopRunning.value || historyView.value?.status === 'running' ? 700 : 2500),
})

function onComposerKeydown(e: KeyboardEvent): void {
  if (e.isComposing || e.keyCode === 229) return
  if (e.key === 'Enter' && (!e.shiftKey || e.ctrlKey || e.metaKey)) {
    e.preventDefault()
    if (!loopRunning.value && canSend.value) {
      void startClosedLoop()
    }
  }
}

async function startClosedLoop(): Promise<void> {
  const cmd = instruction.value.trim()
  if (displayedTurn.value || loopRunning.value || !cmd || !canSend.value) return

  historyView.value = null
  clearedRunSignature.value = null
  instruction.value = ''

  const pendingTurn: AgentTurn = {
    key: `turn-${Date.now()}`,
    sessionId: null,
    instruction: cmd,
    running: true,
    status: 'running',
    step_count: 0,
    motion_s: 0,
    elapsed_s: 0,
    summary: '',
    error: '',
    steps: [],
  }
  liveTurn.value = pendingTurn
  void scrollThreadToBottom()

  try {
    await api('/api/agent/run', 'POST', {
      instruction: cmd,
      max_motion_s: 45,
      dry_run: false,
      camera_view: 'wrist_eye_in_hand',
    })
    await fetchState()
    agentPoller.kick(false)
  } catch (err) {
    const errText = errorMessage(err)
    liveTurn.value = {
      ...pendingTurn,
      running: false,
      status: 'error',
      error: `启动失败: ${errText}`,
    }
    message.error(`启动失败: ${errText}`)
  }
}

async function safeResetArm(): Promise<void> {
  resetting.value = true
  try {
    const res = await api<{ ok: boolean; message?: string }>('/api/agent/reset', 'POST')
    message.success(res.message || '机械臂已安全归位')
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
      message.error(`安全归位失败: ${detail}`)
    }
  } finally {
    resetting.value = false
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
  await Promise.all([refreshSharedRobotStatus(false), loadMeta(), loadSessions(), fetchState()])
  agentPoller.start(false)
})
</script>

<style scoped>
/* 全屏无卡片工作区：左侧轻灰边栏 + 右侧纯白对话画布 */
.agent-workspace {
  display: grid;
  grid-template-columns: var(--sidebar-rail-width, 288px) minmax(0, 1fr);
  height: calc(100vh - var(--header-height, 58px));
  background: #ffffff;
  overflow: hidden;
}

/* 左侧边栏（腕部画面 + 最近记录） */
.sidebar-rail {
  display: flex;
  flex-direction: column;
  min-height: 0;
  background: var(--sidebar-rail-bg, #f8f9fb);
  border-right: 1px solid var(--sidebar-rail-border, rgba(15, 23, 42, 0.065));
  overflow: hidden;
}

.rail-vision {
  padding: 14px 16px 12px;
  flex-shrink: 0;
}

.rail-divider {
  height: 1px;
  margin: 0 16px;
  background: var(--sidebar-rail-border, rgba(15, 23, 42, 0.065));
  flex-shrink: 0;
}

.rail-history {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
}

.rail-history-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 12px 16px 8px;
  flex-shrink: 0;
}

.rail-label {
  font-size: 12px;
  font-weight: 600;
  color: #64748b;
  letter-spacing: 0.02em;
}

.rail-head-actions {
  display: flex;
  align-items: center;
  gap: 2px;
}

.rail-icon-btn {
  width: 26px;
  height: 26px;
  border: none;
  border-radius: 7px;
  background: transparent;
  color: #94a3b8;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  font-size: 13px;
  transition: color 0.15s ease, background-color 0.15s ease;
}

.rail-icon-btn:hover {
  color: #0f172a;
  background: rgba(15, 23, 42, 0.055);
}

.session-list {
  flex: 1;
  min-height: 0;
  overflow-y: auto;
  padding: 2px 10px 16px;
  display: flex;
  flex-direction: column;
  gap: 2px;
  scrollbar-width: thin;
  scrollbar-color: rgba(15, 23, 42, 0.12) transparent;
}

.session-list::-webkit-scrollbar {
  width: 4px;
}

.session-list::-webkit-scrollbar-track {
  background: transparent;
}

.session-list::-webkit-scrollbar-thumb {
  background: rgba(15, 23, 42, 0.12);
  border-radius: 999px;
}

.session-row {
  width: 100%;
  text-align: left;
  border: none;
  border-radius: 9px;
  padding: 9px 10px;
  background: transparent;
  cursor: pointer;
  display: flex;
  flex-direction: column;
  gap: 3px;
  transition: background-color 0.14s ease, box-shadow 0.14s ease;
}

.session-row:hover {
  background: rgba(15, 23, 42, 0.045);
}

.session-row.active {
  background: #ffffff;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.06);
}

.session-main {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
}

.session-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  flex-shrink: 0;
  background: #cbd5e1;
}

.session-dot.success { background: #10b981; }
.session-dot.running { background: #2563eb; }
.session-dot.aborted { background: #f59e0b; }
.session-dot.failed,
.session-dot.error { background: #ef4444; }

.session-inst {
  flex: 1;
  min-width: 0;
  font-size: 13px;
  font-weight: 500;
  color: #1e293b;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.session-sub {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding-left: 14px;
  font-size: 11px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.history-empty {
  padding: 28px 18px;
  font-size: 12.5px;
  color: #94a3b8;
}

/* 右侧纯白对话画布 */
.chat-canvas {
  display: flex;
  flex-direction: column;
  min-width: 0;
  min-height: 0;
  background: #ffffff;
}

.chat-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 14px 28px 6px;
  flex-shrink: 0;
}

.header-left,
.header-right {
  display: flex;
  align-items: center;
  gap: 10px;
}

.model-link {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 10px;
  margin-left: -10px;
  border: none;
  background: transparent;
  border-radius: 8px;
  font-size: 13.5px;
  font-weight: 600;
  color: #334155;
  text-decoration: none;
  letter-spacing: -0.01em;
  cursor: pointer;
  transition: background-color 0.15s ease, color 0.15s ease;
}

.model-link:hover:not(:disabled) {
  background: #f1f5f9;
  color: #0f172a;
}

.model-link.warn {
  color: #b45309;
  background: #fffbeb;
}

.model-link.warn:hover:not(:disabled) {
  background: #fef3c7;
  color: #92400e;
}

.model-link.disabled {
  opacity: 0.6;
  cursor: not-allowed;
}

.model-link-label {
  max-width: 240px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.model-caret {
  font-size: 10px;
  opacity: 0.65;
}

.model-option {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 14px;
  min-width: 190px;
}

.model-option-main {
  display: flex;
  flex-direction: column;
  min-width: 0;
}

.model-option-name {
  font-size: 13px;
  font-weight: 500;
  color: #0f172a;
  line-height: 1.3;
}

.model-option-sub {
  font-size: 11px;
  color: #64748b;
  line-height: 1.25;
}

.model-option-check {
  color: #16a34a;
  font-size: 12px;
  flex-shrink: 0;
}

.model-option-warn {
  font-size: 11px;
  color: #d97706;
  flex-shrink: 0;
}

.model-option-empty {
  font-size: 12px;
  color: #94a3b8;
}

.model-option-manage {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 12.5px;
  color: #475569;
}

.warn-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #f59e0b;
}

.calib-warn-link {
  font-size: 12px;
  font-weight: 500;
  color: #b45309;
  padding: 3px 9px;
  border-radius: 999px;
  background: #fffbeb;
  text-decoration: none;
}

.calib-warn-link:hover {
  background: #fef3c7;
}

.replay-tag {
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
}

.text-action-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 4px 10px;
  border: none;
  border-radius: 8px;
  background: transparent;
  font-size: 12.5px;
  font-weight: 500;
  color: #475569;
  cursor: pointer;
  transition: background-color 0.15s ease, color 0.15s ease;
}

.text-action-btn:hover:not(:disabled) {
  background: #f1f5f9;
  color: #0f172a;
}

.text-action-btn:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}

/* 可滚动消息区 */
.chat-scroll {
  flex: 1;
  min-height: 0;
  overflow-y: auto;
  scroll-behavior: smooth;
  scrollbar-width: thin;
  scrollbar-color: rgba(15, 23, 42, 0.1) transparent;
}

.chat-scroll::-webkit-scrollbar {
  width: 5px;
}

.chat-scroll::-webkit-scrollbar-thumb {
  background: rgba(15, 23, 42, 0.1);
  border-radius: 999px;
}

.chat-inner {
  max-width: 760px;
  width: 100%;
  margin: 0 auto;
  padding: 16px 28px 36px;
}

.chat-inner.empty {
  min-height: 100%;
  display: flex;
  flex-direction: column;
  justify-content: center;
}

/* 极简欢迎态 */
.chat-welcome {
  display: flex;
  flex-direction: column;
  align-items: center;
  text-align: center;
  padding-bottom: 40px;
}

.welcome-title {
  margin: 0 0 22px;
  font-family: var(--font-display);
  font-size: 27px;
  font-weight: 600;
  letter-spacing: -0.025em;
  color: #0f172a;
}

.quick-prompts {
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
  gap: 10px;
}

.prompt-chip {
  padding: 8px 15px;
  border-radius: 999px;
  border: 1px solid rgba(15, 23, 42, 0.09);
  background: #ffffff;
  font-size: 13px;
  color: #475569;
  cursor: pointer;
  transition: background-color 0.15s ease, border-color 0.15s ease, color 0.15s ease;
}

.prompt-chip:hover {
  background: #f8fafc;
  border-color: rgba(15, 23, 42, 0.22);
  color: #0f172a;
}

/* 对话回合列表 */
.turn-list {
  display: flex;
  flex-direction: column;
  gap: 32px;
}

.chat-turn {
  display: flex;
  flex-direction: column;
  gap: 18px;
}

.msg-user {
  display: flex;
  justify-content: flex-end;
}

.user-bubble {
  max-width: 76%;
  padding: 11px 17px;
  border-radius: 20px 20px 6px 20px;
  background: #f3f4f6;
  color: #0f172a;
  font-size: 14.5px;
  line-height: 1.55;
  word-break: break-word;
}

.msg-assistant {
  display: flex;
  align-items: flex-start;
  gap: 14px;
}

.assistant-mark {
  width: 30px;
  height: 30px;
  border-radius: 50%;
  border: 1px solid rgba(15, 23, 42, 0.09);
  background: #ffffff;
  color: #0f172a;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 14px;
  flex-shrink: 0;
  margin-top: 1px;
}

.assistant-mark.running {
  border-color: rgba(22, 119, 255, 0.35);
  color: #1677ff;
  box-shadow: 0 0 0 4px rgba(22, 119, 255, 0.08);
}

.assistant-content {
  flex: 1;
  min-width: 0;
}

.assistant-meta {
  display: flex;
  align-items: center;
  gap: 9px;
  flex-wrap: wrap;
  margin-bottom: 12px;
}

.assistant-name {
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
}

.status-pill .status-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #94a3b8;
}

.status-pill.success { color: #059669; }
.status-pill.success .status-dot { background: #10b981; }
.status-pill.running { color: #1677ff; }
.status-pill.running .status-dot { background: #1677ff; }
.status-pill.aborted { color: #d97706; }
.status-pill.aborted .status-dot { background: #f59e0b; }
.status-pill.failed,
.status-pill.error { color: #dc2626; }
.status-pill.failed .status-dot,
.status-pill.error .status-dot { background: #ef4444; }

.meta-stats {
  font-size: 12px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.thinking-row {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 6px 0;
  font-size: 13.5px;
  color: #64748b;
}

.thinking-dots {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}

.thinking-dots i {
  width: 5px;
  height: 5px;
  border-radius: 50%;
  background: #64748b;
  animation: pulseDot 1.2s infinite ease-in-out;
}

.thinking-dots i:nth-child(2) { animation-delay: 0.2s; }
.thinking-dots i:nth-child(3) { animation-delay: 0.4s; }

@keyframes pulseDot {
  0%, 80%, 100% { opacity: 0.22; transform: scale(0.85); }
  40% { opacity: 1; transform: scale(1); }
}

/* 无卡片时间线流程 */
.step-stream {
  display: flex;
  flex-direction: column;
}

.step-item {
  display: grid;
  grid-template-columns: 24px minmax(0, 1fr) auto;
  gap: 14px;
  padding: 8px 0;
}

.step-rail {
  display: flex;
  flex-direction: column;
  align-items: center;
}

.step-index {
  width: 22px;
  height: 22px;
  border-radius: 50%;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 10.5px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
  flex-shrink: 0;
  color: #64748b;
  background: #f1f5f9;
}

.step-index.ok {
  color: #047857;
  background: #ecfdf5;
}

.step-index.done {
  color: #0f172a;
  background: #e2e8f0;
}

.step-index.err {
  color: #b91c1c;
  background: #fef2f2;
}

.rail-line {
  width: 1px;
  flex: 1;
  min-height: 18px;
  margin-top: 6px;
  background: rgba(15, 23, 42, 0.08);
}

.step-item:last-child .rail-line {
  display: none;
}

.step-body {
  min-width: 0;
  padding-bottom: 6px;
}

.step-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 4px;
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

.badge {
  padding: 1px 7px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 500;
}

.badge.ok { color: #047857; background: #ecfdf5; }
.badge.placed { color: #0369a1; background: #f0f9ff; }
.badge.warn { color: #b45309; background: #fffbeb; }
.badge.err { color: #b91c1c; background: #fef2f2; }

.step-timing {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.sep {
  color: #cbd5e1;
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
  transition: color 0.15s ease, background-color 0.15s ease;
}

.args-btn:hover,
.args-btn.open {
  color: #0f172a;
  background: #f1f5f9;
}

.step-reason {
  margin: 0;
  font-size: 13.5px;
  line-height: 1.6;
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
  color: #64748b;
  cursor: pointer;
}

.text-toggle:hover {
  color: #0f172a;
}

.args-drawer {
  display: block;
  margin-top: 6px;
  padding: 7px 10px;
  border-radius: 8px;
  background: #f8fafc;
  font-family: var(--font-mono);
  font-size: 11.5px;
  color: #475569;
  word-break: break-word;
}

.step-error-box {
  margin-top: 6px;
  padding: 7px 10px;
  border-radius: 8px;
  font-size: 12.5px;
  line-height: 1.5;
  color: #b91c1c;
  background: #fef2f2;
  word-break: break-word;
}

.step-foot {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-top: 5px;
  font-size: 11.5px;
  color: #94a3b8;
  font-family: var(--font-mono);
  font-variant-numeric: tabular-nums;
}

.step-media {
  align-self: flex-start;
  padding-top: 2px;
}

.step-thumb {
  width: 82px;
  height: 62px;
  object-fit: cover;
  border-radius: 8px;
  display: block;
  cursor: zoom-in;
  border: 1px solid rgba(15, 23, 42, 0.06);
  transition: transform 0.16s ease, opacity 0.16s ease;
}

.step-thumb:hover {
  transform: scale(1.03);
}

.turn-summary {
  margin-top: 12px;
  padding-top: 12px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  font-size: 14px;
  line-height: 1.65;
  color: #0f172a;
}

.turn-summary.failed,
.turn-summary.error {
  border-top: none;
  padding: 10px 12px;
  border-radius: 10px;
  color: #991b1b;
  background: #fef2f2;
}

.turn-summary.aborted {
  border-top: none;
  padding: 10px 12px;
  border-radius: 10px;
  color: #92400e;
  background: #fffbeb;
}

/* 底部悬浮胶囊输入栏 */
.chat-composer-wrap {
  flex-shrink: 0;
  padding: 6px 28px 18px;
  background: linear-gradient(to top, #ffffff 78%, rgba(255, 255, 255, 0));
}

.chat-composer-inner {
  max-width: 760px;
  width: 100%;
  margin: 0 auto;
}

.composer-pill {
  display: flex;
  align-items: flex-end;
  gap: 10px;
  padding: 9px 10px 9px 18px;
  border-radius: 24px;
  background: #ffffff;
  border: 1px solid rgba(15, 23, 42, 0.12);
  box-shadow: 0 2px 14px rgba(15, 23, 42, 0.045);
  transition: border-color 0.18s ease, box-shadow 0.18s ease;
}

.composer-pill:focus-within {
  border-color: rgba(15, 23, 42, 0.28);
  box-shadow: 0 4px 20px rgba(15, 23, 42, 0.08);
}

.composer-textarea {
  flex: 1;
  padding: 4px 0 !important;
  font-size: 14.5px;
  line-height: 1.55;
  color: #0f172a;
  background: transparent !important;
  resize: none;
}

.composer-btn {
  width: 34px;
  height: 34px;
  border-radius: 50%;
  border: none;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  font-size: 15px;
  cursor: pointer;
  transition: background-color 0.15s ease, transform 0.12s ease, opacity 0.15s ease;
}

.composer-btn:not(:disabled):active {
  transform: scale(0.94);
}

.composer-btn.send {
  background: #0f172a;
  color: #ffffff;
}

.composer-btn.send:hover:not(:disabled) {
  background: #1e293b;
}

.composer-btn.send:disabled {
  background: #e2e8f0;
  color: #94a3b8;
  cursor: not-allowed;
}

.composer-btn.stop {
  background: #ef4444;
  color: #ffffff;
}

.composer-btn.stop:hover {
  background: #dc2626;
}

.composer-caption {
  margin-top: 7px;
  text-align: center;
  font-size: 11.5px;
  color: #94a3b8;
}

.composer-caption.warn {
  color: #b45309;
}

/* 单任务对话结束/运行中底部状态栏（禁止连续对话） */
.single-task-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 14px;
  padding: 10px 14px 10px 18px;
  border-radius: 999px;
  background: #f8f9fb;
  border: 1px solid rgba(15, 23, 42, 0.075);
}

.single-task-hint {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  font-size: 13px;
  color: #64748b;
}

.live-pulse-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #1677ff;
  box-shadow: 0 0 0 3px rgba(22, 119, 255, 0.16);
}

.bar-action-btn {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 32px;
  padding: 0 14px;
  border-radius: 999px;
  border: 1px solid rgba(15, 23, 42, 0.12);
  background: #ffffff;
  color: #0f172a;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  flex-shrink: 0;
  transition: background-color 0.15s ease, border-color 0.15s ease, transform 0.12s ease;
}

.bar-action-btn:hover {
  background: #f1f5f9;
}

.bar-action-btn:active {
  transform: scale(0.97);
}

.bar-action-btn.primary {
  border-color: #0f172a;
  background: #0f172a;
  color: #ffffff;
}

.bar-action-btn.primary:hover {
  background: #1e293b;
}

.bar-action-btn.danger {
  border-color: #ef4444;
  background: #ef4444;
  color: #ffffff;
}

.bar-action-btn.danger:hover {
  background: #dc2626;
}

.preview-full {
  width: 100%;
  display: block;
  border-radius: 10px;
}

@media (max-width: 900px) {
  .agent-workspace {
    grid-template-columns: minmax(0, 1fr);
    height: calc(100dvh - 92px);
    overflow: hidden;
  }
  .chat-canvas {
    min-width: 0;
    min-height: 0;
    height: 100%;
  }
  .chat-header {
    flex-wrap: wrap;
    gap: 8px;
    padding: 10px 12px;
  }
  .chat-inner,
  .chat-composer-wrap {
    padding-left: 12px;
    padding-right: 12px;
  }
}
</style>
