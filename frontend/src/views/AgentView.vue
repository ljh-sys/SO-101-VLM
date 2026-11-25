<template>
  <AppHeader :connected="connected" :status-text="connected ? '串口已连接' : '未连接'">
    <a-space :size="8">
      <a-button size="small" :disabled="!connected || busy" :loading="resetting" @click="safeResetArm">
        安全归位
      </a-button>
      <a-button size="small" :disabled="!connected || busy" :loading="parking" @click="parkArm">
        让开视野
      </a-button>
      <a-button size="small" danger type="primary" :disabled="!connected && !loopRunning" @click="emergencyStop">
        急停
      </a-button>
    </a-space>
  </AppHeader>

  <main class="page agent-page">
    <div class="agent-layout">
      <!-- 左栏（桌面端吸顶）：实时视觉 + 真实位姿 + 完整手控微调 -->
      <aside class="left-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">实时视觉</span>
              <a-tag :color="cameraOnline ? 'green' : 'default'" class="compact-tag">
                {{ cameraOnline ? `${camDevice} · ${camRotation}°` : '载入中' }}
              </a-tag>
            </div>
          </template>
          <template #extra>
            <a-button size="small" type="text" @click="refreshCamera">刷新</a-button>
          </template>

          <div class="camera-stage">
            <img
              ref="cameraImg"
              class="camera-stream"
              :src="streamUrl"
              alt="实时相机画面"
              @load="cameraOnline = true"
              @error="cameraOnline = false"
            >
          </div>
        </a-card>

        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">末端状态 (TCP)</span>
              <a-tag v-if="holding" color="success" class="compact-tag">已夹持 Holding</a-tag>
              <a-tag v-else-if="gripperOpen" color="blue" class="compact-tag">张开 {{ gripperPct }}%</a-tag>
              <a-tag v-else color="orange" class="compact-tag">未持物 {{ gripperPct }}%</a-tag>
            </div>
          </template>
          <template #extra>
            <a-button size="small" type="link" @click="showManualJog = !showManualJog">
              {{ showManualJog ? '收起微调' : '手动微调' }}
            </a-button>
          </template>

          <div class="coord-grid">
            <div class="coord-box">
              <span class="coord-label">X 前方</span>
              <span class="coord-val">{{ cartesian.x }}<small>mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Y +左/-右</span>
              <span class="coord-val">{{ cartesian.y }}<small>mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Z 高度</span>
              <span class="coord-val">{{ cartesian.z }}<small>mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Pitch</span>
              <span class="coord-val">{{ posePitch }}<small>°</small></span>
            </div>
          </div>

          <div class="quick-bar">
            <span class="cruise-meta">
              巡航 {{ cruiseHeightZ.toFixed(1) }}mm · 抓取 {{ graspHeightZ.toFixed(1) }}mm
            </span>
            <a-button
              size="small"
              :disabled="!connected || busy"
              :loading="descendingCruise"
              @click="descendToCruise"
            >
              移至巡航
            </a-button>
          </div>

          <!-- 可折叠：全向点动 + 增量上下遥控 + 快捷抓取/抬起 -->
          <div v-if="showManualJog" class="jog-drawer">
            <div class="jog-drawer-head">
              <span class="jog-label">微调步长</span>
              <a-radio-group v-model:value="stepDistance" size="small">
                <a-radio-button :value="5">5mm</a-radio-button>
                <a-radio-button :value="10">10mm</a-radio-button>
                <a-radio-button :value="20">20mm</a-radio-button>
                <a-radio-button :value="30">30mm</a-radio-button>
              </a-radio-group>
            </div>

            <div class="jog-grid">
              <div class="jog-dpad">
                <div class="dpad-row">
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '向前'" @click="manualMove('向前')">向前 ↑</a-button>
                </div>
                <div class="dpad-row">
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '向左'" @click="manualMove('向左')">← 左</a-button>
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '向右'" @click="manualMove('向右')">右 →</a-button>
                </div>
                <div class="dpad-row">
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '向后'" @click="manualMove('向后')">向后 ↓</a-button>
                </div>
              </div>

              <div class="jog-vertical">
                <div class="gripper-buttons">
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '向上'" @click="manualMove('向上')">上升 ▲</a-button>
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '向下'" @click="manualMove('向下')">下降 ▼</a-button>
                </div>
                <div class="gripper-buttons">
                  <a-button size="small" type="dashed" :disabled="!connected || busy" :loading="jogAction === '下探'" @click="manualMove('下探')">至抓取深</a-button>
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '抬起'" @click="manualMove('抬起')">至安全高</a-button>
                </div>
                <div class="gripper-buttons">
                  <a-button size="small" type="primary" :disabled="!connected || busy" :loading="jogAction === '闭爪'" @click="manualMove('闭爪')">闭爪</a-button>
                  <a-button size="small" :disabled="!connected || busy" :loading="jogAction === '张爪'" @click="manualMove('张爪')">张爪</a-button>
                </div>
              </div>
            </div>
          </div>
        </a-card>
      </aside>

      <!-- 右栏：任务控制台 + 实时/历史监控 + 最近记录 -->
      <section class="right-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">视觉闭环控制</span>
              <a-tag :color="llmReady ? 'blue' : 'warning'" class="compact-tag">
                {{ llmReady ? llmModel : '未配置 API Key' }}
              </a-tag>
              <a-tag v-if="loopRunning" color="processing" class="compact-tag">
                第 {{ runStatus.step_count }}/{{ runStatus.max_steps }} 步
              </a-tag>
            </div>
          </template>
          <template #extra>
            <div class="preset-chips">
              <a-tag class="chip" color="blue" @click="setInstruction('观察桌面画面，对准并抓起目标小球，确认稳稳夹住后垂直抬起')">
                抓球抬起
              </a-tag>
              <a-tag class="chip" color="cyan" @click="setInstruction('把桌上的目标物体抓起来放到机械臂左侧桌面上')">
                抓放左侧
              </a-tag>
              <a-tag class="chip" @click="setInstruction('只调整机械臂到目标物体正上方悬停，不要闭爪')">
                悬停对准
              </a-tag>
              <RouterLink to="/settings?tab=llm" class="cfg-link">模型设置</RouterLink>
            </div>
          </template>

          <a-textarea
            v-model:value="instruction"
            :rows="2"
            :disabled="loopRunning"
            placeholder="输入抓取或操作指令，例如：抓起前方黄色小球并抬起"
            class="instruction-box"
          />

          <div class="control-footer">
            <div class="options-row">
              <a-select v-model:value="cameraView" size="small" style="width: 170px" :disabled="loopRunning">
                <a-select-option value="front_facing">正前对拍 (桌面回望底座)</a-select-option>
                <a-select-option value="top_down_base_bottom">高空俯视 (底座在下)</a-select-option>
                <a-select-option value="top_down_base_top">高空俯视 (底座在上)</a-select-option>
                <a-select-option value="side_left">左侧旁视</a-select-option>
                <a-select-option value="side_right">右侧旁视</a-select-option>
              </a-select>
              <span class="opt-item">
                步数 <a-input-number v-model:value="maxSteps" :min="3" :max="30" size="small" style="width: 58px" :disabled="loopRunning" />
              </span>
              <a-checkbox v-model:checked="dryRun" :disabled="loopRunning">仿真试跑</a-checkbox>
              <a-checkbox v-model:checked="autoCruise" :disabled="loopRunning">先至巡航</a-checkbox>
            </div>

            <a-button
              v-if="loopRunning"
              danger
              type="primary"
              @click="emergencyStop"
            >
              急停中断
            </a-button>
            <a-button
              v-else
              type="primary"
              :disabled="!instruction.trim() || !llmReady || (!connected && !dryRun)"
              @click="startClosedLoop"
            >
              <template #icon><ThunderboltOutlined /></template>
              {{ dryRun ? '启动仿真' : '开始执行' }}
            </a-button>
          </div>
        </a-card>

        <a-card v-if="displayedStatus.status !== 'idle'" :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="card-head">
              <span class="card-title">{{ historyView ? '历史记录回放' : '执行监控' }}</span>
              <a-tag :color="statusColor(displayedStatus.status)" class="compact-tag">
                {{ statusLabel(displayedStatus.status) }}
              </a-tag>
              <a-tag v-if="displayedStatus.dry_run" color="purple" class="compact-tag">仿真</a-tag>
            </div>
          </template>
          <template #extra>
            <a-space :size="8">
              <span class="metrics-text">
                {{ displayedStatus.step_count }}/{{ displayedStatus.max_steps }} 步
                <template v-if="!historyView">
                  · 运动 {{ displayedStatus.motion_s }}s · 总耗时 {{ displayedStatus.elapsed_s }}s
                </template>
              </span>
              <a-button v-if="historyView" size="small" type="link" @click="historyView = null">返回最新</a-button>
            </a-space>
          </template>

          <a-alert
            v-if="displayedStatus.summary || displayedStatus.error"
            :type="displayedStatus.status === 'success' ? 'success' : (displayedStatus.status === 'running' ? 'info' : 'warning')"
            show-icon
            :message="displayedStatus.summary || displayedStatus.error"
            style="margin-bottom: 12px"
          />

          <div v-if="displayedStatus.steps.length === 0 && displayedStatus.running" class="waiting-step">
            正在抓取实拍画面并请求大模型首轮决策...
          </div>

          <a-timeline v-else class="loop-timeline">
            <a-timeline-item
              v-for="s in displayedStatus.steps"
              :key="s.step"
              :color="s.blocked ? 'red' : (s.holding ? 'green' : (s.tool === 'done' ? 'blue' : 'gray'))"
            >
              <div class="step-card">
                <div class="step-header">
                  <div class="step-title-group">
                    <span class="step-num">Step {{ s.step }}</span>
                    <a-tag :color="s.tool === 'no_tool' ? 'warning' : 'geekblue'" class="compact-tag">{{ s.tool }}</a-tag>
                    <code v-if="formatArgs(s.args)" class="step-args">{{ formatArgs(s.args) }}</code>
                  </div>
                  <div class="step-badges">
                    <a-tag v-if="s.holding" color="success" class="compact-tag">已夹住</a-tag>
                    <a-tag v-if="s.blocked" color="error" class="compact-tag">受阻</a-tag>
                    <a-tag v-if="s.result && s.result.unreachable" color="warning" class="compact-tag">不可达</a-tag>
                    <a-tag
                      v-if="mismatchVal(s.result) > 5"
                      color="orange"
                      class="compact-tag"
                    >
                      偏差 {{ mismatchVal(s.result) }}mm
                    </a-tag>
                    <span class="step-latency">
                      思考 {{ s.latency_ms }}ms<template v-if="s.move_s !== undefined"> · 运动 {{ s.move_s }}s</template>
                    </span>
                  </div>
                </div>

                <div class="step-body">
                  <div class="step-info-col">
                    <div class="step-thought-wrap">
                      <div class="step-thought" :class="{ expanded: expandedThoughts[s.step] }">
                        {{ s.thought }}
                      </div>
                      <button
                        v-if="thoughtNeedsToggle(s.thought)"
                        type="button"
                        class="thought-toggle"
                        @click="toggleThought(s.step)"
                      >
                        {{ expandedThoughts[s.step] ? '收起' : '展开全文' }}
                      </button>
                    </div>
                    <div class="step-coord">
                      实到 ({{ s.xyz.x }}, {{ s.xyz.y }}, {{ s.xyz.z }}) mm
                      <span v-if="s.result && (s.result.achieved as Record<string, unknown> | undefined)?.gripper_pct !== undefined">
                        · 开度 {{ (s.result.achieved as Record<string, unknown>).gripper_pct }}%
                      </span>
                      <span v-else-if="s.result && s.result.gripper_pct !== undefined">
                        · 开度 {{ s.result.gripper_pct }}%
                      </span>
                    </div>
                  </div>
                  <img
                    v-if="s.image_url"
                    :src="s.image_url"
                    class="step-thumb"
                    alt="本步视觉帧"
                    title="点击查看大图"
                    @click="previewImageUrl = s.image_url"
                  >
                </div>
              </div>
            </a-timeline-item>
          </a-timeline>
        </a-card>

        <a-card v-if="sessions.length" :bordered="false" size="small" class="panel-card">
          <template #title>
            <span class="card-title">最近运行记录</span>
          </template>
          <template #extra>
            <a-button size="small" type="link" @click="loadSessions">刷新</a-button>
          </template>
          <div class="session-list">
            <div
              v-for="item in sessions"
              :key="item.id"
              class="session-row"
              :class="{ active: historyView?.session_id === item.id }"
              @click="openHistorySession(item.id)"
            >
              <div class="session-main">
                <a-tag :color="statusColor(item.status)" class="compact-tag">{{ statusLabel(item.status) }}</a-tag>
                <a-tag v-if="item.dry_run" color="purple" class="compact-tag">仿真</a-tag>
                <span class="session-inst">{{ item.instruction }}</span>
              </div>
              <div class="session-meta">
                <span>{{ item.model_name }}</span>
                <span>{{ item.total_steps }} 步</span>
                <span class="session-time">{{ item.started_at }}</span>
              </div>
            </div>
          </div>
        </a-card>
      </section>
    </div>

    <a-modal v-model:open="previewOpen" :footer="null" title="视觉输入帧" width="680px">
      <img v-if="previewImageUrl" :src="previewImageUrl" style="width: 100%; border-radius: 6px" alt="视觉输入帧大图">
    </a-modal>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  Alert as AAlert,
  App as AntApp,
  Button as AButton,
  Card as ACard,
  Checkbox as ACheckbox,
  InputNumber as AInputNumber,
  Modal as AModal,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Select as ASelect,
  SelectOption as ASelectOption,
  Space as ASpace,
  Tag as ATag,
  Textarea as ATextarea,
  Timeline as ATimeline,
  TimelineItem as ATimelineItem,
} from 'ant-design-vue'
import { ThunderboltOutlined } from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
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
  SettingsResponse,
  StatusResponse,
} from '../types'

const { message } = AntApp.useApp()

const connected = ref(false)
const cameraOnline = ref(true)
const camDevice = ref('/dev/video0')
const camRotation = ref(0)
const streamUrl = ref('/api/camera/stream?device=/dev/video0&rotate=0')

const llmModel = ref('')
const llmReady = ref(false)

const cartesian = ref({ x: 0, y: 0, z: 0 })
const posePitch = ref(90)
const gripperOpen = ref(true)
const gripperPct = ref(100)
const holding = ref(false)

const showManualJog = ref(false)
const stepDistance = ref(10)
const jogAction = ref<string | null>(null)
const resetting = ref(false)
const parking = ref(false)
const descendingCruise = ref(false)

const cruiseHeightZ = ref<number>(70.0)
const graspHeightZ = ref<number>(12.0)

const instruction = ref('观察桌面画面，对准并抓起目标小球，确认稳稳夹住后垂直抬起')
const cameraView = ref('front_facing')
const maxSteps = ref(15)
const dryRun = ref(false)
const autoCruise = ref(true)

const previewImageUrl = ref<string | null>(null)
const previewOpen = computed({
  get: () => Boolean(previewImageUrl.value),
  set: (v: boolean) => {
    if (!v) previewImageUrl.value = null
  },
})

const runStatus = ref<AgentRunStatusResponse>({
  session_id: null,
  running: false,
  status: 'idle',
  instruction: '',
  dry_run: false,
  step_count: 0,
  max_steps: 15,
  motion_s: 0,
  max_motion_s: 45,
  elapsed_s: 0,
  summary: '',
  error: '',
  steps: [],
})

const historyView = ref<AgentRunStatusResponse | null>(null)
const sessions = ref<AgentSessionRecord[]>([])
const expandedThoughts = ref<Record<number, boolean>>({})

function thoughtNeedsToggle(text: string): boolean {
  return Boolean(text && (text.length > 75 || text.includes('\n')))
}

function toggleThought(step: number): void {
  expandedThoughts.value[step] = !expandedThoughts.value[step]
}

const displayedStatus = computed(() => historyView.value || runStatus.value)
const loopRunning = computed(() => runStatus.value.running)
const busy = computed(
  () =>
    loopRunning.value ||
    jogAction.value !== null ||
    resetting.value ||
    parking.value ||
    descendingCruise.value
)

function statusColor(status: string): string {
  switch (status) {
    case 'running':
      return 'processing'
    case 'success':
      return 'success'
    case 'aborted':
      return 'warning'
    case 'failed':
    case 'error':
      return 'error'
    default:
      return 'default'
  }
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

let pollTimer: ReturnType<typeof setTimeout> | null = null
let unmounted = false

function updateStreamUrl(): void {
  const dev = encodeURIComponent(camDevice.value || '/dev/video0')
  streamUrl.value = `/api/camera/stream?device=${dev}&rotate=${camRotation.value}&t=${Date.now()}`
}

function refreshCamera(): void {
  updateStreamUrl()
}

function setInstruction(text: string): void {
  instruction.value = text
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

async function loadMeta(): Promise<void> {
  try {
    const [cfg, llm] = await Promise.all([
      api<SettingsResponse>('/api/settings'),
      api<LlmConfigResponse>('/api/llm/config'),
    ])
    camDevice.value = cfg.camera_device || '/dev/video0'
    camRotation.value = cfg.camera_rotation ?? 0
    updateStreamUrl()
    llmModel.value = llm.model
    llmReady.value = llm.api_key_set
  } catch {
    // keep defaults
  }
}

async function loadSessions(): Promise<void> {
  try {
    const res = await api<AgentSessionsResponse>('/api/agent/sessions')
    sessions.value = res.sessions || []
  } catch {
    // silent
  }
}

async function openHistorySession(sessionId: string): Promise<void> {
  try {
    const res = await api<AgentSessionDetailResponse>(`/api/agent/sessions/${sessionId}`)
    const s = res.session
    const steps: AgentLoopStep[] = res.steps.map((row) => {
      let parsedArgs: Record<string, unknown> = {}
      let parsedRes: Record<string, unknown> = {}
      try { parsedArgs = JSON.parse(row.tool_args || '{}') } catch { /* noop */ }
      try { parsedRes = JSON.parse(row.result || '{}') } catch { /* noop */ }
      return {
        step: row.step_index,
        tool: row.tool_name,
        args: parsedArgs,
        thought: row.thought,
        result: parsedRes,
        xyz: { x: row.tcp_x, y: row.tcp_y, z: row.tcp_z },
        holding: Boolean(row.holding),
        blocked: Boolean(row.blocked),
        latency_ms: row.latency_ms,
      }
    })
    historyView.value = {
      session_id: s.id,
      running: false,
      status: s.status,
      instruction: s.instruction,
      dry_run: Boolean(s.dry_run),
      step_count: s.total_steps,
      max_steps: s.total_steps || steps.length,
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
  // 正在执行手控/归位/让位时不抢串口状态查询
  if (jogAction.value || resetting.value || parking.value || descendingCruise.value) return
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
      if (stateData.cruise_height_z !== undefined) cruiseHeightZ.value = stateData.cruise_height_z
      if (stateData.grasp_height_z !== undefined) graspHeightZ.value = stateData.grasp_height_z
    }

    const loopData = await api<AgentRunStatusResponse>('/api/agent/run/status')
    if (loopData.status !== 'idle' || runStatus.value.status === 'running') {
      runStatus.value = loopData
    }
    if (wasRunning && !loopData.running) {
      void loadSessions()
    }
  } catch {
    // Silent polling failure handling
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

async function startClosedLoop(): Promise<void> {
  if (loopRunning.value) return
  historyView.value = null
  try {
    await api('/api/agent/run', 'POST', {
      instruction: instruction.value.trim(),
      max_steps: maxSteps.value,
      max_motion_s: 45,
      dry_run: dryRun.value,
      auto_cruise: autoCruise.value,
      camera_view: cameraView.value,
    })
    message.success(dryRun.value ? '已启动仿真闭环' : '已启动闭环抓取')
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

async function parkArm(): Promise<void> {
  parking.value = true
  try {
    const res = await api<{ ok: boolean; message?: string }>('/api/agent/park', 'POST')
    message.success(res.message || '机械臂已让开视野')
  } catch (err) {
    message.error(`让位失败: ${errorMessage(err)}`)
  } finally {
    parking.value = false
    await fetchState()
  }
}

async function descendToCruise(): Promise<void> {
  descendingCruise.value = true
  try {
    const res = await api<{ ok: boolean; new_xyz: { x: number; y: number; z: number } }>(
      '/api/agent/cruise_descend',
      'POST'
    )
    if (res.ok) {
      message.success(`已移至巡航高度 (Z=${res.new_xyz.z.toFixed(1)} mm)`)
    }
  } catch (err) {
    message.error(`移动失败: ${errorMessage(err)}`)
  } finally {
    descendingCruise.value = false
    await fetchState()
  }
}

async function manualMove(action: string): Promise<void> {
  if (busy.value) return
  jogAction.value = action
  try {
    const val = action.includes('爪') || action === '下探' || action === '抬起' ? 0 : stepDistance.value
    const res = await api<ManualCommandResponse>('/api/agent/manual_command', 'POST', {
      action,
      value_mm: val,
    })
    message.success(res.description)
    cartesian.value = res.after
    if (res.holding !== undefined) holding.value = res.holding
    if (action.includes('张爪') || action.includes('松爪') || action === '下探') gripperOpen.value = true
    if (action.includes('闭爪') || action.includes('抓爪') || action === '抬起') gripperOpen.value = false
  } catch (err) {
    message.error(`执行失败: ${errorMessage(err)}`)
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
  await Promise.all([loadMeta(), loadSessions(), fetchState()])
  scheduleNextPoll()
})

onBeforeUnmount(() => {
  unmounted = true
  if (pollTimer) clearTimeout(pollTimer)
})
</script>

<style scoped>
.agent-layout {
  display: grid;
  grid-template-columns: 440px minmax(0, 1fr);
  gap: 16px;
  align-items: start;
}

.left-col {
  position: sticky;
  top: 74px;
}

.panel-card {
  margin-bottom: 14px;
}

.card-head {
  display: flex;
  align-items: center;
  gap: 8px;
}

.card-title {
  font-weight: 600;
  font-size: 14px;
}

.compact-tag {
  margin-inline-end: 0;
}

.cfg-link {
  font-size: 12px;
  margin-left: 4px;
}

.camera-stage {
  background: #111;
  border-radius: 6px;
  overflow: hidden;
  aspect-ratio: 4 / 3;
  display: flex;
  align-items: center;
  justify-content: center;
}

.camera-stream {
  width: 100%;
  height: 100%;
  object-fit: contain;
}

.coord-grid {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 8px;
  margin-bottom: 10px;
}

.coord-box {
  background: var(--surface-muted);
  border: 1px solid var(--border);
  border-radius: 6px;
  padding: 6px 4px;
  text-align: center;
}

.coord-label {
  display: block;
  font-size: 11px;
  color: var(--text-tertiary);
}

.coord-val {
  font-size: 15px;
  font-weight: 700;
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.coord-val small {
  font-size: 10px;
  color: var(--text-tertiary);
  font-weight: 400;
  margin-left: 1px;
}

.quick-bar {
  display: flex;
  justify-content: space-between;
  align-items: center;
  padding: 6px 10px;
  background: var(--surface-muted);
  border-radius: 6px;
  font-size: 12px;
  color: var(--text-secondary);
}

.jog-drawer {
  margin-top: 10px;
  padding-top: 10px;
  border-top: 1px dashed var(--border);
}

.jog-drawer-head {
  display: flex;
  justify-content: space-between;
  align-items: center;
  margin-bottom: 8px;
}

.jog-label {
  font-size: 12px;
  color: var(--text-secondary);
}

.jog-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 10px;
  align-items: center;
}

.jog-dpad {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 4px;
}

.dpad-row {
  display: flex;
  gap: 4px;
}

.jog-vertical {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.gripper-buttons {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
}

.preset-chips {
  display: flex;
  align-items: center;
  gap: 6px;
}

.chip {
  cursor: pointer;
  user-select: none;
  margin-inline-end: 0;
}

.instruction-box {
  margin-bottom: 10px;
}

.control-footer {
  display: flex;
  justify-content: space-between;
  align-items: center;
  flex-wrap: wrap;
  gap: 10px;
}

.options-row {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 10px;
  font-size: 13px;
}

.opt-item {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  color: var(--text-secondary);
}

.metrics-text {
  font-size: 12px;
  color: var(--text-secondary);
  font-variant-numeric: tabular-nums;
}

.waiting-step {
  padding: 24px;
  text-align: center;
  color: var(--text-tertiary);
}

.loop-timeline {
  margin-top: 12px;
}

.step-card {
  background: var(--surface-muted);
  border: 1px solid var(--border);
  border-radius: 8px;
  padding: 10px 12px;
}

.step-header {
  display: flex;
  justify-content: space-between;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  margin-bottom: 6px;
}

.step-title-group {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  min-width: 0;
  flex: 1;
}

.step-num {
  font-weight: 700;
  color: var(--text);
  white-space: nowrap;
  flex-shrink: 0;
}

.step-args {
  background: #eaf0f6;
  padding: 1px 6px;
  border-radius: 4px;
  font-size: 12px;
  color: #334155;
  word-break: break-word;
  overflow-wrap: anywhere;
  max-width: 100%;
}

.step-badges {
  display: flex;
  align-items: center;
  gap: 4px;
}

.step-latency {
  font-size: 11px;
  color: var(--text-tertiary);
  margin-left: 4px;
}

.step-body {
  display: flex;
  justify-content: space-between;
  align-items: flex-start;
  gap: 12px;
}

.step-info-col {
  flex: 1;
  min-width: 0;
}

.step-thought-wrap {
  margin-bottom: 4px;
}

.step-thought {
  font-size: 13px;
  color: #334155;
  line-height: 1.5;
  display: -webkit-box;
  -webkit-line-clamp: 2;
  -webkit-box-orient: vertical;
  overflow: hidden;
  word-break: break-word;
}

.step-thought.expanded {
  display: block;
  overflow: visible;
}

.thought-toggle {
  margin-top: 2px;
  padding: 0;
  border: 0;
  background: transparent;
  color: #1677ff;
  font-size: 12px;
  cursor: pointer;
}

.step-coord {
  font-size: 12px;
  color: var(--text-secondary);
  font-variant-numeric: tabular-nums;
}

.step-thumb {
  width: 112px;
  height: 84px;
  object-fit: cover;
  border-radius: 4px;
  border: 1px solid #cbd5e1;
  flex-shrink: 0;
  cursor: zoom-in;
}

.session-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.session-row {
  display: flex;
  justify-content: space-between;
  align-items: center;
  gap: 12px;
  padding: 8px 10px;
  border: 1px solid var(--border);
  border-radius: 6px;
  cursor: pointer;
  transition: background-color 0.15s ease, border-color 0.15s ease;
}

.session-row:hover,
.session-row.active {
  background: #f5f9ff;
  border-color: #91caff;
}

.session-main {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
  flex: 1;
}

.session-inst {
  font-size: 13px;
  color: var(--text);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.session-meta {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 12px;
  color: var(--text-tertiary);
  flex-shrink: 0;
}

.session-time {
  font-variant-numeric: tabular-nums;
}

@media (max-width: 1024px) {
  .agent-layout {
    grid-template-columns: 1fr;
  }
  .left-col {
    position: static;
  }
  .session-row {
    flex-direction: column;
    align-items: flex-start;
  }
}
</style>
