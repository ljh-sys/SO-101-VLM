<template>
  <AppHeader :connected="connected" :status-text="statusText">
    <template v-if="connected">
      <a-button
        :type="teachMode ? 'primary' : 'default'"
        @click="toggleTeachMode"
      >{{ teachMode ? '退出示教模式' : '进入示教模式' }}</a-button>
      <a-button danger ghost @click="disconnect">断开</a-button>
    </template>
    <template v-else>
      <a-button @click="goSettings">串口设置</a-button>
    </template>
  </AppHeader>

  <main class="page">
    <a-alert
      v-if="!connected"
      class="notice-alert"
      type="info"
      show-icon
      message="机械臂尚未连接"
      description="请先到「设置 - 串口配置」选择端口并连接机械臂,然后返回本页进行示教。"
    />

    <div v-if="servoErrors.length" class="servo-error-bar">
      <a-alert
        type="error"
        show-icon
        message="舵机异常"
        :description="servoErrors.join('；')"
      />
      <a-button size="small" danger :disabled="!connected" @click="recoverFaulted">恢复故障</a-button>
    </div>

    <a-alert
      v-if="teachMode"
      class="teaching-alert"
      type="success"
      show-icon
      message="示教模式已开启"
      description="所有舵机力矩已释放，可以直接用手扶着机械臂摆位；摆好姿态后点击「记录当前位姿」进行保存。"
    />

    <div class="teach-layout">
      <section class="side-column">
        <a-card title="当前位姿" :bordered="false">
          <a-descriptions v-if="poseEntries.length" :column="1" size="small" bordered>
            <a-descriptions-item
              v-for="entry in poseEntries"
              :key="entry.sid"
              :label="`${entry.sid}. ${entry.label}`"
            >
              <span class="pose-num">{{ entry.position ?? '--' }}</span>
            </a-descriptions-item>
          </a-descriptions>
          <a-empty v-else description="串口未连接或未发现舵机" />

          <a-button
            class="record-btn"
            type="primary"
            size="large"
            block
            :disabled="!canRecord"
            @click="openRecord"
          >记录当前位姿</a-button>
        </a-card>
      </section>

      <section>
        <a-card title="示教动作序列" :bordered="false">
          <a-empty v-if="!actions.length" description="还没有示教动作，请先调整姿态并点击「记录当前位姿」" />

          <div v-else class="action-list">
            <a-card
              v-for="(action, index) in actions"
              :key="action.id"
              class="action-item"
              :class="{ active: activeActionId === action.id }"
              :bordered="false"
              size="small"
            >
              <div class="action-head">
                <span class="index">{{ index + 1 }}</span>
                <span class="action-name">{{ action.name }}</span>
                <a-tag v-if="action.locked" color="gold">固定初始位</a-tag>
                <div class="action-buttons">
                  <a-tooltip title="执行动作" placement="top">
                    <a-button
                      type="primary"
                      shape="circle"
                      size="middle"
                      class="icon-btn-run"
                      :disabled="teachMode || !connected || servoErrors.length > 0"
                      @click="goto(action)"
                    >
                      <template #icon><CaretRightOutlined /></template>
                    </a-button>
                  </a-tooltip>

                  <a-tooltip title="用当前位姿覆盖" placement="top">
                    <a-button
                      shape="circle"
                      size="middle"
                      class="icon-btn"
                      :disabled="!connected"
                      @click="capture(action)"
                    >
                      <template #icon><CameraOutlined /></template>
                    </a-button>
                  </a-tooltip>

                  <a-tooltip title="重命名" placement="top">
                    <a-button
                      shape="circle"
                      size="middle"
                      class="icon-btn"
                      @click="openRename(action)"
                    >
                      <template #icon><EditOutlined /></template>
                    </a-button>
                  </a-tooltip>

                  <a-tooltip v-if="!action.locked" title="删除动作" placement="top">
                    <a-button
                      shape="circle"
                      size="middle"
                      danger
                      class="icon-btn"
                      @click="remove(action)"
                    >
                      <template #icon><DeleteOutlined /></template>
                    </a-button>
                  </a-tooltip>
                </div>
              </div>
              <div class="position-tags">
                <a-tag v-for="sid in sortedPositionKeys(action.positions)" :key="sid">
                  {{ JOINT_SHORT_LABELS[Number(sid)] || sid }}: {{ action.positions[sid] }}
                </a-tag>
              </div>
            </a-card>
          </div>

          <div class="playbar">
            <div class="speed-control">
              <span class="play-label" title="设置机械臂所有动作执行与播放的运行速度">运行速度</span>
              <a-slider
                v-model:value="speedPercent"
                :min="1"
                :max="100"
                :tip-formatter="(v?: number) => (v != null ? `${v}%` : '')"
                :disabled="savingSpeed || playStatus.running || teachMode"
                style="width: 120px; margin: 0 4px;"
                @after-change="onSpeedChange"
              />
              <a-tooltip :title="speedPercent === 100 ? '当前为 100% 最高速' : '点击快捷重置为 100%（最高速）'">
                <a-tag
                  :color="speedPercent === 100 ? 'blue' : 'cyan'"
                  class="speed-tag"
                  @click="resetSpeed"
                >
                  {{ speedPercent }}%
                </a-tag>
              </a-tooltip>
            </div>

            <a-divider type="vertical" style="height: 20px; margin: 0 4px;" />

            <span class="play-label">间隔(ms)</span>
            <a-input-number v-model:value="intervalMs" :min="100" :max="20000" :step="100" style="width: 100px" />
            <span class="play-label">循环</span>
            <a-input-number v-model:value="loops" :min="1" :max="50" style="width: 75px" />
            <a-button
              type="primary"
              :disabled="playStatus.running || teachMode || !connected || !actions.length || servoErrors.length > 0"
              @click="play"
            >播放</a-button>
            <a-button :disabled="!playStatus.running" @click="stopPlay">停止</a-button>
            <a-progress
              class="play-progress"
              :percent="progressPct"
              :show-info="false"
              :status="playStatus.error ? 'exception' : 'normal'"
            />
            <span class="play-text">{{ playText }}</span>
          </div>
        </a-card>
      </section>
    </div>
  </main>

  <a-modal
    v-model:open="dialogOpen"
    :title="dialogMode === 'record' ? '为这个位姿命名' : '重命名动作'"
    :mask-closable="false"
    ok-text="确定"
    cancel-text="取消"
    @ok="confirmDialog"
  >
    <a-input v-model:value="dialogName" :maxlength="60" placeholder="例如: 抓取预备位" @press-enter="confirmDialog" />
  </a-modal>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import {
  Alert as AAlert,
  App as AntApp,
  Button as AButton,
  Card as ACard,
  Descriptions as ADescriptions,
  DescriptionsItem as ADescriptionsItem,
  Divider as ADivider,
  Empty as AEmpty,
  Input as AInput,
  InputNumber as AInputNumber,
  Modal as AModal,
  Progress as AProgress,
  Slider as ASlider,
  Space as ASpace,
  Tag as ATag,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  CameraOutlined,
  CaretRightOutlined,
  DeleteOutlined,
  EditOutlined,
} from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import { useLog } from '../composables/useLog'
import { CENTER, JOINT_LABELS, JOINT_SHORT_LABELS } from '../joints'
import { describeServoError } from '../servoError'
import type {
  ActionRecord,
  ActionsResponse,
  ConnectResponse,
  PlayStartResponse,
  PlayStatus,
  ServoState,
  SettingsResponse,
  SocketMessage,
  StatusResponse,
} from '../types'

type DialogMode = 'record' | 'rename'

interface PoseEntry {
  sid: number
  label: string
  position: number | null
}

const { message, modal } = AntApp.useApp()

const connected = ref(false)
const port = ref('/dev/ttyUSB0')
const baud = ref<number | null>(null)
const autoConnectAttempted = ref(false)
const teachMode = ref(false)
const servos = ref<Record<string, ServoState>>({})
const actions = ref<ActionRecord[]>([])
const speedPercent = ref(100)
const savingSpeed = ref(false)
const intervalMs = ref<number | undefined>(1200)
const loops = ref<number | undefined>(1)
const playStatus = ref<PlayStatus>({ running: false, index: -1, total: 0, error: null })
const { add: log } = useLog(50)

const dialogOpen = ref(false)
const dialogMode = ref<DialogMode>('record')
const dialogActionId = ref<string | null>(null)
const dialogName = ref('')

let statusTimer: ReturnType<typeof setInterval> | null = null
let playTimer: ReturnType<typeof setInterval> | null = null
let socket: WebSocket | null = null
let reconnectTimer: ReturnType<typeof setTimeout> | null = null

const router = useRouter()

function goSettings(): void {
  void router.push({ path: '/settings', query: { tab: 'serial' } })
}

const statusText = computed(() => (
  connected.value
    ? '已连接'
    : '未连接'
))

const poseEntries = computed<PoseEntry[]>(() => Object.keys(servos.value)
  .map(Number)
  .sort((a, b) => a - b)
  .map((sid) => ({
    sid,
    label: JOINT_LABELS[sid] || `ID ${sid}`,
    position: servos.value[String(sid)]?.position ?? null,
  })))

const canRecord = computed(() => connected.value && poseEntries.value.length > 0)
const servoErrors = computed(() => Object.entries(servos.value)
  .filter(([, servo]) => servo.error)
  .map(([sid, servo]) => `ID ${sid}:${describeServoError(servo.error)}`))

const progressPct = computed(() => {
  const status = playStatus.value
  if (!status.total) return 0
  return Math.min(100, (Math.max(0, status.index + 1) / status.total) * 100)
})

const playText = computed(() => {
  const status = playStatus.value
  if (status.running) return `播放中 ${Math.max(0, status.index + 1)}/${status.total}`
  if (status.error) return `失败:${status.error}`
  if (status.total > 0 && status.index >= status.total - 1) return '播放完成'
  return '空闲'
})

const activeActionId = computed<string | null>(() => {
  const status = playStatus.value
  if (!status.running || !actions.value.length) return null
  return actions.value[status.index % actions.value.length]?.id ?? null
})

function sortedPositionKeys(positions: Record<string, number>): string[] {
  return Object.keys(positions).sort((a, b) => Number(a) - Number(b))
}

function closeSocket(): void {
  if (reconnectTimer) {
    clearTimeout(reconnectTimer)
    reconnectTimer = null
  }
  if (socket) {
    socket.onclose = null
    socket.close()
    socket = null
  }
}

function openSocket(): void {
  closeSocket()
  const protocol = location.protocol === 'https:' ? 'wss' : 'ws'
  const ws = new WebSocket(`${protocol}://${location.host}/ws`)
  socket = ws
  ws.onmessage = (event: MessageEvent) => {
    try {
      const msg = JSON.parse(event.data as string) as SocketMessage
      if (msg.type === 'state' && msg.servos) {
        servos.value = msg.servos
      }
    } catch {
      // 忽略
    }
  }
  ws.onclose = () => {
    if (socket === ws) socket = null
    if (connected.value) {
      reconnectTimer = setTimeout(() => {
        if (connected.value) openSocket()
      }, 2000)
    }
  }
}

async function connect(): Promise<void> {
  const targetPort = port.value.trim()
  const targetBaud = baud.value ?? 1_000_000
  try {
    const res = await api<ConnectResponse>('/api/connect', 'POST', {
      port: targetPort,
      baud: targetBaud,
    })
    connected.value = true
    message.success(`已连接 ${targetPort} (${res.ids.length} 个舵机就绪)`)
    openSocket()
    await refreshStatus()
    await loadActions()
  } catch (err) {
    connected.value = false
    message.error(`连接失败: ${errorMessage(err)}`)
  }
}

async function disconnect(): Promise<void> {
  try {
    await api('/api/disconnect', 'POST', {})
    closeSocket()
    connected.value = false
    servos.value = {}
    message.info('串口已断开')
  } catch (err) {
    message.error(`断开失败: ${errorMessage(err)}`)
  }
}

async function centerAll(): Promise<void> {
  for (const sid of Object.keys(servos.value)) {
    try {
      await api(`/api/servo/${sid}/goal`, 'POST', { position: CENTER })
    } catch {
      // 忽略
    }
  }
  message.success('已向所有舵机下发回中位目标')
}

async function refreshStatus(): Promise<void> {
  try {
    const status = await api<StatusResponse>('/api/status')
    servos.value = status.servos || {}
    connected.value = status.connected
    port.value = status.port || port.value
    if (status.baud) baud.value = status.baud
    teachMode.value = status.teach_mode
    if (status.connected && !socket) {
      openSocket()
    }
  } catch (err) {
    log(`状态获取失败: ${errorMessage(err)}`)
  }
}

async function loadActions(): Promise<void> {
  try {
    const data = await api<ActionsResponse>('/api/teach')
    actions.value = data.actions || []
  } catch (err) {
    log(`加载动作失败: ${errorMessage(err)}`)
  }
}

async function toggleTeachMode(): Promise<void> {
  const target = !teachMode.value
  try {
    const res = await api<{ ok: boolean; teach_mode: boolean }>('/api/teach_mode', 'POST', { enable: target })
    teachMode.value = res.teach_mode
    message.success(target ? '已进入示教模式，力矩已释放' : '已退出示教模式，力矩已恢复')
    await refreshStatus()
  } catch (err) {
    message.error(`切换失败: ${errorMessage(err)}`)
  }
}

async function goto(action: ActionRecord): Promise<void> {
  try {
    await api(`/api/teach/${action.id}/goto`, 'POST', {})
    message.success(`正在移动到「${action.name}」`)
  } catch (err) {
    message.error(`执行失败: ${errorMessage(err)}`)
  }
}

function capture(action: ActionRecord): void {
  modal.confirm({
    title: `覆盖动作「${action.name}」`,
    content: '将用当前机械臂的实际位姿覆盖该动作。确定覆盖吗？',
    okText: '覆盖',
    cancelText: '取消',
    async onOk() {
      try {
        await api(`/api/teach/${action.id}/capture`, 'POST', {})
        message.success('位姿已更新为当前状态')
        await loadActions()
      } catch (err) {
        message.error(`更新失败: ${errorMessage(err)}`)
      }
    },
  })
}

function remove(action: ActionRecord): void {
  modal.confirm({
    title: `删除动作「${action.name}」`,
    content: '删除后无法恢复，确定删除吗？',
    okText: '删除',
    okType: 'danger',
    cancelText: '取消',
    async onOk() {
      try {
        await api(`/api/teach/${action.id}`, 'DELETE')
        message.success('动作已删除')
        await loadActions()
      } catch (err) {
        message.error(`删除失败: ${errorMessage(err)}`)
      }
    },
  })
}

function recoverFaulted(): void {
  const faultedIds = Object.entries(servos.value)
    .filter(([, s]) => s.error)
    .map(([sid]) => Number(sid))
  if (!faultedIds.length) return
  modal.confirm({
    title: '批量恢复舵机故障',
    content: `将尝试释放故障舵机(${faultedIds.join(', ')})的力矩并清除过载保护。请先扶住机械臂！`,
    okText: '确认恢复',
    cancelText: '取消',
    async onOk() {
      const failures: string[] = []
      for (const sid of faultedIds) {
        try {
          await api(`/api/servo/${sid}/recover`, 'POST', {})
        } catch (err) {
          failures.push(`ID ${sid}:${errorMessage(err)}`)
        }
      }
      await refreshStatus()
      if (failures.length) {
        message.error(`部分舵机恢复失败: ${failures.join('；')}`)
      } else {
        message.success('故障已解除，舵机保持力矩释放')
      }
    },
  })
}

function openRecord(): void {
  dialogMode.value = 'record'
  dialogActionId.value = null
  dialogName.value = ''
  dialogOpen.value = true
}

function openRename(action: ActionRecord): void {
  dialogMode.value = 'rename'
  dialogActionId.value = action.id
  dialogName.value = action.name
  dialogOpen.value = true
}

async function confirmDialog(): Promise<void> {
  const name = dialogName.value.trim()
  if (!name) {
    message.warning('名称为空已取消')
    return
  }
  const mode = dialogMode.value
  const actionId = dialogActionId.value
  dialogOpen.value = false
  try {
    if (mode === 'record') {
      await api('/api/teach', 'POST', { name })
      message.success('位姿已记录')
    } else if (actionId) {
      await api(`/api/teach/${actionId}`, 'PUT', { name })
      message.success('名称已更新')
    }
    await loadActions()
  } catch (err) {
    message.error(`操作失败: ${errorMessage(err)}`)
  }
}

function stopPlayPolling(): void {
  if (playTimer) {
    clearInterval(playTimer)
    playTimer = null
  }
}

function startPlayPolling(): void {
  stopPlayPolling()
  playTimer = setInterval(async () => {
    try {
      const status = await api<PlayStatus>('/api/teach/play/status')
      playStatus.value = status
      if (!status.running) {
        stopPlayPolling()
      }
    } catch {
      // 忽略
    }
  }, 400)
}

async function play(): Promise<void> {
  try {
    const res = await api<PlayStartResponse>('/api/teach/play', 'POST', {
      interval_ms: intervalMs.value ?? 1200,
      loops: loops.value ?? 1,
    })
    playStatus.value = { running: true, index: -1, total: res.total, error: null }
    message.info(`开始播放，共 ${res.total} 步`)
    startPlayPolling()
  } catch (err) {
    message.error(`播放失败: ${errorMessage(err)}`)
  }
}

async function stopPlay(): Promise<void> {
  try {
    await api('/api/teach/stop', 'POST', {})
    message.info('已请求停止')
  } catch (err) {
    message.error(`停止失败: ${errorMessage(err)}`)
  }
}

async function loadSettings(): Promise<void> {
  try {
    const data = await api<SettingsResponse>('/api/settings')
    if (typeof data.speed_percent === 'number') {
      speedPercent.value = data.speed_percent
    }
    if (typeof data.serial_port === 'string' && data.serial_port) {
      port.value = data.serial_port
    }
    if (typeof data.serial_baud === 'number' && data.serial_baud > 0) {
      baud.value = data.serial_baud
    }
  } catch {
    // 忽略
  }
}

async function onSpeedChange(val: number | [number, number]): Promise<void> {
  const percent = typeof val === 'number' ? val : val[0]
  savingSpeed.value = true
  try {
    const data = await api<SettingsResponse>('/api/settings', 'POST', {
      speed_percent: percent,
    })
    speedPercent.value = data.speed_percent
    message.success(`运行速度已设为 ${data.speed_percent}%`)
  } catch (err) {
    message.error(`设置速度失败: ${errorMessage(err)}`)
  } finally {
    savingSpeed.value = false
  }
}

async function resetSpeed(): Promise<void> {
  if (speedPercent.value === 100) return
  savingSpeed.value = true
  try {
    const data = await api<SettingsResponse>('/api/settings', 'POST', {
      speed_percent: 100,
    })
    speedPercent.value = data.speed_percent
    message.success('运行速度已恢复为 100%（最高速）')
  } catch (err) {
    message.error(`重置速度失败: ${errorMessage(err)}`)
  } finally {
    savingSpeed.value = false
  }
}

function refreshAll(): void {
  void refreshStatus()
  void loadActions()
  void loadSettings()
}

async function tryAutoConnect(): Promise<void> {
  if (autoConnectAttempted.value || connected.value) return
  autoConnectAttempted.value = true
  if (!port.value.trim()) return
  await connect()
}

onMounted(async () => {
  await loadSettings()
  await refreshStatus()
  await loadActions()
  statusTimer = setInterval(refreshStatus, 2000)
  await tryAutoConnect()
})

onBeforeUnmount(() => {
  if (statusTimer) clearInterval(statusTimer)
  stopPlayPolling()
  closeSocket()
})
</script>

<style scoped>
.notice-alert {
  margin-bottom: 20px;
  border-radius: 10px;
}

.teaching-alert {
  margin-bottom: 20px;
  border-radius: 10px;
}

.servo-error-bar {
  display: flex;
  align-items: flex-start;
  gap: 10px;
  margin-bottom: 20px;
}

.servo-error-bar :deep(.ant-alert) {
  flex: 1;
  border-radius: 10px;
}

.teach-layout {
  display: grid;
  grid-template-columns: 340px minmax(0, 1fr);
  gap: 20px;
  align-items: start;
}

.side-column {
  display: flex;
  flex-direction: column;
  gap: 20px;
}

.record-btn {
  margin-top: 16px;
  height: 44px;
  font-size: 15px;
}

.pose-num {
  font-variant-numeric: tabular-nums;
  font-family: ui-monospace, SFMono-Regular, Consolas, monospace;
  font-size: 15px;
  font-weight: 600;
  color: #1677ff;
}

.action-list {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.action-item {
  border: 1px solid var(--border);
  border-radius: 10px;
  background: var(--surface-muted);
  transition: border-color 0.2s, box-shadow 0.2s;
}

.action-item.active {
  border-color: var(--primary);
  box-shadow: 0 0 0 2px rgba(22, 119, 255, 0.08);
}

.action-head {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}

.index {
  display: grid;
  place-items: center;
  width: 22px;
  height: 22px;
  border-radius: 6px;
  background: #eef4ff;
  color: var(--primary);
  font-size: 12px;
  font-weight: 600;
}

.action-name { font-weight: 600; }

.action-buttons {
  margin-left: auto;
  display: flex;
  align-items: center;
  gap: 10px;
}

.icon-btn-run {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 15px;
  box-shadow: 0 2px 5px rgba(22, 119, 255, 0.3);
  transition: all 0.2s ease;
}

.icon-btn-run:not(:disabled):hover {
  transform: scale(1.1);
}

.icon-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 14px;
  transition: all 0.2s ease;
}

.icon-btn:not(:disabled):hover {
  transform: scale(1.1);
}

.position-tags {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  margin-top: 10px;
}

.position-tags :deep(.ant-tag) {
  margin-inline-end: 0;
  color: var(--text-secondary);
  background: #f2f4f7;
  border-color: #e4e7ec;
  font-variant-numeric: tabular-nums;
}

.playbar {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
  margin-top: 20px;
  padding-top: 18px;
  border-top: 1px solid var(--border);
}

.speed-control {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}

.speed-tag {
  cursor: pointer;
  user-select: none;
  font-variant-numeric: tabular-nums;
  margin-inline-end: 0;
  transition: all 0.2s ease;
  font-weight: 500;
}

.speed-tag:hover {
  opacity: 0.8;
  transform: translateY(-1px);
}

.play-label {
  color: var(--text-tertiary);
  font-size: 13px;
}

.play-progress {
  flex: 1;
  min-width: 120px;
  margin: 0;
}

.play-text {
  min-width: 72px;
  color: var(--text-tertiary);
  font-size: 12px;
}

@media (max-width: 1000px) {
  .teach-layout { grid-template-columns: 1fr; }
}
</style>
