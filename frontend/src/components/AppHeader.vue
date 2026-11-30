<template>
  <header class="app-header">
    <RouterLink to="/" class="brand">
      <RobotLogo :size="30" />
      <span class="brand-text">
        <strong>SO-101</strong>
        <span class="brand-subtitle">具身视觉控制台</span>
      </span>
    </RouterLink>

    <nav class="app-tabs" aria-label="主导航">
      <RouterLink
        v-for="tab in NAV_TABS"
        :key="tab.to"
        :to="tab.to"
        class="app-tab"
        :class="{ active: route.path === tab.to, pulsing: pressedTab === tab.to }"
        @click="onTabPress(tab.to)"
      >
        <svg class="tab-icon" viewBox="0 0 16 16" fill="none" aria-hidden="true">
          <path
            :d="tab.icon"
            stroke="currentColor"
            stroke-width="1.45"
            stroke-linecap="round"
            stroke-linejoin="round"
          />
        </svg>
        <span class="tab-label">{{ tab.label }}</span>
        <span class="tab-indicator" />
      </RouterLink>
    </nav>

    <div class="header-right">
      <a-tooltip :title="statusTooltip">
        <span class="status-pill" :class="statusPillClass">
          <span class="status-dot" />
          <span class="status-pill-text">{{ statusPillText }}</span>
        </span>
      </a-tooltip>

      <a-tooltip v-if="healthAlertText" :title="healthAlertText">
        <span class="health-pill" :class="healthLevel">
          {{ healthLevel === 'critical' ? '硬件告警' : '预警' }}
        </span>
      </a-tooltip>

      <div v-if="$slots.default" class="slot-actions">
        <slot />
      </div>

      <button
        type="button"
        class="hdr-btn teach-btn"
        :class="{ active: teachMode }"
        :disabled="!armConnected || togglingTeachMode"
        @click="onToggleTeachMode"
      >
        {{ teachMode ? '退出示教' : '示教模式' }}
      </button>

      <button
        type="button"
        class="hdr-btn estop-btn"
        :disabled="stopping"
        @click="onEmergencyStop"
      >
        <span class="estop-dot" />
        <span>{{ stopping ? '急停中' : '急停' }}</span>
      </button>
    </div>
  </header>
</template>

<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref } from 'vue'
import { App as AntApp, Tooltip as ATooltip } from 'ant-design-vue'
import { useRoute } from 'vue-router'
import { api, errorMessage } from '../api'
import { useTeachMode } from '../composables/useTeachMode'
import RobotLogo from './RobotLogo.vue'

interface NavTab {
  to: string
  label: string
  icon: string
}

const NAV_TABS: NavTab[] = [
  { to: '/', label: '主页', icon: 'M2.5 7.5 8 3l5.5 4.5M4 6.8V13h3.2V9.8h1.6V13H12V6.8' },
  { to: '/agent', label: '智能体', icon: 'M8 2.2v1.6M4.2 6h7.6a1.4 1.4 0 0 1 1.4 1.4v3.4a1.4 1.4 0 0 1-1.4 1.4H4.2a1.4 1.4 0 0 1-1.4-1.4V7.4A1.4 1.4 0 0 1 4.2 6Zm2.2 3h.01M9.6 9h.01' },
  { to: '/camera', label: '相机', icon: 'M2.6 5.6a1.3 1.3 0 0 1 1.3-1.3h1.5l.9-1.2h3.4l.9 1.2h1.5a1.3 1.3 0 0 1 1.3 1.3v5.8a1.3 1.3 0 0 1-1.3 1.3H3.9a1.3 1.3 0 0 1-1.3-1.3V5.6ZM8 10.4a1.9 1.9 0 1 0 0-3.8 1.9 1.9 0 0 0 0 3.8Z' },
  { to: '/calibration', label: '标定', icon: 'M8 2.2v2.1M8 11.7v2.1M2.2 8h2.1M11.7 8h2.1M8 10.6a2.6 2.6 0 1 0 0-5.2 2.6 2.6 0 0 0 0 5.2Z' },
  { to: '/settings', label: '设置', icon: 'M8 10.2a2.2 2.2 0 1 0 0-4.4 2.2 2.2 0 0 0 0 4.4Zm5.2-2.2-1.1-.6a4.4 4.4 0 0 0-.4-1l.4-1.2-1.2-1.2-1.2.4a4.4 4.4 0 0 0-1-.4L8 2.8 7.4 3.9a4.4 4.4 0 0 0-1 .4l-1.2-.4L4 5.1l.4 1.2a4.4 4.4 0 0 0-.4 1L2.8 8l1.1.6c.1.35.24.68.4 1l-.4 1.2L5.1 12l1.2-.4c.32.16.65.3 1 .4L8 13.2l.6-1.1c.35-.1.68-.24 1-.4l1.2.4 1.2-1.2-.4-1.2c.16-.32.3-.65.4-1l1.2-.7Z' },
]

interface StatusHealth {
  ok: boolean
  level: 'ok' | 'warn' | 'critical'
  alerts: string[]
  min_voltage: number | null
  max_temperature: number | null
}

interface GlobalStatusResp {
  connected: boolean
  health?: StatusHealth
}

interface AgentRunStatusResp {
  running?: boolean
  dry_run?: boolean
}

const route = useRoute()
const { message } = AntApp.useApp()
const { teachMode, armConnected, togglingTeachMode, syncTeachModeState, toggleTeachMode } = useTeachMode()

const props = withDefaults(defineProps<{
  connected?: boolean
  statusText?: string
}>(), {
  connected: false,
  statusText: '',
})

const liveConnected = ref(false)
const agentRunning = ref(false)
const agentDryRun = ref(false)
const healthLevel = ref<'ok' | 'warn' | 'critical'>('ok')
const healthAlertText = ref('')
const healthTelemetry = ref('')
const stopping = ref(false)
const pressedTab = ref<string | null>(null)
let pollTimer: ReturnType<typeof setInterval> | null = null
let pressTimer: ReturnType<typeof setTimeout> | null = null

const effectiveConnected = computed(() => props.connected || armConnected.value || liveConnected.value)

const statusPillText = computed(() => {
  if (agentRunning.value) {
    return agentDryRun.value ? '干跑运行中' : '真机运行中'
  }
  if (route.path === '/sim') {
    return props.connected ? '仿真就绪' : '仿真未就绪'
  }
  return effectiveConnected.value ? '真机已连接' : '未连机'
})

const statusPillClass = computed(() => {
  if (agentRunning.value) return agentDryRun.value ? 'is-dry' : 'is-running'
  if (route.path === '/sim') return props.connected ? 'is-sim' : 'is-offline'
  return effectiveConnected.value ? 'is-online' : 'is-offline'
})

const statusTooltip = computed(() => {
  const parts: string[] = []
  if (props.statusText) parts.push(props.statusText)
  if (healthTelemetry.value) parts.push(healthTelemetry.value)
  if (healthAlertText.value) parts.push(`告警：${healthAlertText.value}`)
  return parts.join(' · ') || statusPillText.value
})

function onTabPress(to: string): void {
  pressedTab.value = to
  if (pressTimer !== null) clearTimeout(pressTimer)
  pressTimer = setTimeout(() => {
    pressedTab.value = null
  }, 280)
}

async function pollGlobalSafetyState(): Promise<void> {
  try {
    const [st, ag] = await Promise.all([
      api<GlobalStatusResp>('/api/status'),
      api<AgentRunStatusResp>('/api/agent/run/status').catch(() => ({} as AgentRunStatusResp)),
    ])
    liveConnected.value = Boolean(st.connected)
    agentRunning.value = Boolean(ag.running)
    agentDryRun.value = Boolean(ag.dry_run)
    const h = st.health
    if (h) {
      const tele: string[] = []
      if (typeof h.min_voltage === 'number') tele.push(`${h.min_voltage.toFixed(1)}V`)
      if (typeof h.max_temperature === 'number') tele.push(`${h.max_temperature}°C`)
      healthTelemetry.value = tele.join(' / ')
      if (h.level && h.level !== 'ok' && Array.isArray(h.alerts) && h.alerts.length > 0) {
        healthLevel.value = h.level
        healthAlertText.value = h.alerts.join('；')
      } else {
        healthLevel.value = 'ok'
        healthAlertText.value = ''
      }
    }
  } catch {
    // 静默忽略单次轮询失败，避免打扰当前页面操作
  }
}

async function onEmergencyStop(): Promise<void> {
  stopping.value = true
  try {
    const res = await api<{ ok: boolean; message?: string }>('/api/emergency-stop', 'POST')
    message.warning(res.message || '已触发全局急停')
  } catch (err) {
    message.error(`急停下发失败: ${errorMessage(err)}`)
  } finally {
    stopping.value = false
  }
}

async function onToggleTeachMode(): Promise<void> {
  try {
    const active = await toggleTeachMode()
    message.success(active ? '已进入示教模式，力矩已释放' : '已退出示教模式，力矩已恢复')
  } catch (err) {
    message.error(`切换失败: ${errorMessage(err)}`)
  }
}

onMounted(() => {
  void syncTeachModeState()
  void pollGlobalSafetyState()
  pollTimer = setInterval(() => {
    void pollGlobalSafetyState()
  }, 2500)
})

onUnmounted(() => {
  if (pollTimer !== null) {
    clearInterval(pollTimer)
    pollTimer = null
  }
  if (pressTimer !== null) {
    clearTimeout(pressTimer)
    pressTimer = null
  }
})
</script>

<style scoped>
.app-header {
  position: sticky;
  top: 0;
  z-index: 30;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  height: 58px;
  padding: 0 20px;
  background: rgba(255, 255, 255, 0.88);
  backdrop-filter: blur(14px) saturate(1.4);
  -webkit-backdrop-filter: blur(14px) saturate(1.4);
  border-bottom: 1px solid rgba(15, 23, 42, 0.07);
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.03);
}

.brand {
  display: flex;
  align-items: center;
  gap: 10px;
  color: inherit;
  text-decoration: none;
  flex-shrink: 0;
  transition: opacity 0.18s ease, transform 0.14s ease;
}

.brand:hover {
  opacity: 0.88;
}

.brand:active {
  transform: scale(0.97);
}

.brand-text {
  display: flex;
  flex-direction: column;
  line-height: 1.2;
}

.brand-text strong {
  font-family: var(--font-display);
  font-size: 15.5px;
  font-weight: 700;
  color: #0f172a;
  letter-spacing: -0.015em;
  white-space: nowrap;
}

.brand-subtitle {
  color: var(--text-tertiary);
  font-size: 11px;
  font-weight: 500;
  letter-spacing: 0.03em;
}

/* 顶部胶囊分段标签栏 */
.app-tabs {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  padding: 4px;
  border-radius: 12px;
  background: #f1f4f9;
  border: 1px solid rgba(15, 23, 42, 0.05);
  min-width: 0;
  overflow-x: auto;
  scrollbar-width: none;
}

.app-tabs::-webkit-scrollbar {
  display: none;
}

.app-tab {
  position: relative;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 32px;
  padding: 0 13px;
  border-radius: 9px;
  color: #525d6d;
  font-family: var(--font-sans);
  font-size: 13.5px;
  font-weight: 500;
  letter-spacing: 0.025em;
  text-decoration: none;
  white-space: nowrap;
  flex-shrink: 0;
  user-select: none;
  overflow: hidden;
  transition: color 0.18s ease,
    background-color 0.2s cubic-bezier(0.22, 1, 0.36, 1),
    box-shadow 0.2s cubic-bezier(0.22, 1, 0.36, 1),
    transform 0.14s cubic-bezier(0.22, 1, 0.36, 1);
}

.app-tab::after {
  content: "";
  position: absolute;
  inset: 0;
  border-radius: inherit;
  background: radial-gradient(circle at center, rgba(22, 119, 255, 0.22) 0%, transparent 70%);
  opacity: 0;
  transform: scale(0.45);
  pointer-events: none;
  transition: opacity 0.26s ease, transform 0.28s cubic-bezier(0.22, 1, 0.36, 1);
}

.app-tab.pulsing::after {
  opacity: 1;
  transform: scale(1.15);
}

.app-tab:hover {
  color: #141923;
  background: rgba(255, 255, 255, 0.65);
  transform: translateY(-0.5px);
}

.app-tab:active {
  transform: scale(0.95);
}

.app-tab.active {
  background: #ffffff;
  color: #1668dc;
  font-weight: 600;
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.10), 0 1px 1px rgba(15, 23, 42, 0.04);
}

.app-tab.active:hover {
  transform: none;
}

.tab-icon {
  width: 14px;
  height: 14px;
  flex-shrink: 0;
  opacity: 0.72;
  transition: opacity 0.18s ease, transform 0.18s cubic-bezier(0.22, 1, 0.36, 1);
}

.app-tab:hover .tab-icon,
.app-tab.active .tab-icon {
  opacity: 1;
}

.app-tab.active .tab-icon {
  transform: scale(1.06);
}

.tab-indicator {
  position: absolute;
  left: 50%;
  bottom: 2px;
  width: 16px;
  height: 2.5px;
  border-radius: 99px;
  background: #1677ff;
  transform: translateX(-50%) scaleX(0);
  opacity: 0;
  transition: transform 0.22s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.18s ease;
}

.app-tab.active .tab-indicator {
  transform: translateX(-50%) scaleX(1);
  opacity: 1;
}

/* 右侧精简操作区 */
.header-right {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 30px;
  padding: 0 11px;
  border-radius: 999px;
  font-size: 12.5px;
  font-weight: 500;
  letter-spacing: 0.015em;
  white-space: nowrap;
  border: 1px solid transparent;
  transition: background-color 0.2s ease, border-color 0.2s ease;
}

.status-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
}

.status-pill.is-online {
  background: #ecfdf3;
  border-color: #c8f0d8;
  color: #067647;
}
.status-pill.is-online .status-dot { background: #17b26a; }

.status-pill.is-running {
  background: #eff6ff;
  border-color: #bfdbfe;
  color: #1d4ed8;
}
.status-pill.is-running .status-dot {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.2);
}

.status-pill.is-dry {
  background: #fffbeb;
  border-color: #fde68a;
  color: #b45309;
}
.status-pill.is-dry .status-dot { background: #f59e0b; }

.status-pill.is-sim {
  background: #f5f3ff;
  border-color: #ddd6fe;
  color: #6d28d9;
}
.status-pill.is-sim .status-dot { background: #7c3aed; }

.status-pill.is-offline {
  background: #f3f5f8;
  border-color: #e4e7ec;
  color: #667085;
}
.status-pill.is-offline .status-dot { background: #98a2b3; }

.health-pill {
  display: inline-flex;
  align-items: center;
  height: 28px;
  padding: 0 9px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 600;
  white-space: nowrap;
}

.health-pill.warn {
  background: #fef3c7;
  color: #b45309;
  border: 1px solid #fcd34d;
}

.health-pill.critical {
  background: #fee2e2;
  color: #b91c1c;
  border: 1px solid #fca5a5;
}

.slot-actions {
  display: inline-flex;
  align-items: center;
  gap: 6px;
}

.slot-actions :deep(.ant-btn) {
  height: 30px;
  border-radius: 8px;
  font-size: 12.5px;
  font-weight: 500;
  padding: 0 11px;
  transition: all 0.16s cubic-bezier(0.22, 1, 0.36, 1);
}

.slot-actions :deep(.ant-btn.ant-btn-icon-only),
.slot-actions :deep(.ant-btn.ant-btn-circle) {
  width: 30px;
  min-width: 30px;
  height: 30px;
  padding: 0;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.slot-actions :deep(.ant-btn.ant-btn-circle) {
  border-radius: 50%;
}

.slot-actions :deep(.ant-btn:active) {
  transform: scale(0.95);
}

.hdr-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 5px;
  height: 30px;
  padding: 0 12px;
  border-radius: 8px;
  font-family: var(--font-sans);
  font-size: 12.5px;
  font-weight: 500;
  letter-spacing: 0.02em;
  cursor: pointer;
  white-space: nowrap;
  border: 1px solid #dce2ec;
  background: #ffffff;
  color: #344054;
  transition: background-color 0.16s ease,
    border-color 0.16s ease,
    color 0.16s ease,
    box-shadow 0.16s ease,
    transform 0.12s cubic-bezier(0.22, 1, 0.36, 1);
}

.hdr-btn:hover:not(:disabled) {
  background: #f8fafc;
  border-color: #c4cfde;
  color: #0f172a;
}

.hdr-btn:active:not(:disabled) {
  transform: scale(0.95);
}

.hdr-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.teach-btn.active {
  background: #eef5ff;
  border-color: #93c5fd;
  color: #1668dc;
  font-weight: 600;
}

.estop-btn {
  border-color: #e53935;
  background: linear-gradient(180deg, #f04438 0%, #dc2626 100%);
  color: #ffffff;
  font-weight: 600;
  box-shadow: 0 1px 2px rgba(220, 38, 38, 0.25);
}

.estop-btn:hover:not(:disabled) {
  background: linear-gradient(180deg, #ef4444 0%, #b91c1c 100%);
  border-color: #b91c1c;
  color: #ffffff;
  box-shadow: 0 2px 8px rgba(220, 38, 38, 0.32);
}

.estop-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: rgba(255, 255, 255, 0.92);
}

@media (max-width: 1024px) {
  .brand-subtitle { display: none; }
  .app-tab { padding: 0 10px; font-size: 13px; }
}

@media (max-width: 768px) {
  .app-header { gap: 8px; padding: 0 12px; }
  .tab-icon { display: none; }
  .status-pill-text { display: none; }
  .status-pill { padding: 0 8px; }
}
</style>
