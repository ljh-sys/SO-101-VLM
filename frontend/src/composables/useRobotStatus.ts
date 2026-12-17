import { computed, ref } from 'vue'
import { api } from '../api'
import { isServoCommError } from '../utils/servoError'
import type { ServoState } from '../types'

export interface StatusHealth {
  ok: boolean
  level: 'ok' | 'warn' | 'critical'
  alerts: string[]
  min_voltage: number | null
  max_temperature: number | null
}

export interface SharedStatusSnapshot {
  connected: boolean
  port?: string
  baud?: number
  teach_mode?: boolean
  ids?: number[]
  servos?: Record<string, ServoState>
  health?: StatusHealth
}

interface AgentRunStatusResp {
  running?: boolean
  dry_run?: boolean
}

const snapshot = ref<SharedStatusSnapshot | null>(null)
const statusLoaded = ref(false)
const liveConnected = ref(false)
const busOffline = ref(false)
const agentRunning = ref(false)
const agentDryRun = ref(false)
const healthLevel = ref<'ok' | 'warn' | 'critical'>('ok')
const healthAlertText = ref('')
const healthTelemetry = ref('')

let refCount = 0
let pollTimer: ReturnType<typeof setInterval> | null = null
let inflight: Promise<SharedStatusSnapshot | null> | null = null
let lastPollAt = 0

function applyStatus(st: SharedStatusSnapshot): void {
  snapshot.value = st
  statusLoaded.value = true
  liveConnected.value = Boolean(st.connected)
  const servoEntries = Object.values(st.servos || {})
  const allLost =
    Boolean(st.connected) &&
    servoEntries.length > 0 &&
    servoEntries.every((s) => s.position == null && isServoCommError(s.error))
  busOffline.value = allLost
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
}

export async function refreshSharedRobotStatus(force = false): Promise<SharedStatusSnapshot | null> {
  const now = Date.now()
  if (!force && inflight) return inflight
  if (!force && now - lastPollAt < 800 && snapshot.value) return snapshot.value
  inflight = (async () => {
    try {
      const [st, ag] = await Promise.all([
        api<SharedStatusSnapshot>('/api/status'),
        api<AgentRunStatusResp>('/api/agent/run/status').catch(() => ({} as AgentRunStatusResp)),
      ])
      lastPollAt = Date.now()
      applyStatus(st)
      agentRunning.value = Boolean(ag.running)
      agentDryRun.value = Boolean(ag.dry_run)
      return st
    } catch {
      return snapshot.value
    } finally {
      statusLoaded.value = true
      inflight = null
    }
  })()
  return inflight
}

export function retainRobotStatusPolling(): void {
  refCount += 1
  if (refCount === 1) {
    void refreshSharedRobotStatus(true)
    pollTimer = setInterval(() => {
      if (document.visibilityState === 'hidden') return
      void refreshSharedRobotStatus(false)
    }, 3000)
  }
}

export function releaseRobotStatusPolling(): void {
  refCount = Math.max(0, refCount - 1)
  if (refCount === 0 && pollTimer !== null) {
    clearInterval(pollTimer)
    pollTimer = null
  }
}

export function useRobotStatus() {
  return {
    snapshot: computed(() => snapshot.value),
    statusLoaded,
    liveConnected,
    busOffline,
    agentRunning,
    agentDryRun,
    healthLevel,
    healthAlertText,
    healthTelemetry,
    refreshSharedRobotStatus,
    retainRobotStatusPolling,
    releaseRobotStatusPolling,
  }
}
