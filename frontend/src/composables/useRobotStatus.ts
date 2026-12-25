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

function computeBusOffline(connected: boolean, servos?: Record<string, ServoState>): boolean {
  if (!connected || !servos) return false
  let count = 0
  for (const key in servos) {
    const s = servos[key]
    if (!s) continue
    count += 1
    if (s.position != null || !isServoCommError(s.error)) return false
  }
  return count > 0
}

function applyHealth(h: StatusHealth | undefined): void {
  if (!h) return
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

function sameHealth(a?: StatusHealth, b?: StatusHealth): boolean {
  if (a === b) return true
  if (!a || !b) return false
  if (
    a.ok !== b.ok ||
    a.level !== b.level ||
    a.min_voltage !== b.min_voltage ||
    a.max_temperature !== b.max_temperature
  ) {
    return false
  }
  const alertsA = a.alerts || []
  const alertsB = b.alerts || []
  if (alertsA.length !== alertsB.length) return false
  for (let i = 0; i < alertsA.length; i += 1) {
    if (alertsA[i] !== alertsB[i]) return false
  }
  return true
}

function applyStatus(st: SharedStatusSnapshot): void {
  snapshot.value = st
  statusLoaded.value = true
  const isConnected = Boolean(st.connected)
  liveConnected.value = isConnected
  busOffline.value = computeBusOffline(isConnected, st.servos)
  applyHealth(st.health)
}

export function applyRobotWsState(msg: Partial<SharedStatusSnapshot>): void {
  const prev = snapshot.value
  const nextConnected = msg.connected !== undefined ? Boolean(msg.connected) : Boolean(prev?.connected)
  const nextPort = msg.port !== undefined ? msg.port : prev?.port
  const nextBaud = msg.baud !== undefined ? msg.baud : prev?.baud
  const nextTeachMode = msg.teach_mode !== undefined ? Boolean(msg.teach_mode) : prev?.teach_mode
  const nextIds = msg.ids !== undefined ? msg.ids : prev?.ids
  const nextServos = msg.servos !== undefined ? msg.servos : prev?.servos
  const nextHealth = msg.health !== undefined ? msg.health : prev?.health

  statusLoaded.value = true
  liveConnected.value = nextConnected
  busOffline.value = computeBusOffline(nextConnected, nextServos)
  if (msg.health !== undefined) {
    applyHealth(msg.health)
  }

  const metaChanged =
    prev === null ||
    prev.connected !== nextConnected ||
    prev.port !== nextPort ||
    prev.baud !== nextBaud ||
    prev.teach_mode !== nextTeachMode ||
    !sameHealth(prev.health, nextHealth)

  if (metaChanged) {
    snapshot.value = {
      connected: nextConnected,
      port: nextPort,
      baud: nextBaud,
      teach_mode: nextTeachMode,
      ids: nextIds,
      servos: nextServos,
      health: nextHealth,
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
