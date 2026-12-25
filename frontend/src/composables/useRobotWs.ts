import { ref } from 'vue'
import type { SocketMessage } from '../types'
import { applyRobotWsState, type StatusHealth } from './useRobotStatus'

export type RobotWsState = 'connecting' | 'open' | 'closed'

type WsMessageHandler = (msg: SocketMessage) => void
type WsAuthExpiredHandler = () => void

interface WsSubscriber {
  onMessage: WsMessageHandler
  onAuthExpired?: WsAuthExpiredHandler
}

const wsState = ref<RobotWsState>('closed')

let sharedWs: WebSocket | null = null
let reconnectTimer: number | null = null
let reconnectAttempts = 0
let lastStateMsg: SocketMessage | null = null
const subscribers = new Set<WsSubscriber>()

const RECONNECT_DELAYS_MS = [1000, 1500, 2500, 4000, 6000]

function clearReconnectTimer(): void {
  if (reconnectTimer !== null) {
    window.clearTimeout(reconnectTimer)
    reconnectTimer = null
  }
}

function scheduleReconnect(): void {
  if (subscribers.size === 0 || reconnectTimer !== null) return
  const delay = RECONNECT_DELAYS_MS[Math.min(reconnectAttempts, RECONNECT_DELAYS_MS.length - 1)]
  reconnectAttempts += 1
  reconnectTimer = window.setTimeout(() => {
    reconnectTimer = null
    ensureConnected()
  }, delay)
}

function closeSharedWs(): void {
  clearReconnectTimer()
  reconnectAttempts = 0
  lastStateMsg = null
  if (sharedWs) {
    const ws = sharedWs
    sharedWs = null
    ws.onopen = null
    ws.onmessage = null
    ws.onclose = null
    ws.close()
  }
  wsState.value = 'closed'
}

function ensureConnected(): void {
  if (subscribers.size === 0) return
  if (sharedWs && (sharedWs.readyState === WebSocket.OPEN || sharedWs.readyState === WebSocket.CONNECTING)) {
    return
  }
  clearReconnectTimer()
  wsState.value = 'connecting'
  const protocol = location.protocol === 'https:' ? 'wss' : 'ws'
  const ws = new WebSocket(`${protocol}://${location.host}/ws`)
  sharedWs = ws

  ws.onopen = () => {
    if (sharedWs !== ws) return
    reconnectAttempts = 0
    wsState.value = 'open'
  }

  ws.onmessage = (event: MessageEvent) => {
    if (sharedWs !== ws) return
    try {
      const msg = JSON.parse(event.data as string) as SocketMessage & {
        health?: StatusHealth
        port?: string
        baud?: number
        ids?: number[]
        teach_mode?: boolean
      }
      if (msg.type !== 'state') return
      lastStateMsg = msg
      applyRobotWsState({
        connected: msg.connected,
        port: msg.port,
        baud: msg.baud,
        teach_mode: msg.teach_mode,
        ids: msg.ids,
        servos: msg.servos,
        health: msg.health,
      })
      for (const sub of subscribers) {
        sub.onMessage(msg)
      }
    } catch {
      // ignore malformed frame
    }
  }

  ws.onclose = (ev: CloseEvent) => {
    if (sharedWs !== ws) return
    sharedWs = null
    wsState.value = 'closed'
    lastStateMsg = null
    if (ev.code === 4401) {
      clearReconnectTimer()
      reconnectAttempts = 0
      const handlers = Array.from(subscribers)
      for (const sub of handlers) {
        if (sub.onAuthExpired) {
          sub.onAuthExpired()
          break
        }
      }
      return
    }
    scheduleReconnect()
  }
}

export function reconnectRobotWs(): void {
  lastStateMsg = null
  if (subscribers.size === 0) return
  closeSharedWs()
  ensureConnected()
}

export function subscribeRobotWs(
  onMessage: WsMessageHandler,
  options?: { onAuthExpired?: WsAuthExpiredHandler; replayLatest?: boolean },
): () => void {
  const sub: WsSubscriber = {
    onMessage,
    onAuthExpired: options?.onAuthExpired,
  }
  subscribers.add(sub)
  ensureConnected()
  if (options?.replayLatest !== false && lastStateMsg) {
    onMessage(lastStateMsg)
  }
  return () => {
    subscribers.delete(sub)
    if (subscribers.size === 0) {
      closeSharedWs()
    }
  }
}

export function useRobotWs() {
  return {
    wsState,
    subscribeRobotWs,
    reconnectRobotWs,
  }
}
