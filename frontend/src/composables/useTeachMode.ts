import { ref } from 'vue'
import { api } from '../api'
import type { StatusResponse } from '../types'

const teachMode = ref(false)
const armConnected = ref(false)
const togglingTeachMode = ref(false)

export function useTeachMode() {
  async function syncTeachModeState(): Promise<void> {
    try {
      const status = await api<StatusResponse>('/api/status')
      armConnected.value = Boolean(status.connected)
      teachMode.value = Boolean(status.teach_mode)
    } catch {
      // 忽略瞬时网络抖动
    }
  }

  function setTeachModeLocal(enabled: boolean, connected?: boolean): void {
    teachMode.value = Boolean(enabled)
    if (connected !== undefined) {
      armConnected.value = Boolean(connected)
    }
  }

  async function setTeachMode(enable: boolean): Promise<boolean> {
    togglingTeachMode.value = true
    try {
      const res = await api<{ ok: boolean; teach_mode: boolean }>('/api/teach_mode', 'POST', { enable })
      teachMode.value = Boolean(res.teach_mode)
      armConnected.value = true
      return teachMode.value
    } finally {
      togglingTeachMode.value = false
    }
  }

  async function toggleTeachMode(): Promise<boolean> {
    return setTeachMode(!teachMode.value)
  }

  return {
    teachMode,
    armConnected,
    togglingTeachMode,
    syncTeachModeState,
    setTeachModeLocal,
    setTeachMode,
    toggleTeachMode,
  }
}
