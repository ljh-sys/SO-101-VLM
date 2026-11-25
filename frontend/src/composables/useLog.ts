import { ref } from 'vue'
import type { Ref } from 'vue'

export interface LogEntry {
  time: string
  text: string
  level: string
}

export interface LogStore {
  entries: Ref<LogEntry[]>
  add: (text: string, level?: string) => void
}

export function useLog(limit = 300): LogStore {
  const entries = ref<LogEntry[]>([])

  function add(text: string, level = ''): void {
    const time = new Date().toLocaleTimeString('zh-CN', { hour12: false })
    entries.value.push({ time, text, level })
    if (entries.value.length > limit) {
      entries.value.splice(0, entries.value.length - limit)
    }
  }

  return { entries, add }
}
