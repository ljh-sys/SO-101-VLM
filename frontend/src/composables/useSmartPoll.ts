import { onActivated, onBeforeUnmount, onDeactivated, onMounted } from 'vue'

export interface SmartPollOptions {
  /** 返回下一次轮询间隔（ms）；返回 null 或 <= 0 表示暂不调度 */
  getIntervalMs: () => number | null
  /** 可选启用条件（例如仅在特定子页签激活时轮询） */
  enabled?: () => boolean
  /** 切回页面或浏览器恢复可见时是否立即拉取一次（默认 true） */
  runOnResume?: boolean
}

export interface SmartPollHandle {
  /** 启动轮询（通常在首屏初始化数据拉取完成后调用） */
  start: (runImmediately?: boolean) => void
  /** 立即取消现有定时器，按当前状态重新调度；runNow=true 时立即执行一次 */
  kick: (runNow?: boolean) => void
  /** 暂停轮询（不销毁监听，可随时 start/kick 恢复） */
  pause: () => void
  /** 彻底停止并释放定时器 */
  stop: () => void
}

/**
 * 面向 `<keep-alive>` + 弱网远程访问的串行自适应轮询器：
 * 1. 严格串行（等上一次请求完成后再排程下一次），杜绝弱网/frp 抖动时的请求堆积；
 * 2. 自动响应 `<keep-alive>` 的 `onDeactivated` / `onActivated`，切走页面即刻 0 请求；
 * 3. 自动响应 `visibilitychange`，锁屏/切后台即刻暂停，切回前台自动续传刷新。
 */
export function useSmartPoll(
  task: () => Promise<void> | void,
  options: SmartPollOptions,
): SmartPollHandle {
  const runOnResume = options.runOnResume ?? true

  let timer: ReturnType<typeof setTimeout> | null = null
  let started = false
  let active = true
  let hasDeactivated = false
  let disposed = false
  let running = false
  let pendingImmediate = false
  let generation = 0

  const isVisible = () =>
    typeof document === 'undefined' || document.visibilityState !== 'hidden'

  const canRun = () =>
    !disposed && started && active && isVisible() && (options.enabled ? options.enabled() : true)

  function clearTimer(): void {
    if (timer !== null) {
      clearTimeout(timer)
      timer = null
    }
  }

  function scheduleNext(gen: number): void {
    if (gen !== generation || !canRun()) return
    const delayMs = options.getIntervalMs()
    if (delayMs === null || delayMs <= 0) return
    clearTimer()
    timer = setTimeout(() => {
      timer = null
      void executeOnce(gen)
    }, delayMs)
  }

  async function executeOnce(gen: number): Promise<void> {
    if (gen !== generation || !canRun()) return
    if (running) {
      pendingImmediate = true
      return
    }
    running = true
    try {
      await task()
    } catch {
      // 由调用方自行处理业务异常，防止未捕获错误打断后续调度
    } finally {
      running = false
    }
    if (!canRun()) {
      pendingImmediate = false
      return
    }
    if (pendingImmediate) {
      pendingImmediate = false
      void executeOnce(generation)
      return
    }
    if (gen !== generation) return
    scheduleNext(gen)
  }

  function resume(immediate: boolean): void {
    if (!canRun()) return
    generation += 1
    const gen = generation
    clearTimer()
    if (immediate) {
      void executeOnce(gen)
    } else {
      scheduleNext(gen)
    }
  }

  function pause(): void {
    generation += 1
    pendingImmediate = false
    clearTimer()
  }

  function start(runImmediately = false): void {
    if (disposed) return
    started = true
    resume(runImmediately)
  }

  function kick(runNow = false): void {
    if (disposed || !started) return
    if (!canRun()) {
      pause()
      return
    }
    resume(runNow)
  }

  function stop(): void {
    started = false
    pause()
  }

  function onVisibilityChange(): void {
    if (disposed || !started || !active) return
    if (isVisible()) {
      resume(runOnResume)
    } else {
      pause()
    }
  }

  onMounted(() => {
    if (typeof document !== 'undefined') {
      document.addEventListener('visibilitychange', onVisibilityChange)
    }
  })

  onDeactivated(() => {
    hasDeactivated = true
    active = false
    pause()
  })

  onActivated(() => {
    active = true
    if (hasDeactivated && started) {
      resume(runOnResume)
    }
  })

  onBeforeUnmount(() => {
    disposed = true
    stop()
    if (typeof document !== 'undefined') {
      document.removeEventListener('visibilitychange', onVisibilityChange)
    }
  })

  return { start, kick, pause, stop }
}
