<template>
  <section class="camera-panel" :class="{ compact }">
    <header class="camera-panel-head">
      <div class="camera-panel-title">
        <span class="cam-live-dot" :class="{ active: mode === 'server' && hasFrame }" />
        <span>{{ title }}</span>
        <span v-if="!compact && resolutionText" class="cam-res-hint">{{ resolutionText }}</span>
      </div>
      <div class="camera-panel-actions">
        <template v-if="!compact">
          <a-select
            v-model:value="selectedDevice"
            size="small"
            class="device-select"
            :options="deviceOptions"
            :loading="loadingDevices"
            placeholder="选择设备"
            @change="onDeviceChange"
          />
          <a-select
            v-model:value="resolution"
            size="small"
            class="resolution-select"
            :options="RESOLUTION_OPTIONS"
            @change="onResolutionChange"
          />
          <a-select
            v-model:value="rotation"
            size="small"
            class="rotation-select"
            :options="ROTATION_OPTIONS"
            @change="onRotationChange"
          />
          <button
            type="button"
            class="save-cam-btn"
            :class="{ dirty: hasUnsavedChanges, saved: !hasUnsavedChanges && Boolean(selectedDevice) }"
            :disabled="!selectedDevice || saving"
            @click="onSaveClick"
          >
            <CheckOutlined v-if="!hasUnsavedChanges && selectedDevice && !saving" class="save-check-icon" />
            <span>{{ saving ? '保存中...' : (hasUnsavedChanges ? '保存' : '已保存') }}</span>
          </button>
          <button
            v-if="index === 1 && depthAvailable"
            type="button"
            class="depth-toggle-btn"
            :class="{ active: showDepth }"
            :title="depthInfoTitle"
            @click="toggleDepthPreview"
          >
            {{ showDepth ? '返回彩色' : '深度图' }}
          </button>
          <button
            type="button"
            class="cam-icon-btn"
            title="拍照保存"
            aria-label="拍照保存"
            :disabled="mode !== 'server' || snapping"
            @click="takeSnapshot"
          >
            <CameraOutlined />
          </button>
        </template>
        <button
          type="button"
          class="cam-icon-btn"
          title="刷新画面"
          aria-label="刷新画面"
          @click="reload"
        >
          <ReloadOutlined />
        </button>
      </div>
    </header>

    <div class="camera-stage" :style="stageStyle">
      <canvas
        v-show="mode === 'server' && hasFrame && !showDepth"
        ref="canvasEl"
        class="preview-media"
      />
      <img
        v-if="showDepth && depthImgUrl"
        :src="depthImgUrl"
        alt="深度伪彩图"
        class="preview-media depth-preview-img"
        @click="onDepthStageClick"
      />
      <div
        v-if="showDepth && depthProbePoint"
        class="depth-probe-crosshair"
        :style="{ left: `${depthProbePoint.pctX}%`, top: `${depthProbePoint.pctY}%` }"
      />
      <div v-if="showDepth" class="depth-hud-bar">
        <span v-if="depthProbeText">{{ depthProbeText }}</span>
        <span v-else>点击画面任意位置测距（{{ depthUsbHint }}）</span>
      </div>
      <div v-if="mode === 'idle' || !hasFrame" class="placeholder">
        <VideoCameraOutlined class="placeholder-icon" />
        <p>{{ selectedDevice ? (mode === 'server' ? '正在连接相机画面...' : '已保存的相机未连接') : '未配置相机' }}</p>
        <span v-if="!selectedDevice">请选择腕部相机并点击「保存」</span>
        <span v-else-if="mode === 'idle'">请检查腕部相机 USB 连接后点击刷新，或重新选择并保存</span>
      </div>
    </div>

    <div v-if="error" class="camera-error">{{ error }}</div>

    <CameraLockBar v-if="!compact && index === 1" :device="selectedDevice" />
  </section>
</template>

<script setup lang="ts">
import { computed, onActivated, onBeforeUnmount, onDeactivated, onMounted, ref } from 'vue'
import {
  App as AntApp,
  Select as ASelect,
} from 'ant-design-vue'
import { CameraOutlined, CheckOutlined, ReloadOutlined, VideoCameraOutlined } from '@ant-design/icons-vue'
import CameraLockBar from './CameraLockBar.vue'
import { api, errorMessage } from '../api'
import type { CameraDevice, CameraDevicesResponse, SettingsResponse } from '../types'

const props = withDefaults(defineProps<{ index: 1 | 2; title: string; compact?: boolean }>(), {
  compact: false,
})

type PreviewMode = 'idle' | 'server'

const FPS = 30
const RESOLUTION_OPTIONS = [
  { label: '640 × 480 (30fps)', value: '640x480' },
  { label: '1280 × 720 (高清)', value: '1280x720' },
  { label: '1920 × 1080', value: '1920x1080' },
]
const ROTATION_OPTIONS = [
  { label: '0°', value: 0 },
  { label: '90°', value: 90 },
  { label: '180°', value: 180 },
  { label: '270°', value: 270 },
]

const { message } = AntApp.useApp()

const canvasEl = ref<HTMLCanvasElement | null>(null)
const devices = ref<CameraDevice[]>([])
const selectedDevice = ref<string | undefined>(undefined)
const savedDevice = ref<string>('')
const savedResolution = ref('640x480')
const savedRotation = ref(0)
const resolution = ref('640x480')
const rotation = ref(0)
const mode = ref<PreviewMode>('idle')
const hasFrame = ref(false)
interface DepthStatusResponse {
  available: boolean
  depth_device?: string
  product?: string
  usb_speed_mbps?: number
  depth_scale_mm?: number
}

interface DepthProbeResponse {
  ok: boolean
  u: number
  v: number
  distance_mm: number | null
  height_above_table_mm: number | null
  valid_ratio: number
}

const loadingDevices = ref(false)
const saving = ref(false)
const depthAvailable = ref(false)
const depthProduct = ref('')
const depthUsbMbps = ref(480)
const showDepth = ref(false)
const depthImgUrl = ref('')
const depthProbePoint = ref<{ pctX: number; pctY: number } | null>(null)
const depthProbeText = ref('')
let depthTimer: ReturnType<typeof setTimeout> | null = null
let depthAbortCtrl: AbortController | null = null

const depthUsbHint = computed(() => (depthUsbMbps.value >= 5000 ? 'USB 3.0' : 'USB 2.0 15fps'))
const depthInfoTitle = computed(() =>
  depthProduct.value ? `${depthProduct.value} 实时深度图与点选测距` : '切换深度伪彩预览与点选测距',
)
const snapping = ref(false)
const error = ref('')
const resolutionText = ref('')

const BOUNDARY_BYTES = new TextEncoder().encode('--frame')
const HEADER_END_BYTES = new Uint8Array([13, 10, 13, 10])
const TEXT_DECODER = new TextDecoder('ascii')
const STALL_TIMEOUT_MS = 4000
const MAX_BUFFER_BYTES = 4 * 1024 * 1024

let abortCtrl: AbortController | null = null
let activeWs: WebSocket | null = null
let wsSupported = true
let wsFallbackUntil = 0
let streamSessionId = 0
let watchdogTimer: ReturnType<typeof setInterval> | null = null
let reconnectTimer: ReturnType<typeof setTimeout> | null = null
let lastFrameAt = 0
let painting = false
let pendingJpeg: Uint8Array | null = null
let cachedCtx: CanvasRenderingContext2D | null = null
let cachedCanvasEl: HTMLCanvasElement | null = null
let unmounted = false
let isActiveView = true
let pausedByVisibility = false

function isRemoteAccessHost(): boolean {
  const host = location.hostname
  if (host === 'localhost' || host === '127.0.0.1' || host === '::1') return false
  if (/^(10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.)/.test(host)) return false
  return true
}

const deviceOptions = computed(() => {
  const opts = devices.value.map((item) => ({
    label: `${item.name} (${item.device})`,
    value: item.device,
  }))
  // 若已保存设备当前离线，仍保留在下拉框中展示而不静默替换成电脑自带摄像头
  if (selectedDevice.value && !opts.some((o) => o.value === selectedDevice.value)) {
    opts.unshift({
      label: `已保存（当前未连接） (${selectedDevice.value})`,
      value: selectedDevice.value,
    })
  }
  return opts
})

const hasUnsavedChanges = computed(() => (
  (selectedDevice.value || '') !== savedDevice.value
  || resolution.value !== savedResolution.value
  || rotation.value !== savedRotation.value
))

function cameraConfig(data: SettingsResponse): { device: string; resolution: string; rotation: number } {
  return props.index === 1
    ? {
        device: data.camera_device,
        resolution: data.camera_resolution,
        rotation: data.camera_rotation,
      }
    : {
        device: data.camera2_device,
        resolution: data.camera2_resolution,
        rotation: data.camera2_rotation,
      }
}

function currentSize(): { width: number; height: number } {
  const [width, height] = resolution.value.split('x').map(Number)
  return { width: width || 640, height: height || 480 }
}

const stageStyle = computed(() => {
  if (props.compact) return undefined
  const { width, height } = currentSize()
  const swap = rotation.value === 90 || rotation.value === 270
  const w = swap ? height : width
  const h = swap ? width : height
  return {
    aspectRatio: `${w} / ${h}`,
    maxWidth: `min(100%, calc((100vh - 280px) * ${w} / ${h}))`,
  }
})

function indexOfBytes(haystack: Uint8Array, needle: Uint8Array, from = 0): number {
  const limit = haystack.length - needle.length
  outer: for (let i = from; i <= limit; i += 1) {
    for (let j = 0; j < needle.length; j += 1) {
      if (haystack[i + j] !== needle[j]) continue outer
    }
    return i
  }
  return -1
}

function concatBytes(a: Uint8Array, b: Uint8Array): Uint8Array {
  if (a.length === 0) return b
  const merged = new Uint8Array(a.length + b.length)
  merged.set(a, 0)
  merged.set(b, a.length)
  return merged
}

function clearTimers(): void {
  if (watchdogTimer) {
    clearInterval(watchdogTimer)
    watchdogTimer = null
  }
  if (reconnectTimer) {
    clearTimeout(reconnectTimer)
    reconnectTimer = null
  }
}

function abortActiveStream(): void {
  if (activeWs) {
    activeWs.onopen = null
    activeWs.onmessage = null
    activeWs.onerror = null
    activeWs.onclose = null
    try {
      activeWs.close()
    } catch {
      // ignore
    }
    activeWs = null
  }
  if (abortCtrl) {
    abortCtrl.abort()
    abortCtrl = null
  }
  pendingJpeg = null
}

async function drawJpegBytes(jpeg: Uint8Array, sessionId: number): Promise<boolean> {
  const blob = new Blob([jpeg as BlobPart], { type: 'image/jpeg' })
  let bitmap: ImageBitmap | null = null
  try {
    bitmap = await createImageBitmap(blob)
    if (sessionId !== streamSessionId || unmounted || !isActiveView || mode.value !== 'server') {
      return false
    }
    const canvas = canvasEl.value
    if (canvas) {
      if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
        canvas.width = bitmap.width
        canvas.height = bitmap.height
      }
      if (cachedCanvasEl !== canvas) {
        cachedCanvasEl = canvas
        cachedCtx = canvas.getContext('2d', { alpha: false })
      }
      if (cachedCtx) {
        cachedCtx.imageSmoothingEnabled = true
        cachedCtx.imageSmoothingQuality = 'high'
        cachedCtx.drawImage(bitmap, 0, 0)
      }
    }
    const nextRes = `${bitmap.width} × ${bitmap.height}`
    if (resolutionText.value !== nextRes) resolutionText.value = nextRes
    if (!hasFrame.value) hasFrame.value = true
    if (error.value) error.value = ''
    return true
  } catch {
    return false
  } finally {
    bitmap?.close()
  }
}

async function paintLatestFrame(sessionId: number): Promise<void> {
  if (painting) return
  painting = true
  try {
    while (pendingJpeg && sessionId === streamSessionId && !unmounted && isActiveView) {
      const jpeg = pendingJpeg
      pendingJpeg = null
      await drawJpegBytes(jpeg, sessionId)
    }
  } finally {
    painting = false
  }
}

function enqueueJpeg(jpeg: Uint8Array, sessionId: number): void {
  lastFrameAt = performance.now()
  pendingJpeg = jpeg
  void paintLatestFrame(sessionId)
}

function scheduleReconnect(sessionId: number, delayMs: number): void {
  if (unmounted || sessionId !== streamSessionId || !selectedDevice.value) return
  if (reconnectTimer) clearTimeout(reconnectTimer)
  reconnectTimer = setTimeout(() => {
    reconnectTimer = null
    if (!unmounted && sessionId === streamSessionId && selectedDevice.value) {
      void connectStream(sessionId)
    }
  }, delayMs)
}

function connectWsStream(sessionId: number): void {
  if (unmounted || sessionId !== streamSessionId || !selectedDevice.value) return
  abortActiveStream()
  const { width, height } = currentSize()
  const remote = isRemoteAccessHost()
  // 远程访问自动启用轻量重压（quality=72，小窗限宽 480px）与 Pull-ACK 流控，彻底消除代理/弱网延迟积压
  const maxFps = remote ? (props.compact ? 16 : 20) : FPS
  const quality = remote ? (props.compact ? 68 : 74) : 0
  const maxWidth = remote && props.compact && width > 480 ? 480 : 0
  const protocol = location.protocol === 'https:' ? 'wss' : 'ws'
  const url = (
    `${protocol}://${location.host}/ws/camera?device=${encodeURIComponent(selectedDevice.value)}`
    + `&width=${width}&height=${height}&fps=${FPS}&rotate=${rotation.value}`
    + `&max_fps=${maxFps}&quality=${quality}&max_width=${maxWidth}`
  )
  lastFrameAt = performance.now()
  let receivedAny = false
  let opened = false
  const ws = new WebSocket(url)
  ws.binaryType = 'arraybuffer'
  activeWs = ws

  ws.onopen = () => {
    opened = true
    lastFrameAt = performance.now()
  }

  ws.onmessage = async (event: MessageEvent) => {
    if (unmounted || sessionId !== streamSessionId || activeWs !== ws) return
    if (!(event.data instanceof ArrayBuffer)) return
    receivedAny = true
    lastFrameAt = performance.now()
    try {
      await drawJpegBytes(new Uint8Array(event.data), sessionId)
    } finally {
      // 渲染完当前帧后务必回传 1 字节 ACK，避免后端等待超时导致画面停顿 8 秒
      if (activeWs === ws && ws.readyState === WebSocket.OPEN && sessionId === streamSessionId && !unmounted && isActiveView) {
        try {
          ws.send('n')
        } catch {
          // ignore
        }
      }
    }
  }

  ws.onerror = () => {
    if (!opened && !receivedAny && activeWs === ws) {
      // 旧后端尚未重启或代理未开放 /ws/camera 时，自动无感降级到 MJPEG
      wsSupported = false
      wsFallbackUntil = performance.now() + 20000
      abortActiveStream()
      void connectMjpegStream(sessionId)
    }
  }

  ws.onclose = (ev: CloseEvent) => {
    if (activeWs !== ws) return
    activeWs = null
    if (unmounted || sessionId !== streamSessionId || mode.value !== 'server') return
    if (!receivedAny && !opened && ev.code !== 4401) {
      wsSupported = false
      wsFallbackUntil = performance.now() + 20000
      void connectMjpegStream(sessionId)
      return
    }
    scheduleReconnect(sessionId, 450)
  }
}

async function connectMjpegStream(sessionId: number): Promise<void> {
  if (unmounted || sessionId !== streamSessionId || !selectedDevice.value) return
  abortActiveStream()
  const ctrl = new AbortController()
  abortCtrl = ctrl
  const { width, height } = currentSize()
  const remote = isRemoteAccessHost()
  const maxFps = remote ? (props.compact ? 12 : 16) : FPS
  const url = (
    `/api/camera/stream?device=${encodeURIComponent(selectedDevice.value)}`
    + `&width=${width}&height=${height}&fps=${FPS}&max_fps=${maxFps}&rotate=${rotation.value}&t=${Date.now()}`
  )
  lastFrameAt = performance.now()
  try {
    const resp = await fetch(url, {
      signal: ctrl.signal,
      cache: 'no-store',
    })
    if (!resp.ok || !resp.body) {
      throw new Error(`HTTP ${resp.status}`)
    }
    const reader = resp.body.getReader()
    let buf: Uint8Array = new Uint8Array(0)
    while (!unmounted && sessionId === streamSessionId) {
      const { value, done } = await reader.read()
      if (done) break
      if (!value || value.length === 0) continue
      buf = concatBytes(buf, value)
      if (buf.length > MAX_BUFFER_BYTES) {
        buf = new Uint8Array(0)
        continue
      }
      let newestInChunk: Uint8Array | null = null
      while (true) {
        const boundaryIdx = indexOfBytes(buf, BOUNDARY_BYTES)
        if (boundaryIdx === -1) {
          if (buf.length > 16) {
            buf = buf.subarray(buf.length - 16)
          }
          break
        }
        if (boundaryIdx > 0) {
          buf = buf.subarray(boundaryIdx)
        }
        const headerEnd = indexOfBytes(buf, HEADER_END_BYTES)
        if (headerEnd === -1) break
        const headerText = TEXT_DECODER.decode(buf.subarray(0, headerEnd))
        const bodyStart = headerEnd + 4
        const lenMatch = /Content-Length:\s*(\d+)/i.exec(headerText)
        if (lenMatch) {
          const contentLen = Number(lenMatch[1])
          if (!Number.isFinite(contentLen) || contentLen <= 0 || contentLen > MAX_BUFFER_BYTES) {
            buf = buf.subarray(bodyStart)
            continue
          }
          if (buf.length < bodyStart + contentLen) break
          newestInChunk = buf.slice(bodyStart, bodyStart + contentLen)
          buf = buf.subarray(bodyStart + contentLen)
        } else {
          const nextBoundary = indexOfBytes(buf, BOUNDARY_BYTES, bodyStart)
          if (nextBoundary === -1) break
          newestInChunk = buf.slice(bodyStart, nextBoundary)
          buf = buf.subarray(nextBoundary)
        }
      }
      if (newestInChunk) {
        enqueueJpeg(newestInChunk, sessionId)
      }
    }
    // 服务端流意外 EOF（如重启或代理切断）时静默保留当前画面并立即重连，绝不永久定格
    if (!unmounted && sessionId === streamSessionId && !ctrl.signal.aborted) {
      scheduleReconnect(sessionId, 350)
    }
  } catch (err) {
    if (unmounted || sessionId !== streamSessionId || ctrl.signal.aborted) return
    if (!hasFrame.value) {
      error.value = `相机重连中: ${errorMessage(err)}`
    }
    scheduleReconnect(sessionId, 800)
  }
}

async function connectStream(sessionId: number): Promise<void> {
  if (!wsSupported && performance.now() >= wsFallbackUntil) {
    wsSupported = true
  }
  if (wsSupported && typeof WebSocket !== 'undefined') {
    connectWsStream(sessionId)
    return
  }
  await connectMjpegStream(sessionId)
}

async function loadSettings(): Promise<void> {
  try {
    const data = await api<SettingsResponse>('/api/settings')
    const cfg = cameraConfig(data)
    savedDevice.value = cfg.device || ''
    selectedDevice.value = cfg.device || undefined
    if (RESOLUTION_OPTIONS.some((item) => item.value === cfg.resolution)) {
      resolution.value = cfg.resolution
      savedResolution.value = cfg.resolution
    }
    if (ROTATION_OPTIONS.some((item) => item.value === cfg.rotation)) {
      rotation.value = cfg.rotation
      savedRotation.value = cfg.rotation
    }
  } catch (err) {
    console.warn(`读取相机 ${props.index} 配置失败`, err)
  }
}

async function loadDevices(): Promise<void> {
  loadingDevices.value = true
  try {
    const res = await api<CameraDevicesResponse>('/api/camera/devices')
    devices.value = res.devices || []
    // 兼容旧配置存的 /dev/videoN 与新接口返回的 /dev/v4l/by-id/... (videoN) 自动精确匹配；
    // 绝不静默回退到 devices[0]（防止误用电脑自带摄像头）
    if (selectedDevice.value && !devices.value.some((item) => item.device === selectedDevice.value)) {
      const m = /^\/dev\/(video\d+)$/.exec(selectedDevice.value)
      if (m) {
        const matched = devices.value.find((item) => item.name.includes(`(${m[1]})`))
        if (matched) {
          selectedDevice.value = matched.device
        }
      }
    }
  } catch (err) {
    error.value = `获取相机设备失败: ${errorMessage(err)}`
  } finally {
    loadingDevices.value = false
  }
}

function openCamera(): void {
  if (!selectedDevice.value) {
    closePreview()
    return
  }
  clearTimers()
  abortActiveStream()
  streamSessionId += 1
  const sid = streamSessionId
  error.value = ''
  mode.value = 'server'
  lastFrameAt = performance.now()
  // 主动停帧看门狗：若超过 4 秒未收到新帧（如网络/代理卡死或采集重启），自动断开并无缝重连
  watchdogTimer = setInterval(() => {
    if (unmounted || sid !== streamSessionId || mode.value !== 'server') return
    if (document.visibilityState === 'hidden') return
    if (performance.now() - lastFrameAt > STALL_TIMEOUT_MS) {
      lastFrameAt = performance.now()
      abortActiveStream()
      scheduleReconnect(sid, 150)
    }
  }, 1000)
  void connectStream(sid)
}

function stopDepthPreview(): void {
  if (depthTimer !== null) {
    clearTimeout(depthTimer)
    depthTimer = null
  }
  if (depthAbortCtrl) {
    depthAbortCtrl.abort()
    depthAbortCtrl = null
  }
  if (depthImgUrl.value) {
    URL.revokeObjectURL(depthImgUrl.value)
    depthImgUrl.value = ''
  }
}

async function checkDepthStatus(): Promise<void> {
  if (props.compact || props.index !== 1 || !selectedDevice.value) {
    depthAvailable.value = false
    showDepth.value = false
    stopDepthPreview()
    return
  }
  try {
    const res = await api<DepthStatusResponse>(
      `/api/camera/depth/status?device=${encodeURIComponent(selectedDevice.value)}`,
    )
    depthAvailable.value = Boolean(res.available)
    depthProduct.value = res.product || ''
    depthUsbMbps.value = Number(res.usb_speed_mbps || 480)
    if (!depthAvailable.value && showDepth.value) {
      showDepth.value = false
      stopDepthPreview()
    }
  } catch {
    depthAvailable.value = false
  }
}

async function pollDepthFrame(): Promise<void> {
  if (unmounted || !showDepth.value || !selectedDevice.value || !isActiveView || document.visibilityState === 'hidden') {
    return
  }
  const ctrl = new AbortController()
  depthAbortCtrl = ctrl
  try {
    const url = `/api/camera/depth/preview?device=${encodeURIComponent(selectedDevice.value)}&rotate=${rotation.value}&t=${Date.now()}`
    const resp = await fetch(url, { signal: ctrl.signal, cache: 'no-store' })
    if (resp.ok) {
      const blob = await resp.blob()
      if (!unmounted && showDepth.value && !ctrl.signal.aborted) {
        const nextUrl = URL.createObjectURL(blob)
        const prevUrl = depthImgUrl.value
        depthImgUrl.value = nextUrl
        if (prevUrl) URL.revokeObjectURL(prevUrl)
      }
    }
  } catch {
    // 忽略取消或偶发单帧失败
  } finally {
    if (depthAbortCtrl === ctrl) {
      depthAbortCtrl = null
    }
    if (!unmounted && showDepth.value && isActiveView && !document.hidden) {
      depthTimer = setTimeout(() => {
        void pollDepthFrame()
      }, 320)
    }
  }
}

function toggleDepthPreview(): void {
  if (!depthAvailable.value) return
  showDepth.value = !showDepth.value
  depthProbePoint.value = null
  depthProbeText.value = ''
  if (showDepth.value) {
    void pollDepthFrame()
  } else {
    stopDepthPreview()
  }
}

async function onDepthStageClick(ev: MouseEvent): Promise<void> {
  const el = ev.currentTarget as HTMLElement | null
  if (!el || !selectedDevice.value) return
  const rect = el.getBoundingClientRect()
  if (rect.width <= 0 || rect.height <= 0) return
  const rx = Math.max(0, Math.min(1, (ev.clientX - rect.left) / rect.width))
  const ry = Math.max(0, Math.min(1, (ev.clientY - rect.top) / rect.height))
  depthProbePoint.value = { pctX: rx * 100, pctY: ry * 100 }
  depthProbeText.value = '测距中...'
  try {
    const u = Math.round(rx * 1000)
    const v = Math.round(ry * 1000)
    const res = await api<DepthProbeResponse>(
      `/api/camera/depth/probe?u=${u}&v=${v}&device=${encodeURIComponent(selectedDevice.value)}&rotate=${rotation.value}`,
    )
    if (!res.ok || res.distance_mm === null) {
      depthProbeText.value = `(${u}, ${v}) 无有效深度（透明表面或近距盲区，有效率 ${Math.round(res.valid_ratio * 100)}%）`
      return
    }
    const hPart = res.height_above_table_mm !== null ? ` | 距桌高 ${res.height_above_table_mm}mm` : ''
    depthProbeText.value = `(${u}, ${v}) 距镜头 ${res.distance_mm}mm${hPart} | 有效率 ${Math.round(res.valid_ratio * 100)}%`
  } catch (err) {
    depthProbeText.value = `测距失败: ${errorMessage(err)}`
  }
}

function closePreview(): void {
  streamSessionId += 1
  clearTimers()
  abortActiveStream()
  mode.value = 'idle'
  hasFrame.value = false
  resolutionText.value = ''
}

function pauseStreamKeepFrame(): void {
  stopDepthPreview()
  if (mode.value !== 'server') return
  pausedByVisibility = true
  streamSessionId += 1
  clearTimers()
  abortActiveStream()
}

function resumeStreamIfPaused(): void {
  if (!pausedByVisibility || unmounted || !isActiveView || document.visibilityState === 'hidden') return
  pausedByVisibility = false
  if (selectedDevice.value) {
    openCamera()
    if (showDepth.value) {
      void pollDepthFrame()
    }
  }
}

function onVisibilityChange(): void {
  if (document.visibilityState === 'hidden') {
    pauseStreamKeepFrame()
    return
  }
  if (pausedByVisibility) {
    resumeStreamIfPaused()
    return
  }
  if (mode.value === 'server' && selectedDevice.value && performance.now() - lastFrameAt > STALL_TIMEOUT_MS) {
    const sid = streamSessionId
    lastFrameAt = performance.now()
    abortActiveStream()
    scheduleReconnect(sid, 100)
  }
}

async function saveSettings(showToast = false): Promise<void> {
  if (!selectedDevice.value) return
  saving.value = true
  try {
    await api('/api/settings/camera', 'POST', {
      slot: props.index,
      device: selectedDevice.value,
      resolution: resolution.value,
      rotation: rotation.value,
    })
    savedDevice.value = selectedDevice.value
    savedResolution.value = resolution.value
    savedRotation.value = rotation.value
    if (showToast) {
      message.success(`${props.title}配置已保存`)
    }
  } catch (err) {
    if (showToast) {
      message.error(`保存失败: ${errorMessage(err)}`)
    } else {
      console.warn(`保存相机 ${props.index} 配置失败`, err)
    }
  } finally {
    saving.value = false
  }
}

async function onSaveClick(): Promise<void> {
  await saveSettings(true)
  if (selectedDevice.value && devices.value.some((item) => item.device === selectedDevice.value)) {
    openCamera()
  }
}

function onDeviceChange(): void {
  if (!selectedDevice.value) {
    closePreview()
    return
  }
  // 切换下拉框先实时预览确认画面，点击「保存」后再持久写入配置
  openCamera()
  void checkDepthStatus()
}

function onResolutionChange(): void {
  if (!selectedDevice.value) return
  openCamera()
}

function onRotationChange(): void {
  if (!selectedDevice.value) return
  openCamera()
  if (showDepth.value) {
    stopDepthPreview()
    void pollDepthFrame()
  }
}

function takeSnapshot(): void {
  const canvas = canvasEl.value
  if (!canvas || mode.value !== 'server' || !hasFrame.value) return
  snapping.value = true
  try {
    canvas.toBlob((blob) => {
      if (!blob) {
        message.error('截图失败')
        return
      }
      const url = URL.createObjectURL(blob)
      const link = document.createElement('a')
      link.href = url
      link.download = `camera-${props.index}-${Date.now()}.jpg`
      link.click()
      window.setTimeout(() => URL.revokeObjectURL(url), 0)
      message.success('截图已保存')
    }, 'image/jpeg', 0.96)
  } catch (err) {
    message.error(`截图失败: ${errorMessage(err)}`)
  } finally {
    snapping.value = false
  }
}

async function reload(): Promise<void> {
  wsSupported = true
  wsFallbackUntil = 0
  await Promise.all([loadSettings(), loadDevices()])
  if (selectedDevice.value && devices.value.some((item) => item.device === selectedDevice.value)) {
    openCamera()
    void checkDepthStatus()
  } else {
    closePreview()
    depthAvailable.value = false
    showDepth.value = false
    stopDepthPreview()
  }
}

onMounted(async () => {
  isActiveView = true
  document.addEventListener('visibilitychange', onVisibilityChange)
  await Promise.all([loadSettings(), loadDevices()])
  if (unmounted) return
  if (selectedDevice.value && devices.value.some((item) => item.device === selectedDevice.value)) {
    void checkDepthStatus()
    if (isActiveView && document.visibilityState !== 'hidden') {
      openCamera()
    } else {
      mode.value = 'server'
      pausedByVisibility = true
    }
  } else {
    closePreview()
  }
})

async function syncCompactSettingsAndResume(): Promise<void> {
  if (props.compact) {
    const prevDev = selectedDevice.value
    const prevRes = resolution.value
    const prevRot = rotation.value
    await loadSettings()
    if (unmounted || !isActiveView) return
    const changed = (
      selectedDevice.value !== prevDev
      || resolution.value !== prevRes
      || rotation.value !== prevRot
    )
    if (changed || (mode.value === 'idle' && selectedDevice.value)) {
      await loadDevices()
      if (unmounted || !isActiveView) return
      if (selectedDevice.value && devices.value.some((item) => item.device === selectedDevice.value)) {
        pausedByVisibility = false
        openCamera()
        return
      }
    }
  }
  if (pausedByVisibility) {
    resumeStreamIfPaused()
    return
  }
  // 切回页面时若处于预览态但底层连接已断开/卡顿，立即重建实时流
  if (mode.value === 'server' && selectedDevice.value && document.visibilityState !== 'hidden') {
    if ((!activeWs && !abortCtrl) || (performance.now() - lastFrameAt > STALL_TIMEOUT_MS)) {
      openCamera()
    }
  }
}

onActivated(() => {
  isActiveView = true
  cachedCtx = null
  cachedCanvasEl = null
  void syncCompactSettingsAndResume()
})

onDeactivated(() => {
  isActiveView = false
  pauseStreamKeepFrame()
})

onBeforeUnmount(() => {
  unmounted = true
  isActiveView = false
  cachedCtx = null
  cachedCanvasEl = null
  document.removeEventListener('visibilitychange', onVisibilityChange)
  stopDepthPreview()
  closePreview()
})
</script>

<style scoped>
.camera-panel {
  display: flex;
  flex-direction: column;
  gap: 16px;
  width: 100%;
  min-width: 0;
  overflow: hidden;
  padding: 0;
  border: none;
  border-radius: 0;
  background: transparent;
  box-shadow: none;
}

.camera-panel-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 12px;
  padding-bottom: 14px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.06);
}

.camera-panel-title {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
}

.cam-live-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #cbd5e1;
  transition: background-color 0.2s, box-shadow 0.2s;
}

.cam-live-dot.active {
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.16);
}

.camera-tag {
  max-width: 260px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  margin-inline-end: 0;
  font-weight: 400;
}

.camera-panel-actions {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 8px;
}

.device-select { width: 240px; }
.resolution-select { width: 156px; }
.rotation-select { width: 86px; }

.save-cam-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 4px;
  height: 26px;
  padding: 0 11px;
  border-radius: 7px;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  border: 1px solid rgba(15, 23, 42, 0.12);
  background: #ffffff;
  color: #475569;
  transition: background-color 0.15s ease, border-color 0.15s ease, color 0.15s ease, transform 0.12s ease;
}

.save-cam-btn.dirty {
  background: #0f172a;
  border-color: #0f172a;
  color: #ffffff;
}

.save-cam-btn.dirty:hover:not(:disabled) {
  background: #1e293b;
  border-color: #1e293b;
}

.save-cam-btn.saved {
  background: #f0fdf4;
  border-color: rgba(16, 185, 129, 0.28);
  color: #047857;
}

.save-cam-btn.saved:hover:not(:disabled) {
  background: #dcfce7;
}

.save-cam-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.save-cam-btn:not(:disabled):active,
.cam-icon-btn:not(:disabled):active {
  transform: scale(0.96);
}

.save-check-icon {
  font-size: 11px;
}

.cam-icon-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 26px;
  height: 26px;
  border-radius: 7px;
  border: 1px solid transparent;
  background: transparent;
  color: #64748b;
  font-size: 13px;
  cursor: pointer;
  transition: background-color 0.15s ease, color 0.15s ease, border-color 0.15s ease, transform 0.12s ease;
}

.cam-icon-btn:hover:not(:disabled) {
  background: rgba(15, 23, 42, 0.05);
  color: #0f172a;
}

.cam-icon-btn:disabled {
  opacity: 0.35;
  cursor: not-allowed;
}

.camera-stage {
  position: relative;
  width: 100%;
  max-height: calc(100vh - 280px);
  margin: 0 auto;
  aspect-ratio: 4 / 3;
  overflow: hidden;
  border-radius: 14px;
  background: #0f172a;
}

.preview-media {
  display: block;
  width: 100%;
  height: 100%;
  object-fit: contain;
}

.placeholder {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 6px;
  color: #9aa4b2;
  text-align: center;
}

.placeholder-icon {
  font-size: 34px;
  color: #6b7684;
}

.placeholder p {
  margin: 0;
  color: #cbd5e1;
  font-size: 14px;
  font-weight: 600;
}

.placeholder span { font-size: 12px; }

.camera-error {
  color: #ff7875;
  font-size: 12px;
}

.cam-res-hint {
  font-size: 12px;
  font-weight: 400;
  color: #94a3b8;
  font-family: var(--font-mono);
  margin-left: 2px;
}

.camera-panel.compact {
  padding: 0;
  border: none;
  border-radius: 0;
  background: transparent;
  box-shadow: none;
  gap: 10px;
}

.camera-panel.compact .camera-panel-head {
  padding: 0 2px;
  border-bottom: none;
  flex-wrap: nowrap;
}

.camera-panel.compact .camera-panel-title {
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.camera-panel.compact .camera-stage {
  aspect-ratio: 4 / 3;
  border-radius: 12px;
  background: #0f172a;
}

@media (max-width: 640px) {
  .device-select,
  .resolution-select,
  .rotation-select { width: 100%; }
  .camera-panel:not(.compact) .camera-panel-actions { width: 100%; }
}

.depth-toggle-btn {
  height: 26px;
  padding: 0 10px;
  border-radius: 999px;
  border: 1px solid #cbd5e1;
  background: #ffffff;
  color: #334155;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  transition: all 0.15s ease;
  white-space: nowrap;
}

.depth-toggle-btn:hover {
  border-color: #2563eb;
  color: #1d4ed8;
}

.depth-toggle-btn.active {
  background: #2563eb;
  border-color: #2563eb;
  color: #ffffff;
}

.depth-preview-img {
  cursor: crosshair;
}

.depth-probe-crosshair {
  position: absolute;
  width: 14px;
  height: 14px;
  margin-left: -7px;
  margin-top: -7px;
  border: 2px solid #ffffff;
  border-radius: 50%;
  box-shadow: 0 0 0 1.5px rgba(15, 23, 42, 0.75);
  pointer-events: none;
}

.depth-hud-bar {
  position: absolute;
  left: 10px;
  bottom: 10px;
  padding: 4px 10px;
  border-radius: 8px;
  background: rgba(15, 23, 42, 0.78);
  color: #f8fafc;
  font-size: 12px;
  font-variant-numeric: tabular-nums;
  pointer-events: none;
  backdrop-filter: blur(4px);
}

</style>
