<template>
  <section class="camera-panel" :class="{ compact }">
    <header class="camera-panel-head">
      <div class="camera-panel-title">
        <span class="cam-live-dot" :class="{ active: mode === 'server' && hasFrame }" />
        <span>{{ title }}</span>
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
          <a-tooltip title="拍照保存">
            <a-button size="small" shape="circle" :disabled="mode !== 'server'" :loading="snapping" @click="takeSnapshot">
              <template #icon><CameraOutlined /></template>
            </a-button>
          </a-tooltip>
        </template>
        <a-tooltip title="刷新画面">
          <a-button size="small" type="text" shape="circle" @click="reload">
            <template #icon><ReloadOutlined /></template>
          </a-button>
        </a-tooltip>
      </div>
    </header>

    <div class="camera-stage" :style="stageStyle">
      <canvas
        v-show="mode === 'server' && hasFrame"
        ref="canvasEl"
        class="preview-media"
      />
      <div v-if="mode === 'idle' || !hasFrame" class="placeholder">
        <VideoCameraOutlined class="placeholder-icon" />
        <p>{{ selectedDevice ? (mode === 'server' ? '正在连接相机画面...' : '等待相机画面') : '未配置相机' }}</p>
        <span v-if="!selectedDevice">请选择设备后自动开启</span>
      </div>
    </div>

    <div v-if="error" class="camera-error">{{ error }}</div>

    <div v-if="!compact" class="meta-row">
      <span class="meta-chip">{{ resolutionText || '--' }}</span>
      <span class="meta-chip">{{ sourceLabel }}</span>
      <span class="meta-chip device" :title="deviceLabel">{{ deviceLabel || '--' }}</span>
    </div>
  </section>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Select as ASelect,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import { CameraOutlined, ReloadOutlined, VideoCameraOutlined } from '@ant-design/icons-vue'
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
const resolution = ref('640x480')
const rotation = ref(0)
const mode = ref<PreviewMode>('idle')
const hasFrame = ref(false)
const loadingDevices = ref(false)
const snapping = ref(false)
const error = ref('')
const resolutionText = ref('')

const BOUNDARY_BYTES = new TextEncoder().encode('--frame')
const HEADER_END_BYTES = new Uint8Array([13, 10, 13, 10])
const TEXT_DECODER = new TextDecoder('ascii')
const STALL_TIMEOUT_MS = 4000
const MAX_BUFFER_BYTES = 4 * 1024 * 1024

let abortCtrl: AbortController | null = null
let streamSessionId = 0
let watchdogTimer: ReturnType<typeof setInterval> | null = null
let reconnectTimer: ReturnType<typeof setTimeout> | null = null
let lastFrameAt = 0
let painting = false
let pendingJpeg: Uint8Array | null = null
let unmounted = false

const sourceLabel = computed(() => (mode.value === 'server' ? '服务端相机' : '--'))
const deviceOptions = computed(() => devices.value.map((item) => ({
  label: `${item.name} (${item.device})`,
  value: item.device,
})))
const deviceLabel = computed(() => {
  const item = devices.value.find((entry) => entry.device === selectedDevice.value)
  return item ? `${item.name} (${item.device})` : selectedDevice.value || ''
})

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
    maxWidth: `min(100%, calc((100vh - 210px) * ${w} / ${h}))`,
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
  if (abortCtrl) {
    abortCtrl.abort()
    abortCtrl = null
  }
  pendingJpeg = null
}

async function paintLatestFrame(sessionId: number): Promise<void> {
  if (painting) return
  painting = true
  try {
    while (pendingJpeg && sessionId === streamSessionId && !unmounted) {
      const jpeg = pendingJpeg
      pendingJpeg = null
      const blob = new Blob([jpeg.slice().buffer], { type: 'image/jpeg' })
      let bitmap: ImageBitmap | null = null
      try {
        bitmap = await createImageBitmap(blob)
        if (sessionId !== streamSessionId || unmounted || mode.value !== 'server') {
          continue
        }
        const canvas = canvasEl.value
        if (canvas) {
          if (canvas.width !== bitmap.width || canvas.height !== bitmap.height) {
            canvas.width = bitmap.width
            canvas.height = bitmap.height
          }
          const ctx = canvas.getContext('2d')
          if (ctx) {
            ctx.drawImage(bitmap, 0, 0)
          }
        }
        resolutionText.value = `${bitmap.width} × ${bitmap.height}`
        hasFrame.value = true
        error.value = ''
      } catch {
        // 单帧解码异常直接跳过，等待下一帧
      } finally {
        bitmap?.close()
      }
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

async function connectStream(sessionId: number): Promise<void> {
  if (unmounted || sessionId !== streamSessionId || !selectedDevice.value) return
  abortActiveStream()
  const ctrl = new AbortController()
  abortCtrl = ctrl
  const { width, height } = currentSize()
  const url = (
    `/api/camera/stream?device=${encodeURIComponent(selectedDevice.value)}`
    + `&width=${width}&height=${height}&fps=${FPS}&rotate=${rotation.value}&t=${Date.now()}`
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

async function loadSettings(): Promise<void> {
  try {
    const data = await api<SettingsResponse>('/api/settings')
    const cfg = cameraConfig(data)
    if (cfg.device) selectedDevice.value = cfg.device
    if (RESOLUTION_OPTIONS.some((item) => item.value === cfg.resolution)) {
      resolution.value = cfg.resolution
    }
    if (ROTATION_OPTIONS.some((item) => item.value === cfg.rotation)) {
      rotation.value = cfg.rotation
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
    if (selectedDevice.value && !devices.value.some((item) => item.device === selectedDevice.value)) {
      selectedDevice.value = undefined
    }
    if (!selectedDevice.value && props.index === 1) {
      selectedDevice.value = devices.value[0]?.device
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

function closePreview(): void {
  streamSessionId += 1
  clearTimers()
  abortActiveStream()
  mode.value = 'idle'
  hasFrame.value = false
  resolutionText.value = ''
}

function onVisibilityChange(): void {
  if (document.visibilityState !== 'visible') return
  if (mode.value === 'server' && selectedDevice.value && performance.now() - lastFrameAt > STALL_TIMEOUT_MS) {
    const sid = streamSessionId
    lastFrameAt = performance.now()
    abortActiveStream()
    scheduleReconnect(sid, 100)
  }
}

async function saveSettings(): Promise<void> {
  if (!selectedDevice.value) return
  try {
    await api('/api/settings/camera', 'POST', {
      slot: props.index,
      device: selectedDevice.value,
      resolution: resolution.value,
      rotation: rotation.value,
    })
  } catch (err) {
    console.warn(`保存相机 ${props.index} 配置失败`, err)
  }
}

function onDeviceChange(): void {
  if (!selectedDevice.value) {
    closePreview()
    return
  }
  void saveSettings()
  openCamera()
}

function onResolutionChange(): void {
  if (!selectedDevice.value) return
  void saveSettings()
  openCamera()
}

function onRotationChange(): void {
  if (!selectedDevice.value) return
  void saveSettings()
  openCamera()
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
  await loadSettings()
  await loadDevices()
  if (selectedDevice.value) {
    if (!props.compact) {
      await saveSettings()
    }
    openCamera()
  }
}

onMounted(async () => {
  document.addEventListener('visibilitychange', onVisibilityChange)
  await loadSettings()
  await loadDevices()
  if (selectedDevice.value) {
    if (!props.compact) {
      await saveSettings()
    }
    openCamera()
  }
})

onBeforeUnmount(() => {
  unmounted = true
  document.removeEventListener('visibilitychange', onVisibilityChange)
  closePreview()
})
</script>

<style scoped>
.camera-panel {
  display: flex;
  flex-direction: column;
  gap: 12px;
  width: 100%;
  min-width: 0;
  overflow: hidden;
  padding: 16px 18px;
  border: 1px solid var(--border);
  border-radius: 16px;
  background: var(--surface);
  box-shadow: var(--shadow-surface);
}

.camera-panel-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 10px;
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

.camera-stage {
  position: relative;
  width: 100%;
  max-height: calc(100vh - 210px);
  margin: 0 auto;
  aspect-ratio: 4 / 3;
  overflow: hidden;
  border-radius: 12px;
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

.meta-row {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 8px;
  min-width: 0;
  max-width: 100%;
}

.meta-chip {
  padding: 3px 9px;
  border-radius: 999px;
  background: #f1f5f9;
  color: #475569;
  font-size: 11.5px;
  font-family: var(--font-mono);
  flex-shrink: 0;
}

.meta-chip.device {
  flex: 0 1 auto;
  min-width: 0;
  max-width: 100%;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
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
  .camera-panel-actions { width: 100%; }
}
</style>
