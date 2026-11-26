<template>
  <section class="camera-panel" :class="{ compact }">
    <header class="camera-panel-head">
      <div class="camera-panel-title">
        <span>{{ title }}</span>
        <a-tag v-if="!compact" :color="online ? 'green' : 'default'" class="camera-tag">
          {{ deviceLabel || '未配置' }}
        </a-tag>
      </div>
      <div class="camera-panel-actions">
        <template v-if="!compact">
          <a-select
            v-model:value="selectedDevice"
            class="device-select"
            :options="deviceOptions"
            :loading="loadingDevices"
            placeholder="选择相机设备"
            @change="onDeviceChange"
          />
          <a-select
            v-model:value="resolution"
            class="resolution-select"
            :options="RESOLUTION_OPTIONS"
            @change="onResolutionChange"
          />
          <a-select
            v-model:value="rotation"
            class="rotation-select"
            :options="ROTATION_OPTIONS"
            @change="onRotationChange"
          />
          <a-button :disabled="mode !== 'server'" :loading="snapping" @click="takeSnapshot">拍照</a-button>
        </template>
        <a-button size="small" type="text" @click="reload">刷新</a-button>
      </div>
    </header>

    <div class="camera-stage">
      <img
        v-show="mode === 'server'"
        ref="imageEl"
        class="preview-media"
        :src="streamUrl || undefined"
        :alt="title"
        @load="onStreamLoad"
        @error="onStreamError"
      >
      <div v-if="mode === 'idle'" class="placeholder">
        <VideoCameraOutlined class="placeholder-icon" />
        <p>{{ selectedDevice ? '等待相机画面' : '未配置相机' }}</p>
        <span>{{ selectedDevice ? '页面会自动打开画面' : '请选择设备后自动开启' }}</span>
      </div>
    </div>

    <div v-if="error" class="camera-error">{{ error }}</div>

    <div v-if="!compact" class="meta-row">
      <span>分辨率:{{ resolutionText || '--' }}</span>
      <span>来源:{{ sourceLabel }}</span>
      <span>设备:{{ deviceLabel || '--' }}</span>
    </div>
  </section>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Select as ASelect,
  Tag as ATag,
} from 'ant-design-vue'
import { VideoCameraOutlined } from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import type { CameraDevice, CameraDevicesResponse, SettingsResponse } from '../types'

const props = withDefaults(defineProps<{ index: 1 | 2; title: string; compact?: boolean }>(), {
  compact: false,
})

type PreviewMode = 'idle' | 'server'

const FPS = 30
const RESOLUTION_OPTIONS = [
  { label: '640 × 480', value: '640x480' },
  { label: '1280 × 720', value: '1280x720' },
]
const ROTATION_OPTIONS = [
  { label: '0°', value: 0 },
  { label: '90°', value: 90 },
  { label: '180°', value: 180 },
  { label: '270°', value: 270 },
]

const { message } = AntApp.useApp()

const imageEl = ref<HTMLImageElement | null>(null)
const devices = ref<CameraDevice[]>([])
const selectedDevice = ref<string | undefined>(undefined)
const resolution = ref('640x480')
const rotation = ref(0)
const mode = ref<PreviewMode>('idle')
const streamUrl = ref('')
const loadingDevices = ref(false)
const opening = ref(false)
const snapping = ref(false)
const error = ref('')
const resolutionText = ref('')

let openTimer: ReturnType<typeof setTimeout> | null = null

const online = computed(() => mode.value === 'server')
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

function clearOpenTimer(): void {
  if (openTimer) {
    clearTimeout(openTimer)
    openTimer = null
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
  const { width, height } = currentSize()
  closePreview()
  opening.value = true
  error.value = ''
  mode.value = 'server'
  resolutionText.value = ''
  streamUrl.value = (
    `/api/camera/stream?device=${encodeURIComponent(selectedDevice.value)}`
    + `&width=${width}&height=${height}&fps=${FPS}&rotate=${rotation.value}&t=${Date.now()}`
  )
  clearOpenTimer()
  openTimer = setTimeout(() => {
    if (mode.value === 'server' && opening.value) {
      error.value = '相机画面加载超时,请确认设备未被其他程序占用'
      closePreview()
    }
  }, 8000)
}

function onStreamLoad(): void {
  if (mode.value !== 'server') return
  clearOpenTimer()
  opening.value = false
  error.value = ''
  const image = imageEl.value
  if (image?.naturalWidth) {
    resolutionText.value = `${image.naturalWidth} × ${image.naturalHeight}`
  }
}

function onStreamError(): void {
  if (mode.value !== 'server') return
  // 切换设备/分辨率时旧流的 aborted 事件不代表新流失败,由加载超时兜底
  if (opening.value) return
  clearOpenTimer()
  error.value = '相机画面中断,设备可能被占用或已断开'
  closePreview()
}

function closePreview(): void {
  clearOpenTimer()
  opening.value = false
  mode.value = 'idle'
  streamUrl.value = ''
  resolutionText.value = ''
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
  const image = imageEl.value
  if (!image || mode.value !== 'server') return
  snapping.value = true
  try {
    const width = image.naturalWidth || currentSize().width
    const height = image.naturalHeight || currentSize().height
    const canvas = document.createElement('canvas')
    canvas.width = width
    canvas.height = height
    const context = canvas.getContext('2d')
    if (!context) throw new Error('无法创建画布')
    context.drawImage(image, 0, 0, width, height)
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
    }, 'image/jpeg', 0.92)
  } catch (err) {
    message.error(`截图失败: ${errorMessage(err)}`)
  } finally {
    snapping.value = false
  }
}

async function reload(): Promise<void> {
  await loadDevices()
  if (selectedDevice.value) {
    await saveSettings()
    openCamera()
  }
}

onMounted(async () => {
  await loadSettings()
  await loadDevices()
  if (selectedDevice.value) {
    await saveSettings()
    openCamera()
  }
})

onBeforeUnmount(() => {
  clearOpenTimer()
  closePreview()
})
</script>

<style scoped>
.camera-panel {
  display: flex;
  flex-direction: column;
  gap: 10px;
  padding: 12px;
  border: 1px solid var(--border);
  border-radius: 10px;
  background: var(--surface);
}

.camera-panel-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 8px;
}

.camera-panel-title {
  display: flex;
  align-items: center;
  gap: 8px;
  font-weight: 600;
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
.resolution-select { width: 120px; }
.rotation-select { width: 86px; }

.camera-stage {
  position: relative;
  aspect-ratio: 16 / 9;
  overflow: hidden;
  border-radius: 8px;
  background: #111;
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
  gap: 20px;
  color: var(--text-tertiary);
  font-size: 12px;
}

.camera-panel.compact {
  padding: 8px;
  background: var(--surface-muted);
}

.camera-panel.compact .camera-stage {
  aspect-ratio: 4 / 3;
}

@media (max-width: 640px) {
  .device-select,
  .resolution-select,
  .rotation-select { width: 100%; }
  .camera-panel-actions { width: 100%; }
}
</style>
