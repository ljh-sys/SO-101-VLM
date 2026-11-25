<template>
  <AppHeader status-text="相机" />

  <main class="page camera-page">
    <a-alert
      v-if="error"
      class="notice-alert"
      type="error"
      show-icon
      closable
      :message="error"
      @close="error = ''"
    />

    <a-alert
      v-if="!loadingDevices && !devices.length"
      class="notice-alert"
      type="warning"
      show-icon
      message="未发现相机设备"
      description="请确认摄像头已连接,并在主机上出现 /dev/video* 设备节点。"
    >
      <template #action>
        <a-button size="small" @click="reloadDevices">重新检测</a-button>
      </template>
    </a-alert>

    <a-card :bordered="false" class="camera-card">
      <template #title>
        <span class="card-title">相机预览</span>
        <a-tag :color="statusColor">{{ statusLabel }}</a-tag>
      </template>

      <div class="toolbar">
        <a-space :size="10" wrap>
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
        </a-space>

        <a-space :size="8" wrap>
          <a-button :disabled="mode !== 'server'" :loading="snapping" @click="takeSnapshot">拍照</a-button>
        </a-space>
      </div>

      <div class="video-stage">
        <img
          v-show="mode === 'server'"
          ref="imageEl"
          class="preview-media"
          :src="streamUrl || undefined"
          alt="相机画面"
          @load="onStreamLoad"
          @error="onStreamError"
        >
        <div v-if="mode === 'idle'" class="placeholder">
          <div class="placeholder-icon"><VideoCameraOutlined /></div>
          <p>等待相机画面</p>
          <span>请确认相机已连接,页面会自动打开画面</span>
        </div>
      </div>

      <div class="meta-row">
        <span>分辨率:{{ resolutionText || '--' }}</span>
        <span>来源:{{ sourceLabel }}</span>
        <span>设备:{{ deviceLabel }}</span>
      </div>
    </a-card>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  Alert as AAlert,
  App as AntApp,
  Button as AButton,
  Card as ACard,
  Select as ASelect,
  Space as ASpace,
  Tag as ATag,
} from 'ant-design-vue'
import { VideoCameraOutlined } from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type { CameraDevice, CameraDevicesResponse, SettingsResponse } from '../types'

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
let disposed = false

const deviceOptions = computed(() => devices.value.map((item) => ({
  label: `${item.name} (${item.device})`,
  value: item.device,
})))

const statusLabel = computed(() => (mode.value === 'server' ? '实时画面' : '未开启'))

const statusColor = computed(() => (mode.value === 'server' ? 'green' : 'default'))

const sourceLabel = computed(() => (mode.value === 'server' ? '服务端相机' : '--'))

const deviceLabel = computed(() => {
  const device = devices.value.find((item) => item.device === selectedDevice.value)
  return device ? `${device.name} (${device.device})` : '--'
})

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

async function loadDevices(): Promise<void> {
  loadingDevices.value = true
  try {
    const res = await api<CameraDevicesResponse>('/api/camera/devices')
    devices.value = res.devices || []
    if (!selectedDevice.value || !devices.value.some((item) => item.device === selectedDevice.value)) {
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
    error.value = '未发现可用的相机设备'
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

function onDeviceChange(): void {
  if (!selectedDevice.value) return
  void saveCameraSettings()
  openCamera()
}

function onResolutionChange(): void {
  if (!selectedDevice.value) return
  void saveCameraSettings()
  openCamera()
}

function onRotationChange(): void {
  if (!selectedDevice.value) return
  void saveCameraSettings()
  openCamera()
}

async function loadCameraSettings(): Promise<void> {
  try {
    const data = await api<SettingsResponse>('/api/settings')
    if (data.camera_device) selectedDevice.value = data.camera_device
    if (RESOLUTION_OPTIONS.some((item) => item.value === data.camera_resolution)) {
      resolution.value = data.camera_resolution
    }
    if (ROTATION_OPTIONS.some((item) => item.value === data.camera_rotation)) {
      rotation.value = data.camera_rotation
    }
  } catch (err) {
    console.warn('读取相机配置失败', err)
  }
}

async function saveCameraSettings(): Promise<void> {
  if (!selectedDevice.value) return
  try {
    await api('/api/settings/camera', 'POST', {
      device: selectedDevice.value,
      resolution: resolution.value,
      rotation: rotation.value,
    })
  } catch (err) {
    console.warn('保存相机配置失败', err)
  }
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
      link.download = `camera-${Date.now()}.jpg`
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

async function reloadDevices(): Promise<void> {
  await loadDevices()
  if (devices.value.length) {
    await saveCameraSettings()
    openCamera()
  }
}

function scheduleAutoStart(): void {
  window.setTimeout(() => {
    if (!disposed && devices.value.length) openCamera()
  }, 300)
}

onMounted(async () => {
  await loadCameraSettings()
  await loadDevices()
  if (!devices.value.length) return
  await saveCameraSettings()
  if (document.readyState === 'complete') {
    scheduleAutoStart()
  } else {
    window.addEventListener('load', scheduleAutoStart, { once: true })
  }
})

onBeforeUnmount(() => {
  disposed = true
  clearOpenTimer()
  closePreview()
})
</script>

<style scoped>
.camera-page { max-width: 1080px; }

.notice-alert {
  margin-bottom: 16px;
  border-radius: 10px;
}

.camera-card {
  border: 1px solid var(--border);
  box-shadow: 0 1px 2px rgba(16, 24, 40, 0.04);
}

.camera-card :deep(.ant-card-head-title) {
  display: flex;
  align-items: center;
  gap: 10px;
}

.card-title { font-weight: 600; }

.toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 10px;
  margin-bottom: 14px;
}

.device-select { width: 280px; }

.resolution-select { width: 130px; }

.rotation-select { width: 90px; }

.video-stage {
  position: relative;
  aspect-ratio: 16 / 9;
  overflow: hidden;
  border-radius: 12px;
  background: linear-gradient(135deg, #f8fafc, #eef2f7);
}

.preview-media {
  display: block;
  width: 100%;
  height: 100%;
  background: #000;
  object-fit: contain;
}

.placeholder {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 8px;
  color: var(--text-tertiary);
  text-align: center;
}

.placeholder-icon {
  font-size: 46px;
  line-height: 1;
  color: #b8c2d0;
}

.placeholder-icon :deep(svg) {
  width: 46px;
  height: 46px;
}

.placeholder p {
  margin: 4px 0 0;
  color: var(--text-secondary);
  font-size: 16px;
  font-weight: 600;
}

.placeholder span { font-size: 13px; }

.meta-row {
  display: flex;
  flex-wrap: wrap;
  gap: 28px;
  margin-top: 14px;
  color: var(--text-tertiary);
  font-size: 13px;
}


@media (max-width: 640px) {
  .device-select,
  .resolution-select,
  .rotation-select { width: 100%; }
}
</style>
