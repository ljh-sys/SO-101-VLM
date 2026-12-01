<template>
  <div class="lock-bar">
    <div class="lock-bar-main">
      <div class="lock-bar-info">
        <div class="lock-title-row">
          <span class="lock-title">曝光与白平衡锁定</span>
          <span class="lock-badge" :class="lockConfig.enabled ? 'is-locked' : 'is-auto'">
            <span class="lock-dot" />
            {{ lockConfig.enabled ? '已锁定' : '自动' }}
          </span>
          <span v-if="lockConfig.enabled && activeSummary" class="lock-summary">{{ activeSummary }}</span>
        </div>
        <p class="lock-desc">
          <template v-if="!device">请先选择并连接腕部相机</template>
          <template v-else-if="loaded && !hasAnyControl">当前相机未暴露 V4L2 曝光/白平衡控制项</template>
          <template v-else>锁定当前画面亮度与色温，避免数采及策略推理过程中画面忽明忽暗</template>
        </p>
      </div>

      <div class="lock-bar-actions">
        <button
          v-if="lockConfig.enabled && tunableItems.length"
          type="button"
          class="lock-ghost-btn"
          :class="{ active: expanded }"
          @click="expanded = !expanded"
        >
          <SlidersOutlined />
          <span>{{ expanded ? '收起微调' : '微调参数' }}</span>
        </button>
        <a-switch
          :checked="lockConfig.enabled"
          :loading="saving"
          :disabled="!device || (loaded && !hasAnyControl && !lockConfig.enabled)"
          @change="onToggleLock"
        />
      </div>
    </div>

    <div v-if="lockConfig.enabled && expanded && tunableItems.length" class="lock-tune-panel">
      <div class="lock-tune-grid">
        <div v-for="item in tunableItems" :key="item.key" class="tune-item">
          <div class="tune-head">
            <span class="tune-label">{{ item.label }}</span>
            <span class="tune-val">{{ item.value }}{{ item.unit }}</span>
          </div>
          <a-slider
            :value="item.value"
            :min="item.min"
            :max="item.max"
            :step="item.step"
            :tooltip-open="false"
            @change="(v: number | [number, number]) => onSliderChange(item.key, Array.isArray(v) ? v[0] : v)"
            @after-change="(v: number | [number, number]) => onSliderCommit(item.key, Array.isArray(v) ? v[0] : v)"
          />
        </div>
      </div>
      <div class="tune-footer">
        <button type="button" class="lock-text-btn" :disabled="saving" @click="resetToHardwareDefaults">
          恢复相机默认值
        </button>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, reactive, ref, watch } from 'vue'
import {
  App as AntApp,
  Slider as ASlider,
  Switch as ASwitch,
} from 'ant-design-vue'
import { SlidersOutlined } from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'

interface V4l2ControlInfo {
  label: string
  value: number
  min: number
  max: number
  step: number
  default: number
}

interface LockConfig {
  enabled: boolean
  lock_awb: boolean
  white_balance_temperature: number | null
  lock_ae: boolean
  exposure_absolute: number | null
  lock_af: boolean
  focus_absolute: number | null
}

interface CameraControlsResponse {
  ok: boolean
  device: string | null
  lock_config: LockConfig
  controls: Record<string, V4l2ControlInfo>
  apply_result?: {
    enabled: boolean
    applied: Record<string, number>
    skipped: string[]
  }
}

type TunableKey = 'exposure_absolute' | 'white_balance_temperature' | 'focus_absolute'

const props = defineProps<{
  device?: string
}>()

const { message } = AntApp.useApp()

const loaded = ref(false)
const saving = ref(false)
const expanded = ref(false)
const controls = ref<Record<string, V4l2ControlInfo>>({})
const lockConfig = reactive<LockConfig>({
  enabled: false,
  lock_awb: true,
  white_balance_temperature: null,
  lock_ae: true,
  exposure_absolute: null,
  lock_af: true,
  focus_absolute: null,
})

let debounceTimer: ReturnType<typeof setTimeout> | null = null

const hasAnyControl = computed(() => Object.keys(controls.value).length > 0)

const tunableItems = computed(() => {
  const specs: Array<{ key: TunableKey; label: string; unit: string }> = [
    { key: 'exposure_absolute', label: '曝光值', unit: '' },
    { key: 'white_balance_temperature', label: '白平衡色温', unit: 'K' },
    { key: 'focus_absolute', label: '手动焦距', unit: '' },
  ]
  return specs
    .filter((s) => Boolean(controls.value[s.key]))
    .map((s) => {
      const info = controls.value[s.key]
      const current = lockConfig[s.key]
      return {
        key: s.key,
        label: s.label,
        unit: s.unit,
        value: typeof current === 'number' ? current : info.value,
        min: info.min,
        max: info.max,
        step: Math.max(1, info.step || 1),
        defaultVal: info.default,
      }
    })
})

const activeSummary = computed(() => {
  const parts: string[] = []
  if (controls.value.exposure_absolute) {
    const v = lockConfig.exposure_absolute ?? controls.value.exposure_absolute.value
    parts.push(`曝光 ${v}`)
  }
  if (controls.value.white_balance_temperature) {
    const v = lockConfig.white_balance_temperature ?? controls.value.white_balance_temperature.value
    parts.push(`色温 ${v}K`)
  }
  if (controls.value.focus_absolute) {
    const v = lockConfig.focus_absolute ?? controls.value.focus_absolute.value
    parts.push(`焦距 ${v}`)
  }
  return parts.join(' · ')
})

function syncFromResponse(res: CameraControlsResponse): void {
  controls.value = res.controls || {}
  if (res.lock_config) {
    lockConfig.enabled = Boolean(res.lock_config.enabled)
    lockConfig.lock_awb = Boolean(res.lock_config.lock_awb)
    lockConfig.white_balance_temperature = res.lock_config.white_balance_temperature ?? null
    lockConfig.lock_ae = Boolean(res.lock_config.lock_ae)
    lockConfig.exposure_absolute = res.lock_config.exposure_absolute ?? null
    lockConfig.lock_af = Boolean(res.lock_config.lock_af)
    lockConfig.focus_absolute = res.lock_config.focus_absolute ?? null
  }
  loaded.value = true
}

async function fetchControls(): Promise<void> {
  if (!props.device) {
    controls.value = {}
    loaded.value = false
    return
  }
  try {
    const res = await api<CameraControlsResponse>(
      `/api/camera/controls?device=${encodeURIComponent(props.device)}`,
    )
    syncFromResponse(res)
  } catch {
    loaded.value = true
  }
}

async function postControls(payload: Partial<LockConfig> & { capture_current?: boolean }, toastText?: string): Promise<void> {
  if (!props.device) return
  saving.value = true
  try {
    const res = await api<CameraControlsResponse>('/api/camera/controls', 'POST', {
      device: props.device,
      enabled: payload.enabled ?? lockConfig.enabled,
      lock_awb: payload.lock_awb ?? lockConfig.lock_awb,
      white_balance_temperature: payload.white_balance_temperature !== undefined
        ? payload.white_balance_temperature
        : lockConfig.white_balance_temperature,
      lock_ae: payload.lock_ae ?? lockConfig.lock_ae,
      exposure_absolute: payload.exposure_absolute !== undefined
        ? payload.exposure_absolute
        : lockConfig.exposure_absolute,
      lock_af: payload.lock_af ?? lockConfig.lock_af,
      focus_absolute: payload.focus_absolute !== undefined
        ? payload.focus_absolute
        : lockConfig.focus_absolute,
      capture_current: Boolean(payload.capture_current),
    })
    syncFromResponse(res)
    if (toastText) message.success(toastText)
  } catch (err) {
    message.error(`设置相机曝光锁定失败: ${errorMessage(err)}`)
  } finally {
    saving.value = false
  }
}

async function onToggleLock(checked: boolean | string | number): Promise<void> {
  const next = Boolean(checked)
  if (!next) expanded.value = false
  await postControls(
    {
      enabled: next,
      capture_current: next,
    },
    next ? '已锁定当前曝光与白平衡' : '已恢复相机自动曝光与白平衡',
  )
}

function onSliderChange(key: TunableKey, val: number): void {
  lockConfig[key] = val
  if (debounceTimer) clearTimeout(debounceTimer)
  debounceTimer = setTimeout(() => {
    debounceTimer = null
    void postControls({ enabled: true })
  }, 140)
}

function onSliderCommit(key: TunableKey, val: number): void {
  if (debounceTimer) {
    clearTimeout(debounceTimer)
    debounceTimer = null
  }
  lockConfig[key] = val
  void postControls({ enabled: true })
}

async function resetToHardwareDefaults(): Promise<void> {
  const patch: Partial<LockConfig> = { enabled: true }
  if (controls.value.exposure_absolute) {
    patch.exposure_absolute = controls.value.exposure_absolute.default
  }
  if (controls.value.white_balance_temperature) {
    patch.white_balance_temperature = controls.value.white_balance_temperature.default
  }
  if (controls.value.focus_absolute) {
    patch.focus_absolute = controls.value.focus_absolute.default
  }
  await postControls(patch, '已恢复并锁定相机默认参数')
}

watch(
  () => props.device,
  () => {
    void fetchControls()
  },
  { immediate: true },
)

onBeforeUnmount(() => {
  if (debounceTimer) clearTimeout(debounceTimer)
})
</script>

<style scoped>
.lock-bar {
  width: 100%;
  border-radius: 12px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.065);
  padding: 13px 16px;
}

.lock-bar-main {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  flex-wrap: wrap;
}

.lock-bar-info {
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.lock-title-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.lock-title {
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.lock-badge {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 11px;
  font-weight: 500;
  padding: 1px 8px;
  border-radius: 999px;
}

.lock-badge.is-locked {
  background: #ecfdf5;
  color: #047857;
}

.lock-badge.is-auto {
  background: rgba(15, 23, 42, 0.055);
  color: #64748b;
}

.lock-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}

.lock-summary {
  font-size: 11.5px;
  font-family: var(--font-mono);
  color: #64748b;
}

.lock-desc {
  margin: 0;
  font-size: 12px;
  color: #64748b;
}

.lock-bar-actions {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-shrink: 0;
}

.lock-ghost-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 28px;
  padding: 0 11px;
  border-radius: 7px;
  border: 1px solid rgba(15, 23, 42, 0.1);
  background: #ffffff;
  color: #334155;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  transition: background-color 0.15s ease, border-color 0.15s ease, color 0.15s ease;
}

.lock-ghost-btn:hover,
.lock-ghost-btn.active {
  background: #0f172a;
  border-color: #0f172a;
  color: #ffffff;
}

.lock-tune-panel {
  margin-top: 12px;
  padding-top: 12px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.lock-tune-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(200px, 1fr));
  gap: 12px 20px;
}

.tune-item {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.tune-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 12px;
}

.tune-label {
  color: #475569;
  font-weight: 500;
}

.tune-val {
  font-family: var(--font-mono);
  font-size: 12px;
  color: #0f172a;
}

.tune-footer {
  display: flex;
  justify-content: flex-end;
}

.lock-text-btn {
  border: none;
  background: transparent;
  padding: 2px 6px;
  border-radius: 6px;
  font-size: 12px;
  color: #64748b;
  cursor: pointer;
  transition: background-color 0.15s ease, color 0.15s ease;
}

.lock-text-btn:hover:not(:disabled) {
  background: rgba(15, 23, 42, 0.05);
  color: #0f172a;
}

.lock-text-btn:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}
</style>
