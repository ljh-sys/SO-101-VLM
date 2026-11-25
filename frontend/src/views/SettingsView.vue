<template>
  <AppHeader :connected="connected" :status-text="statusText" />

  <main class="page settings-page">
    <div class="settings-layout">
      <aside class="settings-sidebar">
        <a-menu
          mode="inline"
          :selected-keys="[activeSection]"
          :items="SECTION_ITEMS"
          @click="onMenuClick"
        />
      </aside>

      <section class="settings-content">
        <template v-if="activeSection === 'serial'">
          <a-card :bordered="false" class="settings-card">
            <template #title>
              <span class="card-title">机械臂串口</span>
              <a-tag :color="connected ? 'green' : 'default'">
                {{ connected ? `已连接 ${servoIds.length} 个舵机` : '未连接' }}
              </a-tag>
            </template>

            <a-form layout="vertical">
              <div class="serial-grid">
                <a-form-item label="串口设备">
                  <a-select
                    v-model:value="serialPort"
                    :options="portOptions"
                    :loading="loadingPorts"
                    placeholder="选择串口"
                    @dropdown-visible-change="refreshPorts"
                  />
                </a-form-item>
                <a-form-item label="波特率">
                  <a-select v-model:value="serialBaud" :options="BAUD_OPTIONS" />
                </a-form-item>
              </div>

              <div class="actions">
                <a-button type="primary" :loading="connecting" @click="connectSerial">保存并连接</a-button>
                <a-button :disabled="!connected" @click="disconnectSerial">断开</a-button>
              </div>
            </a-form>
          </a-card>
        </template>

        <template v-else-if="activeSection === 'heights'">
          <a-card :bordered="false" class="settings-card">
            <template #title>
              <span class="card-title">高度标定</span>
              <a-tag color="blue">
                当前 Z: {{ currentZ !== null ? `${currentZ.toFixed(1)} mm` : '--' }}
              </a-tag>
            </template>
            <template #extra>
              <a-space size="small">
                <a-button
                  type="primary"
                  size="small"
                  :loading="startingRemote"
                  :disabled="jogging"
                  @click="startHeightRemote"
                >
                  {{ heightRemoteActive ? '重新归位' : '开始示教（先归位）' }}
                </a-button>
                <a-button v-if="heightRemoteActive" size="small" @click="stopHeightRemote">
                  结束示教
                </a-button>
              </a-space>
            </template>

            <div v-if="heightRemoteActive" class="remote-workbench">
              <div class="remote-pad">
                <div class="step-selector">
                  <span class="remote-coords">
                    {{
                      remoteCoords
                        ? `X=${remoteCoords.x.toFixed(1)} Y=${remoteCoords.y.toFixed(1)} mm`
                        : '遥控微调'
                    }}
                  </span>
                  <a-radio-group v-model:value="remoteStepMm" button-style="solid" size="small">
                    <a-radio-button :value="5">5 mm</a-radio-button>
                    <a-radio-button :value="10">10 mm</a-radio-button>
                    <a-radio-button :value="20">20 mm</a-radio-button>
                  </a-radio-group>
                </div>

                <div class="jog-stack">
                  <a-button
                    size="large"
                    block
                    class="jog-btn"
                    :loading="jogDirection === 'up'"
                    :disabled="jogDirection === 'down' || startingRemote"
                    @click="manualHeightJog('向上')"
                  >
                    ▲ 上升 {{ remoteStepMm }} mm
                  </a-button>

                  <div class="jog-readout">
                    <span>当前高度 Z</span>
                    <strong>{{ currentZ !== null ? `${currentZ.toFixed(1)} mm` : '--' }}</strong>
                  </div>

                  <a-button
                    size="large"
                    type="primary"
                    ghost
                    block
                    class="jog-btn"
                    :loading="jogDirection === 'down'"
                    :disabled="jogDirection === 'up' || startingRemote"
                    @click="manualHeightJog('向下')"
                  >
                    ▼ 下探 {{ remoteStepMm }} mm
                  </a-button>
                </div>

                <div class="remote-save-row">
                  <a-button
                    type="primary"
                    block
                    :loading="savingTarget === 'cruise'"
                    :disabled="jogging || startingRemote"
                    @click="() => applyCurrentZAsHeight('cruise')"
                  >
                    保存为巡航高度
                  </a-button>
                </div>
              </div>

              <div class="remote-camera">
                <div class="remote-camera-head">
                  <span>实时相机</span>
                  <a-button size="small" type="link" @click="refreshRemoteCamera">刷新</a-button>
                </div>
                <div class="remote-camera-frame">
                  <img
                    v-if="remoteStreamUrl && !remoteCamError"
                    :src="remoteStreamUrl"
                    alt="标定实时相机"
                    @load="remoteCamError = false"
                    @error="remoteCamError = true"
                  >
                  <div v-else class="remote-camera-empty">
                    <span>{{ remoteCamError ? '相机未连接' : '等待画面...' }}</span>
                    <a-button size="small" @click="refreshRemoteCamera">重试</a-button>
                  </div>
                </div>
              </div>
            </div>

            <a-form layout="vertical">
              <div class="form-grid">
                <a-form-item label="巡航安全高度 Z (mm)">
                  <a-input-number
                    v-model:value="cruiseHeightZ"
                    :min="-160"
                    :max="300"
                    :step="0.5"
                    :precision="1"
                    style="width: 100%"
                    @pressEnter="saveHeights"
                  />
                </a-form-item>

                <a-form-item label="桌面抓取深度 Z (mm)">
                  <a-input-number
                    v-model:value="graspHeightZ"
                    :min="-160"
                    :max="200"
                    :step="0.5"
                    :precision="1"
                    style="width: 100%"
                    @pressEnter="saveHeights"
                  />
                </a-form-item>
              </div>

              <div class="actions">
                <a-button
                  type="primary"
                  :loading="savingTarget === 'form'"
                  :disabled="jogging"
                  @click="saveHeights"
                >
                  保存高度
                </a-button>
                <a-button
                  :loading="descendingCruise"
                  :disabled="jogging || startingRemote"
                  @click="testDescendCruise"
                >
                  移至巡航高度
                </a-button>
              </div>
            </a-form>
          </a-card>
        </template>

        <template v-else>
          <a-card :bordered="false" class="settings-card">
            <template #title>
              <span class="card-title">大模型接入</span>
            </template>

            <a-form layout="vertical" :model="llmConfig">
              <div class="form-grid">
                <a-form-item label="模型厂商">
                  <a-select
                    v-model:value="llmConfig.provider"
                    :options="providerOptions"
                    @change="onProviderChange"
                  />
                </a-form-item>

                <a-form-item label="模型名称">
                  <a-auto-complete
                    v-model:value="llmConfig.model"
                    :options="modelOptions"
                    placeholder="选择或输入模型名"
                  />
                </a-form-item>

                <a-form-item label="Base URL">
                  <a-input v-model:value="llmConfig.baseUrl" :placeholder="BASE_URL_HINT" />
                </a-form-item>

                <a-form-item label="API Key">
                  <a-input-password
                    v-model:value="llmConfig.apiKey"
                    :placeholder="apiKeySet ? '已保存，留空不修改' : 'sk-...'"
                    autocomplete="off"
                  />
                </a-form-item>
              </div>
            </a-form>

            <div class="actions">
              <a-button type="primary" @click="saveConfig">保存配置</a-button>
              <a-button @click="resetConfig">恢复默认</a-button>
            </div>
          </a-card>
        </template>
      </section>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import type { MenuProps } from 'ant-design-vue'
import {
  App as AntApp,
  AutoComplete as AAutoComplete,
  Button as AButton,
  Card as ACard,
  Form as AForm,
  FormItem as AFormItem,
  Input as AInput,
  InputNumber as AInputNumber,
  InputPassword as AInputPassword,
  Menu as AMenu,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Select as ASelect,
  Space as ASpace,
  Tag as ATag,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type {
  ConnectResponse,
  HeightsConfigResponse,
  LlmConfigResponse,
  ManualCommandResponse,
  PortsResponse,
  SerialSettingsResponse,
  SettingsResponse,
  StatusResponse,
} from '../types'

interface ProviderPreset {
  key: string
  label: string
  baseUrl: string
  models: string[]
}

interface LlmConfig {
  provider: string
  model: string
  baseUrl: string
  apiKey: string
}

const BASE_URL_HINT = 'https://api.example.com/v1'
const BAUD_OPTIONS = [
  { label: '1000000', value: 1_000_000 },
  { label: '500000', value: 500_000 },
  { label: '250000', value: 250_000 },
  { label: '115200', value: 115_200 },
  { label: '57600', value: 57_600 },
]

const PROVIDERS: ProviderPreset[] = [
  { key: 'openai', label: 'OpenAI', baseUrl: 'https://api.openai.com/v1', models: ['gpt-4o', 'gpt-4o-mini'] },
  {
    key: 'anthropic',
    label: 'Anthropic Claude',
    baseUrl: 'https://api.anthropic.com',
    models: ['claude-opus-5-5', 'claude-sonnet-5-5', 'claude-haiku-5-5', 'claude-fable-5-2'],
  },
  {
    key: 'gemini',
    label: 'Google Gemini',
    baseUrl: 'https://generativelanguage.googleapis.com',
    models: ['gemini-2.5-pro', 'gemini-2.5-flash'],
  },
  {
    key: 'qwen',
    label: '阿里通义千问',
    baseUrl: 'https://dashscope.aliyuncs.com/compatible-mode/v1',
    models: ['qwen-max', 'qwen-plus'],
  },
  { key: 'deepseek', label: 'DeepSeek', baseUrl: 'https://api.deepseek.com', models: ['deepseek-chat', 'deepseek-reasoner'] },
  { key: 'moonshot', label: 'Moonshot Kimi', baseUrl: 'https://api.moonshot.cn/v1', models: ['moonshot-v1-8k'] },
  { key: 'zhipu', label: '智谱 GLM', baseUrl: 'https://open.bigmodel.cn/api/paas/v4', models: ['glm-4-plus'] },
  { key: 'ollama', label: 'Ollama 本地', baseUrl: 'http://127.0.0.1:11434/v1', models: ['llama3.1', 'qwen2.5'] },
  { key: 'custom', label: '自定义', baseUrl: '', models: [] },
]

const DEFAULT_CONFIG: LlmConfig = {
  provider: 'anthropic',
  model: 'claude-sonnet-5-5',
  baseUrl: 'https://api.anthropic.com',
  apiKey: '',
}

const { message, modal } = AntApp.useApp()
const route = useRoute()
const router = useRouter()

const SECTION_ITEMS: MenuProps['items'] = [
  { key: 'serial', label: '机械臂串口' },
  { key: 'heights', label: '高度标定' },
  { key: 'llm', label: '大模型接入' },
]

const activeSection = ref(
  route.query.tab === 'llm' ? 'llm' : route.query.tab === 'heights' ? 'heights' : 'serial'
)

const onMenuClick: MenuProps['onClick'] = ({ key }) => {
  activeSection.value = String(key)
  void router.replace({ query: { ...route.query, tab: String(key) } })
}

// 高度标定与上下遥控
const cruiseHeightZ = ref<number>(65.0)
const graspHeightZ = ref<number>(12.0)
const stepSizeMm = ref<number>(20.0)
const currentZ = ref<number | null>(null)
const savingTarget = ref<'cruise' | 'grasp' | 'form' | null>(null)
const descendingCruise = ref(false)

const heightRemoteActive = ref(false)
const startingRemote = ref(false)
const jogDirection = ref<'up' | 'down' | null>(null)
const jogging = computed(() => jogDirection.value !== null)
const remoteStepMm = ref<number>(10)
const remoteCoords = ref<{ x: number; y: number; z: number } | null>(null)
const camDevice = ref('/dev/video0')
const camRotation = ref(0)
const remoteStreamUrl = ref('')
const remoteCamError = ref(false)

function refreshRemoteCamera(): void {
  remoteCamError.value = false
  const dev = encodeURIComponent(camDevice.value || '/dev/video0')
  remoteStreamUrl.value = `/api/camera/stream?device=${dev}&rotate=${camRotation.value}&t=${Date.now()}`
}

async function startHeightRemote(): Promise<void> {
  if (startingRemote.value || jogging.value) return
  startingRemote.value = true
  try {
    const res = await api<{
      ok: boolean
      blocked?: boolean
      message?: string
      pose?: { x_mm: number; y_mm: number; z_mm: number }
    }>('/api/agent/reset', 'POST')
    if (res.pose) {
      currentZ.value = res.pose.z_mm
      remoteCoords.value = { x: res.pose.x_mm, y: res.pose.y_mm, z: res.pose.z_mm }
    }
    heightRemoteActive.value = true
    refreshRemoteCamera()
    if (res.blocked) {
      message.warning(res.message || '归位存在偏差，已进入遥控')
    } else {
      message.success('已回到归位状态')
    }
  } catch (err) {
    message.error(`启动示教失败: ${errorMessage(err)}`)
  } finally {
    startingRemote.value = false
  }
}

function stopHeightRemote(): void {
  heightRemoteActive.value = false
  remoteStreamUrl.value = ''
  remoteCamError.value = false
}

async function manualHeightJog(direction: '向上' | '向下'): Promise<void> {
  if (jogging.value || startingRemote.value) return
  jogDirection.value = direction === '向上' ? 'up' : 'down'
  try {
    const res = await api<ManualCommandResponse>('/api/agent/manual_command', 'POST', {
      action: direction,
      value_mm: remoteStepMm.value,
    })
    if (res.after) {
      currentZ.value = res.after.z
      remoteCoords.value = { x: res.after.x, y: res.after.y, z: res.after.z }
    }
    if (res.blocked) {
      message.warning(res.description || '遇到限位或阻挡')
    }
  } catch (err) {
    message.error(`高度控制失败: ${errorMessage(err)}`)
  } finally {
    jogDirection.value = null
  }
}

async function applyCurrentZAsHeight(target: 'cruise' | 'grasp'): Promise<void> {
  if (currentZ.value === null) await loadHeights(false)
  if (currentZ.value === null) {
    message.warning('未读取到当前高度 Z')
    return
  }
  const rounded = Number(currentZ.value.toFixed(1))
  if (target === 'cruise') {
    cruiseHeightZ.value = rounded
  } else {
    graspHeightZ.value = rounded
  }
  const saved = await saveHeights(false, target)
  if (saved) {
    message.success(
      target === 'cruise'
        ? `已保存巡航高度 ${rounded.toFixed(1)} mm`
        : `已保存抓取深度 ${rounded.toFixed(1)} mm`
    )
  }
}

async function loadHeights(forceFormUpdate = false): Promise<void> {
  try {
    const res = await api<HeightsConfigResponse>('/api/settings/heights')
    if (res.ok) {
      if (forceFormUpdate) {
        cruiseHeightZ.value = res.cruise_height_z
        graspHeightZ.value = res.grasp_height_z ?? graspHeightZ.value
        stepSizeMm.value = res.step_size_mm
      }
      if (res.current_z !== undefined) {
        currentZ.value = res.current_z
      }
    }
  } catch (err) {
    console.warn('读取高度配置失败', err)
  }
}

async function saveHeights(
  showToast: unknown = true,
  source: 'cruise' | 'grasp' | 'form' = 'form'
): Promise<boolean> {
  if (cruiseHeightZ.value === null || cruiseHeightZ.value === undefined) {
    message.warning('请输入有效的巡航高度')
    return false
  }
  if (graspHeightZ.value === null || graspHeightZ.value === undefined) {
    message.warning('请输入有效的抓取深度')
    return false
  }
  const notify = typeof showToast === 'boolean' ? showToast : true
  savingTarget.value = source
  try {
    const res = await api<HeightsConfigResponse>('/api/settings/heights', 'POST', {
      cruise_height_z: Number(cruiseHeightZ.value),
      grasp_height_z: Number(graspHeightZ.value),
      step_size_mm: Number(stepSizeMm.value),
    })
    if (res.ok && notify) {
      message.success('高度配置已保存')
    }
    return Boolean(res.ok)
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
    return false
  } finally {
    savingTarget.value = null
  }
}

async function testDescendCruise(): Promise<void> {
  descendingCruise.value = true
  try {
    const res = await api<{ ok: boolean; new_xyz: { x: number; y: number; z: number } }>(
      '/api/agent/cruise_descend',
      'POST',
      { cruise_z: cruiseHeightZ.value }
    )
    if (res.ok) {
      currentZ.value = res.new_xyz.z
      remoteCoords.value = { x: res.new_xyz.x, y: res.new_xyz.y, z: res.new_xyz.z }
      message.success(`已移至巡航高度 Z=${res.new_xyz.z.toFixed(1)} mm`)
    }
  } catch (err) {
    message.error(`移动失败: ${errorMessage(err)}`)
  } finally {
    descendingCruise.value = false
  }
}

// 串口配置
const serialPort = ref<string | undefined>(undefined)
const serialBaud = ref(1_000_000)
const ports = ref<string[]>([])
const loadingPorts = ref(false)
const connecting = ref(false)
const connected = ref(false)
const activePort = ref<string | null>(null)
const activeBaud = ref<number | null>(null)
const servoIds = ref<number[]>([])

let statusTimer: ReturnType<typeof setInterval> | null = null

const portOptions = computed(() => {
  const options = ports.value.map((port) => ({ label: port, value: port }))
  if (serialPort.value && !ports.value.includes(serialPort.value)) {
    options.unshift({ label: `${serialPort.value} (未检测到)`, value: serialPort.value })
  }
  return options
})

const statusText = computed(() => {
  if (connected.value) return `已连接 ${activePort.value ?? '--'}`
  return serialPort.value ? `未连接 · ${serialPort.value}` : '未连接'
})

async function refreshPorts(): Promise<void> {
  loadingPorts.value = true
  try {
    const res = await api<PortsResponse>('/api/ports')
    ports.value = res.ports || []
    if (!serialPort.value && ports.value.length) serialPort.value = ports.value[0]
  } catch (err) {
    message.error(`获取串口列表失败: ${errorMessage(err)}`)
  } finally {
    loadingPorts.value = false
  }
}

async function loadSerialSettings(): Promise<void> {
  try {
    const data = await api<SettingsResponse>('/api/settings')
    if (data.serial_port) serialPort.value = data.serial_port
    if (typeof data.serial_baud === 'number' && data.serial_baud > 0) serialBaud.value = data.serial_baud
    if (data.camera_device) camDevice.value = data.camera_device
    if (typeof data.camera_rotation === 'number') camRotation.value = data.camera_rotation
  } catch (err) {
    console.warn('读取串口配置失败', err)
  }
}

async function refreshStatus(): Promise<void> {
  try {
    const status = await api<StatusResponse>('/api/status')
    connected.value = status.connected
    activePort.value = status.port
    activeBaud.value = status.baud
    servoIds.value = status.ids || []
  } catch (err) {
    console.warn('读取串口状态失败', err)
  }
}

async function connectSerial(): Promise<void> {
  if (!serialPort.value) {
    message.warning('请选择串口')
    return
  }
  connecting.value = true
  try {
    await api<SerialSettingsResponse>('/api/settings/serial', 'POST', {
      port: serialPort.value,
      baud: serialBaud.value,
    })
    const res = await api<ConnectResponse>('/api/connect', 'POST', {
      port: serialPort.value,
      baud: serialBaud.value,
    })
    await refreshStatus()
    await refreshPorts()
    message.success(`已连接 ${serialPort.value} (${res.ids.length} 个舵机)`)
  } catch (err) {
    message.error(`连接失败: ${errorMessage(err)}`)
  } finally {
    connecting.value = false
  }
}

async function disconnectSerial(): Promise<void> {
  try {
    await api('/api/disconnect', 'POST', {})
    await refreshStatus()
    message.info('串口已断开')
  } catch (err) {
    message.error(`断开失败: ${errorMessage(err)}`)
  }
}

// 大模型配置
const llmConfig = reactive<LlmConfig>({ ...DEFAULT_CONFIG })
const apiKeySet = ref(false)
const providerOptions = PROVIDERS.map((item) => ({ label: item.label, value: item.key }))
const provider = computed(() => PROVIDERS.find((item) => item.key === llmConfig.provider) || PROVIDERS[PROVIDERS.length - 1])
const modelOptions = computed(() => provider.value.models.map((model) => ({ value: model })))

function applyLlmConfig(data: LlmConfigResponse): void {
  Object.assign(llmConfig, {
    provider: data.provider,
    model: data.model,
    baseUrl: data.base_url,
    apiKey: '',
  })
  apiKeySet.value = data.api_key_set
}

async function loadLlmConfig(): Promise<void> {
  try {
    const data = await api<LlmConfigResponse>('/api/llm/config')
    applyLlmConfig(data)
  } catch (err) {
    console.warn('读取大模型配置失败', err)
  }
}

function onProviderChange(value: unknown): void {
  const key = typeof value === 'string' ? value : String(value ?? '')
  const preset = PROVIDERS.find((item) => item.key === key)
  if (!preset) return
  llmConfig.baseUrl = preset.baseUrl
  llmConfig.model = preset.models[0] || ''
}

async function saveConfig(): Promise<void> {
  try {
    const data = await api<LlmConfigResponse>('/api/llm/config', 'POST', {
      provider: llmConfig.provider,
      model: llmConfig.model,
      base_url: llmConfig.baseUrl,
      api_key: llmConfig.apiKey,
      temperature: 0.7,
      max_tokens: 4096,
      system_prompt: '',
      enabled: true,
    })
    applyLlmConfig(data)
    message.success('配置已保存')
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
  }
}

function resetConfig(): void {
  modal.confirm({
    title: '恢复默认配置',
    content: '将清除已保存的大模型配置，确定继续?',
    okText: '恢复',
    cancelText: '取消',
    async onOk() {
      try {
        const data = await api<LlmConfigResponse>('/api/llm/config', 'DELETE')
        applyLlmConfig(data)
        message.info('已恢复默认配置')
      } catch (err) {
        message.error(`恢复失败: ${errorMessage(err)}`)
      }
    },
  })
}

onMounted(async () => {
  await Promise.all([loadLlmConfig(), loadSerialSettings(), loadHeights(true), refreshPorts(), refreshStatus()])
  statusTimer = setInterval(async () => {
    // 运动中不抢占串口锁，切页时仅拉取当前页所需状态
    if (jogging.value || startingRemote.value || descendingCruise.value || connecting.value) return
    if (activeSection.value === 'heights') {
      await loadHeights(false)
    } else if (activeSection.value === 'serial') {
      await refreshStatus()
    }
  }, 2500)
})

onBeforeUnmount(() => {
  if (statusTimer) clearInterval(statusTimer)
  stopHeightRemote()
})
</script>

<style scoped>
.settings-page { max-width: 1120px; }

.settings-layout {
  display: grid;
  grid-template-columns: 190px minmax(0, 1fr);
  gap: 16px;
  align-items: start;
}

.settings-sidebar {
  position: sticky;
  top: 80px;
  padding: 6px;
  border: 1px solid var(--border);
  border-radius: 10px;
  background: var(--surface);
}

.settings-sidebar :deep(.ant-menu) {
  border-inline-end: none;
  background: transparent;
}

.settings-content { min-width: 0; }

.serial-grid {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 180px;
  gap: 0 16px;
}

.remote-workbench {
  display: grid;
  grid-template-columns: minmax(250px, 320px) minmax(0, 1fr);
  gap: 16px;
  margin-bottom: 16px;
  padding: 12px;
  border: 1px solid var(--border);
  border-radius: 10px;
  background: #fafafa;
}

.remote-pad {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.step-selector {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.remote-coords {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 12px;
  color: #475467;
}

.jog-stack {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 10px;
  border: 1px solid var(--border);
  border-radius: 8px;
  background: var(--surface);
}

.jog-btn {
  height: 44px;
  font-weight: 600;
}

.jog-readout {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 6px 10px;
  border-radius: 6px;
  background: #f2f4f7;
  font-size: 13px;
  color: #344054;
}

.jog-readout strong {
  font-size: 15px;
  color: #1677ff;
}

.remote-save-row {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.remote-camera {
  display: flex;
  flex-direction: column;
  min-width: 0;
}

.remote-camera-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  margin-bottom: 6px;
  font-size: 13px;
  font-weight: 500;
  color: #344054;
}

.remote-camera-frame {
  flex: 1;
  display: flex;
  align-items: center;
  justify-content: center;
  min-height: 220px;
  max-height: 280px;
  overflow: hidden;
  border-radius: 8px;
  border: 1px solid var(--border);
  background: #101828;
}

.remote-camera-frame img {
  width: 100%;
  height: 100%;
  max-height: 280px;
  object-fit: contain;
  display: block;
}

.remote-camera-empty {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 8px;
  padding: 20px;
  color: #d0d5dd;
  font-size: 13px;
}

.settings-card {
  margin-bottom: 16px;
  border: 1px solid var(--border);
  box-shadow: 0 1px 2px rgba(16, 24, 40, 0.04);
}

.settings-card :deep(.ant-card-head-title) {
  display: flex;
  align-items: center;
  gap: 10px;
}

.card-title { font-weight: 600; }

.form-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 0 16px;
}

.actions {
  display: flex;
  flex-wrap: wrap;
  gap: 10px;
  margin-top: 6px;
}

@media (max-width: 900px) {
  .settings-layout { grid-template-columns: 1fr; }
  .settings-sidebar { position: static; }
  .serial-grid { grid-template-columns: 1fr; }
  .remote-workbench { grid-template-columns: 1fr; }
}

@media (max-width: 640px) {
  .form-grid { grid-template-columns: 1fr; }
  .remote-save-row { grid-template-columns: 1fr; }
}
</style>
