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

                <a-form-item label="Base URL" :extra="`实际调用接口：POST ${resolvedEndpoint}`">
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
  InputPassword as AInputPassword,
  Menu as AMenu,
  Select as ASelect,
  Space as ASpace,
  Tag as ATag,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type {
  ConnectResponse,
  LlmConfigResponse,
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
  { key: 'openai', label: 'OpenAI', baseUrl: 'https://api.openai.com/v1', models: ['gpt-6.2-astra', 'gpt-4o', 'gpt-4o-mini'] },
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
  { key: 'llm', label: '大模型接入' },
]

const activeSection = ref(route.query.tab === 'llm' ? 'llm' : 'serial')

const onMenuClick: MenuProps['onClick'] = ({ key }) => {
  activeSection.value = String(key)
  void router.replace({ query: { ...route.query, tab: String(key) } })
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
const resolvedEndpoint = computed(() => {
  const rawBase = (llmConfig.baseUrl || 'https://api.openai.com/v1').trim().replace(/\/+$/, '')
  const model = (llmConfig.model || '').trim().toLowerCase()
  const useResponses =
    rawBase.toLowerCase().endsWith('/responses') ||
    (!rawBase.toLowerCase().endsWith('/chat/completions') && (model.startsWith('gpt-6') || model.includes('astra')))
  if (useResponses) {
    if (rawBase.toLowerCase().endsWith('/responses')) return rawBase
    const base = rawBase.toLowerCase().endsWith('/chat/completions')
      ? rawBase.slice(0, -'/chat/completions'.length)
      : rawBase
    return base.endsWith('/v1') ? `${base}/responses` : `${base}/v1/responses`
  }
  if (rawBase.toLowerCase().endsWith('/chat/completions')) return rawBase
  return rawBase.endsWith('/v1') ? `${rawBase}/chat/completions` : `${rawBase}/v1/chat/completions`
})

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
  await Promise.all([loadLlmConfig(), loadSerialSettings(), refreshPorts(), refreshStatus()])
  statusTimer = setInterval(async () => {
    if (connecting.value) return
    if (activeSection.value === 'serial') {
      await refreshStatus()
    }
  }, 2500)
})

onBeforeUnmount(() => {
  if (statusTimer) clearInterval(statusTimer)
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
}

@media (max-width: 640px) {
  .form-grid { grid-template-columns: 1fr; }
}
</style>
