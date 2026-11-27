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
              <a-tag color="blue">共 {{ profiles.length }} 个</a-tag>
            </template>
            <template #extra>
              <a-button type="primary" size="small" @click="openCreateModal">+ 添加模型</a-button>
            </template>

            <div v-if="loadingProfiles && !profiles.length" class="empty-state">加载中...</div>

            <div v-else-if="!profiles.length" class="empty-state">
              <p>暂未配置大模型，点击右上角「+ 添加模型」添加一个或多个模型并随时切换。</p>
              <a-button type="primary" @click="openCreateModal">+ 添加模型</a-button>
            </div>

            <div v-else class="llm-list">
              <div
                v-for="item in profiles"
                :key="item.id"
                class="llm-row"
                :class="{ active: item.is_active }"
              >
                <div class="llm-row-main">
                  <div class="llm-row-title">
                    <strong class="llm-name">{{ item.name }}</strong>
                    <a-tag v-if="item.is_active" color="green">当前使用</a-tag>
                    <a-tag>{{ providerLabel(item.provider) }}</a-tag>
                    <a-tag :color="item.api_key_set ? 'cyan' : 'orange'">
                      {{ item.api_key_set ? `Key: ${item.api_key_masked}` : '未填 Key' }}
                    </a-tag>
                  </div>
                  <div class="llm-row-meta">
                    <span>模型：<code>{{ item.model }}</code></span>
                    <span class="meta-sep">·</span>
                    <span>接口：<code>POST {{ resolveEndpoint(item.base_url, item.model) }}</code></span>
                  </div>
                </div>

                <div class="llm-row-actions">
                  <a-button
                    v-if="!item.is_active"
                    size="small"
                    type="primary"
                    ghost
                    :loading="activatingId === item.id"
                    @click="activateProfile(item.id)"
                  >
                    设为当前
                  </a-button>
                  <a-button v-else size="small" disabled>已启用</a-button>
                  <a-button size="small" @click="openEditModal(item)">编辑</a-button>
                  <a-button size="small" danger ghost @click="confirmDeleteProfile(item)">删除</a-button>
                </div>
              </div>
            </div>
          </a-card>
        </template>
      </section>
    </div>

    <a-modal
      v-model:open="modalOpen"
      :title="editingId ? '编辑大模型配置' : '添加大模型'"
      :confirm-loading="savingProfile"
      ok-text="保存"
      cancel-text="取消"
      width="600px"
      @ok="submitProfile"
    >
      <a-form layout="vertical" :model="formState" style="margin-top: 12px">
        <a-form-item label="配置名称（可选）">
          <a-input
            v-model:value="formState.name"
            placeholder="留空自动按「厂商 · 模型名」命名，如 OpenAI · gpt-6.2-astra"
          />
        </a-form-item>

        <div class="form-grid">
          <a-form-item label="模型厂商" required>
            <a-select
              v-model:value="formState.provider"
              :options="providerOptions"
              @change="onProviderChange"
            />
          </a-form-item>

          <a-form-item label="模型名称" required>
            <a-auto-complete
              v-model:value="formState.model"
              :options="modelOptions"
              placeholder="选择或输入模型名"
            />
          </a-form-item>
        </div>

        <a-form-item
          label="Base URL"
          required
          :extra="`实际调用接口：POST ${resolveEndpoint(formState.baseUrl, formState.model)}`"
        >
          <a-input v-model:value="formState.baseUrl" :placeholder="BASE_URL_HINT" />
        </a-form-item>

        <a-form-item label="API Key">
          <a-input-password
            v-model:value="formState.apiKey"
            :placeholder="editingKeyMasked ? `已保存 (${editingKeyMasked})，留空不修改` : 'sk-...'"
            autocomplete="off"
          />
        </a-form-item>

        <a-form-item style="margin-bottom: 0">
          <a-checkbox v-model:checked="formState.activate">保存后立即设为当前使用模型</a-checkbox>
        </a-form-item>
      </a-form>
    </a-modal>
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
  Checkbox as ACheckbox,
  Form as AForm,
  FormItem as AFormItem,
  Input as AInput,
  InputPassword as AInputPassword,
  Menu as AMenu,
  Modal as AModal,
  Select as ASelect,
  Tag as ATag,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type {
  ConnectResponse,
  LlmProfile,
  LlmProfilesResponse,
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

const BASE_URL_HINT = 'https://api.openai.com/v1'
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

// 多大模型列表管理
const profiles = ref<LlmProfile[]>([])
const loadingProfiles = ref(false)
const activatingId = ref<string | null>(null)
const modalOpen = ref(false)
const savingProfile = ref(false)
const editingId = ref<string | null>(null)
const editingKeyMasked = ref('')

const formState = reactive({
  name: '',
  provider: 'openai',
  model: 'gpt-6.2-astra',
  baseUrl: 'https://api.openai.com/v1',
  apiKey: '',
  activate: true,
})

const providerOptions = PROVIDERS.map((item) => ({ label: item.label, value: item.key }))
const currentProvider = computed(
  () => PROVIDERS.find((item) => item.key === formState.provider) || PROVIDERS[PROVIDERS.length - 1],
)
const modelOptions = computed(() => currentProvider.value.models.map((model) => ({ value: model })))

function providerLabel(key: string): string {
  return PROVIDERS.find((p) => p.key === key)?.label || key
}

function resolveEndpoint(rawBaseUrl: string, modelName: string): string {
  const rawBase = (rawBaseUrl || 'https://api.openai.com/v1').trim().replace(/\/+$/, '')
  const model = (modelName || '').trim().toLowerCase()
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
}

async function loadProfiles(): Promise<void> {
  loadingProfiles.value = true
  try {
    const res = await api<LlmProfilesResponse>('/api/llm/profiles')
    profiles.value = res.profiles || []
  } catch (err) {
    console.warn('读取大模型列表失败', err)
  } finally {
    loadingProfiles.value = false
  }
}

function openCreateModal(): void {
  editingId.value = null
  editingKeyMasked.value = ''
  Object.assign(formState, {
    name: '',
    provider: 'openai',
    model: 'gpt-6.2-astra',
    baseUrl: 'https://api.openai.com/v1',
    apiKey: '',
    activate: true,
  })
  modalOpen.value = true
}

function openEditModal(item: LlmProfile): void {
  editingId.value = item.id
  editingKeyMasked.value = item.api_key_set ? item.api_key_masked : ''
  Object.assign(formState, {
    name: item.name,
    provider: item.provider,
    model: item.model,
    baseUrl: item.base_url,
    apiKey: '',
    activate: item.is_active,
  })
  modalOpen.value = true
}

function onProviderChange(value: unknown): void {
  const key = typeof value === 'string' ? value : String(value ?? '')
  const preset = PROVIDERS.find((item) => item.key === key)
  if (!preset) return
  formState.baseUrl = preset.baseUrl
  formState.model = preset.models[0] || ''
}

async function submitProfile(): Promise<void> {
  if (!formState.model.trim()) {
    message.warning('请输入模型名称')
    return
  }
  if (!formState.baseUrl.trim()) {
    message.warning('请输入 Base URL')
    return
  }
  savingProfile.value = true
  try {
    const payload = {
      name: formState.name.trim(),
      provider: formState.provider,
      model: formState.model.trim(),
      base_url: formState.baseUrl.trim(),
      api_key: formState.apiKey.trim(),
      temperature: 0.7,
      max_tokens: 4096,
      system_prompt: '',
      activate: formState.activate,
    }
    const res = editingId.value
      ? await api<LlmProfilesResponse>(`/api/llm/profiles/${editingId.value}`, 'PUT', payload)
      : await api<LlmProfilesResponse>('/api/llm/profiles', 'POST', payload)
    profiles.value = res.profiles || []
    modalOpen.value = false
    message.success(editingId.value ? '大模型配置已更新' : '已添加大模型配置')
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
  } finally {
    savingProfile.value = false
  }
}

async function activateProfile(id: string): Promise<void> {
  activatingId.value = id
  try {
    const res = await api<LlmProfilesResponse>(`/api/llm/profiles/${id}/activate`, 'POST', {})
    profiles.value = res.profiles || []
    message.success('已切换当前使用的大模型')
  } catch (err) {
    message.error(`切换失败: ${errorMessage(err)}`)
  } finally {
    activatingId.value = null
  }
}

function confirmDeleteProfile(item: LlmProfile): void {
  modal.confirm({
    title: '删除大模型配置',
    content: `确定删除「${item.name}」吗？`,
    okText: '删除',
    okType: 'danger',
    cancelText: '取消',
    async onOk() {
      try {
        const res = await api<LlmProfilesResponse>(`/api/llm/profiles/${item.id}`, 'DELETE')
        profiles.value = res.profiles || []
        message.info('已删除大模型配置')
      } catch (err) {
        message.error(`删除失败: ${errorMessage(err)}`)
      }
    },
  })
}

onMounted(async () => {
  await Promise.all([loadProfiles(), loadSerialSettings(), refreshPorts(), refreshStatus()])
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

.empty-state {
  text-align: center;
  padding: 32px 16px;
  color: var(--text-secondary, #64748b);
}

.llm-list {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.llm-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  padding: 14px 16px;
  border: 1px solid var(--border, #e5e7eb);
  border-radius: 10px;
  background: #fafafa;
  transition: border-color 0.2s, background-color 0.2s;
}

.llm-row.active {
  border-color: #91caff;
  background: #f0f7ff;
}

.llm-row-main {
  min-width: 0;
  flex: 1;
}

.llm-row-title {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 8px;
  margin-bottom: 6px;
}

.llm-name {
  font-size: 15px;
  color: #1f2329;
}

.llm-row-meta {
  font-size: 12.5px;
  color: var(--text-secondary, #64748b);
  word-break: break-all;
}

.llm-row-meta code {
  font-family: ui-monospace, monospace;
  font-size: 12px;
  color: #334155;
  background: rgba(15, 23, 42, 0.05);
  padding: 1px 5px;
  border-radius: 4px;
}

.meta-sep {
  margin: 0 8px;
}

.llm-row-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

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
  .llm-row { flex-direction: column; align-items: flex-start; }
}

@media (max-width: 640px) {
  .form-grid { grid-template-columns: 1fr; }
}
</style>
