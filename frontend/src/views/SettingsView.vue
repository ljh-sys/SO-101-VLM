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
                <a-tooltip title="保存并连接串口">
                  <a-button type="primary" :loading="connecting" @click="connectSerial">
                    <template #icon><LinkOutlined /></template>
                    连接
                  </a-button>
                </a-tooltip>
                <a-tooltip title="断开串口连接">
                  <a-button :disabled="!connected" class="icon-btn" @click="disconnectSerial">
                    <template #icon><DisconnectOutlined /></template>
                  </a-button>
                </a-tooltip>
              </div>
            </a-form>
          </a-card>
        </template>

        <template v-else>
          <section class="llm-surface">
            <header class="llm-header">
              <div class="llm-header-left">
                <h2 class="llm-title">大模型接入</h2>
                <span class="llm-count">{{ profiles.length }}</span>
              </div>
              <a-tooltip title="添加模型配置">
                <a-button type="primary" shape="circle" class="add-btn" @click="openCreateModal">
                  <template #icon><PlusOutlined /></template>
                </a-button>
              </a-tooltip>
            </header>

            <div v-if="loadingProfiles && !profiles.length" class="empty-state">加载中...</div>

            <div v-else-if="!profiles.length" class="empty-state">
              <p>暂未配置大模型</p>
              <a-tooltip title="添加模型配置">
                <a-button type="primary" shape="circle" size="large" @click="openCreateModal">
                  <template #icon><PlusOutlined /></template>
                </a-button>
              </a-tooltip>
            </div>

            <div v-else class="llm-list">
              <div
                v-for="item in profiles"
                :key="item.id"
                class="llm-row"
                :class="{ active: item.is_active }"
              >
                <span
                  class="active-dot"
                  :class="{ on: item.is_active }"
                  :title="item.is_active ? '当前使用' : '未启用'"
                />

                <div class="llm-row-main">
                  <div class="llm-row-head">
                    <strong class="llm-name" :title="item.name">{{ item.name }}</strong>
                    <span class="provider-chip">{{ providerLabel(item.provider) }}</span>
                    <a-tooltip v-if="!item.api_key_set" title="未配置 API Key">
                      <span class="warn-chip">!</span>
                    </a-tooltip>
                    <a-tooltip
                      v-if="profileTestResults[item.id]"
                      :title="
                        profileTestResults[item.id].ok
                          ? `多模态连通正常 · ${profileTestResults[item.id].latency_ms}ms · ${profileTestResults[item.id].reply || 'OK'}`
                          : profileTestResults[item.id].error || '连通失败'
                      "
                    >
                      <span
                        class="probe-chip"
                        :class="profileTestResults[item.id].ok ? 'ok' : 'fail'"
                      >
                        {{
                          profileTestResults[item.id].ok
                            ? `${profileTestResults[item.id].latency_ms}ms`
                            : '×'
                        }}
                      </span>
                    </a-tooltip>
                  </div>

                  <div class="llm-row-sub">
                    <span class="mono-item">{{ item.model }}</span>
                    <span class="sub-dot">·</span>
                    <a-tooltip :title="`POST ${resolveEndpoint(item.base_url, item.model)}`">
                      <span class="host-item">{{ formatHost(item.base_url) }}</span>
                    </a-tooltip>
                    <template v-if="item.api_key_set">
                      <span class="sub-dot">·</span>
                      <span class="key-item">{{ item.api_key_masked }}</span>
                    </template>
                  </div>
                </div>

                <div class="llm-row-actions">
                  <a-tooltip title="测试多模态连通性">
                    <a-button
                      type="text"
                      shape="circle"
                      size="small"
                      class="action-icon-btn"
                      :loading="testingProfileId === item.id"
                      @click="testSavedProfile(item)"
                    >
                      <template #icon><ApiOutlined /></template>
                    </a-button>
                  </a-tooltip>

                  <a-tooltip :title="item.is_active ? '当前使用中' : '设为当前使用'">
                    <a-button
                      type="text"
                      shape="circle"
                      size="small"
                      class="action-icon-btn"
                      :class="{ 'is-active-icon': item.is_active }"
                      :disabled="item.is_active"
                      :loading="activatingId === item.id"
                      @click="activateProfile(item.id)"
                    >
                      <template #icon>
                        <CheckCircleFilled v-if="item.is_active" />
                        <CheckCircleOutlined v-else />
                      </template>
                    </a-button>
                  </a-tooltip>

                  <a-tooltip title="编辑">
                    <a-button
                      type="text"
                      shape="circle"
                      size="small"
                      class="action-icon-btn"
                      @click="openEditModal(item)"
                    >
                      <template #icon><EditOutlined /></template>
                    </a-button>
                  </a-tooltip>

                  <a-tooltip title="删除">
                    <a-button
                      type="text"
                      shape="circle"
                      size="small"
                      class="action-icon-btn danger-hover"
                      @click="confirmDeleteProfile(item)"
                    >
                      <template #icon><DeleteOutlined /></template>
                    </a-button>
                  </a-tooltip>
                </div>
              </div>
            </div>
          </section>
        </template>
      </section>
    </div>

    <a-modal
      v-model:open="modalOpen"
      :title="editingId ? '编辑模型' : '添加模型'"
      :confirm-loading="savingProfile"
      ok-text="保存"
      cancel-text="取消"
      width="520px"
      @ok="submitProfile"
    >
      <a-form layout="vertical" :model="formState" class="compact-form">
        <div class="form-grid">
          <a-form-item label="厂商" required>
            <a-select
              v-model:value="formState.provider"
              :options="providerOptions"
              @change="onProviderChange"
            />
          </a-form-item>

          <a-form-item label="模型" required>
            <div class="model-input-row">
              <a-auto-complete
                v-model:value="formState.model"
                :options="modelOptions"
                placeholder="选择或输入模型名"
                style="flex: 1"
              />
              <a-tooltip title="从接口拉取模型列表">
                <a-button
                  class="icon-btn"
                  :loading="fetchingModels"
                  @click="fetchRemoteModels"
                >
                  <template #icon><SyncOutlined /></template>
                </a-button>
              </a-tooltip>
            </div>
          </a-form-item>
        </div>

        <a-form-item label="Base URL" required>
          <a-input v-model:value="formState.baseUrl" :placeholder="BASE_URL_HINT" />
        </a-form-item>

        <div class="form-grid">
          <a-form-item label="API Key">
            <a-input-password
              v-model:value="formState.apiKey"
              :placeholder="editingKeyMasked ? `已存 ${editingKeyMasked}` : 'sk-...'"
              autocomplete="off"
            />
          </a-form-item>

          <a-form-item label="备注名称（可选）">
            <a-input v-model:value="formState.name" placeholder="留空自动命名" />
          </a-form-item>
        </div>

        <div class="modal-test-bar">
          <a-checkbox v-model:checked="formState.activate">保存后设为当前</a-checkbox>
          <a-tooltip title="测试多模态连通性">
            <a-button
              size="small"
              class="icon-btn"
              :loading="testingModal"
              @click="testModalConnection"
            >
              <template #icon><ApiOutlined /></template>
            </a-button>
          </a-tooltip>
        </div>

        <a-alert
          v-if="modalTestResult"
          :type="modalTestResult.ok ? 'success' : 'error'"
          show-icon
          style="margin-top: 12px"
          :message="
            modalTestResult.ok
              ? `连通正常 · ${modalTestResult.api_mode === 'responses' ? 'Responses' : 'Chat'} · ${modalTestResult.latency_ms}ms`
              : `连通失败 · ${modalTestResult.latency_ms ?? 0}ms`
          "
          :description="modalTestResult.ok ? modalTestResult.reply : modalTestResult.error"
        />
      </a-form>
    </a-modal>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import type { MenuProps } from 'ant-design-vue'
import {
  Alert as AAlert,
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
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  ApiOutlined,
  CheckCircleFilled,
  CheckCircleOutlined,
  DeleteOutlined,
  DisconnectOutlined,
  EditOutlined,
  LinkOutlined,
  PlusOutlined,
  SyncOutlined,
} from '@ant-design/icons-vue'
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
    label: 'Claude',
    baseUrl: 'https://api.anthropic.com',
    models: ['claude-opus-5-5', 'claude-sonnet-5-5', 'claude-haiku-5-5'],
  },
  {
    key: 'gemini',
    label: 'Gemini',
    baseUrl: 'https://generativelanguage.googleapis.com',
    models: ['gemini-2.5-pro', 'gemini-2.5-flash'],
  },
  {
    key: 'qwen',
    label: '通义千问',
    baseUrl: 'https://dashscope.aliyuncs.com/compatible-mode/v1',
    models: ['qwen-max', 'qwen-plus'],
  },
  { key: 'deepseek', label: 'DeepSeek', baseUrl: 'https://api.deepseek.com', models: ['deepseek-chat', 'deepseek-reasoner'] },
  { key: 'moonshot', label: 'Kimi', baseUrl: 'https://api.moonshot.cn/v1', models: ['moonshot-v1-8k'] },
  { key: 'zhipu', label: '智谱 GLM', baseUrl: 'https://open.bigmodel.cn/api/paas/v4', models: ['glm-4-plus'] },
  { key: 'ollama', label: 'Ollama', baseUrl: 'http://127.0.0.1:11434/v1', models: ['llama3.1', 'qwen2.5'] },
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
interface LlmTestResult {
  ok: boolean
  latency_ms?: number
  api_mode?: string
  vision_checked?: boolean
  reply?: string
  error?: string
}

const profiles = ref<LlmProfile[]>([])
const loadingProfiles = ref(false)
const activatingId = ref<string | null>(null)
const testingProfileId = ref<string | null>(null)
const profileTestResults = reactive<Record<string, LlmTestResult>>({})
const modalOpen = ref(false)
const savingProfile = ref(false)
const fetchingModels = ref(false)
const testingModal = ref(false)
const fetchedModels = ref<string[]>([])
const modalTestResult = ref<LlmTestResult | null>(null)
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
const modelOptions = computed(() => {
  const merged = Array.from(new Set([...fetchedModels.value, ...currentProvider.value.models]))
  return merged.map((model) => ({ value: model }))
})

function providerLabel(key: string): string {
  return PROVIDERS.find((p) => p.key === key)?.label || key
}

function formatHost(rawBaseUrl: string): string {
  const raw = (rawBaseUrl || '').trim()
  if (!raw) return '--'
  try {
    return new URL(raw).host
  } catch {
    return raw.replace(/^https?:\/\//i, '').split('/')[0] || raw
  }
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
  fetchedModels.value = []
  modalTestResult.value = null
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
  fetchedModels.value = []
  modalTestResult.value = null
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

async function fetchRemoteModels(): Promise<void> {
  if (!formState.baseUrl.trim()) {
    message.warning('请先填写 Base URL')
    return
  }
  fetchingModels.value = true
  try {
    const res = await api<{ ok: boolean; models: string[]; count: number; latency_ms: number }>(
      '/api/llm/models',
      'POST',
      {
        base_url: formState.baseUrl.trim(),
        api_key: formState.apiKey.trim(),
        profile_id: editingId.value || '',
      },
    )
    fetchedModels.value = res.models || []
    if (fetchedModels.value.length) {
      message.success(`已拉取 ${fetchedModels.value.length} 个模型 (${res.latency_ms}ms)`)
    } else {
      message.info('模型列表为空')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    fetchingModels.value = false
  }
}

async function testModalConnection(): Promise<void> {
  if (!formState.model.trim() || !formState.baseUrl.trim()) {
    message.warning('请先填写模型与 Base URL')
    return
  }
  testingModal.value = true
  modalTestResult.value = null
  try {
    const res = await api<LlmTestResult>('/api/llm/test', 'POST', {
      base_url: formState.baseUrl.trim(),
      api_key: formState.apiKey.trim(),
      model: formState.model.trim(),
      profile_id: editingId.value || '',
      check_vision: true,
    })
    modalTestResult.value = res
    if (res.ok) {
      message.success(`多模态连通正常 (${res.latency_ms}ms)`)
    } else {
      message.error(`连通失败: ${res.error || '未知错误'}`)
    }
  } catch (err) {
    modalTestResult.value = { ok: false, error: errorMessage(err) }
    message.error(`连通测试异常: ${errorMessage(err)}`)
  } finally {
    testingModal.value = false
  }
}

async function testSavedProfile(item: LlmProfile): Promise<void> {
  testingProfileId.value = item.id
  try {
    const res = await api<LlmTestResult>('/api/llm/test', 'POST', {
      profile_id: item.id,
      check_vision: true,
    })
    profileTestResults[item.id] = res
    if (res.ok) {
      message.success(`「${item.name}」连通正常 (${res.latency_ms}ms)`)
    } else {
      message.error(`「${item.name}」连通失败: ${res.error || '未知错误'}`)
    }
  } catch (err) {
    profileTestResults[item.id] = { ok: false, error: errorMessage(err) }
    message.error(`测试失败: ${errorMessage(err)}`)
  } finally {
    testingProfileId.value = null
  }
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
    message.success(editingId.value ? '配置已更新' : '已添加模型')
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
    message.success('已切换当前模型')
  } catch (err) {
    message.error(`切换失败: ${errorMessage(err)}`)
  } finally {
    activatingId.value = null
  }
}

function confirmDeleteProfile(item: LlmProfile): void {
  modal.confirm({
    title: '删除模型配置',
    content: `确定删除「${item.name}」吗？`,
    okText: '删除',
    okType: 'danger',
    cancelText: '取消',
    async onOk() {
      try {
        const res = await api<LlmProfilesResponse>(`/api/llm/profiles/${item.id}`, 'DELETE')
        profiles.value = res.profiles || []
        message.info('已删除')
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
.settings-page { max-width: 1020px; }

.settings-layout {
  display: grid;
  grid-template-columns: 176px minmax(0, 1fr);
  gap: 20px;
  align-items: start;
}

.settings-sidebar {
  position: sticky;
  top: 76px;
  padding: 6px;
  border: 1px solid rgba(15, 23, 42, 0.07);
  border-radius: 12px;
  background: var(--surface, #ffffff);
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.03);
}

.settings-sidebar :deep(.ant-menu) {
  border-inline-end: none;
  background: transparent;
}

.settings-content { min-width: 0; }

.serial-grid {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 170px;
  gap: 0 16px;
}

.settings-card {
  border: 1px solid rgba(15, 23, 42, 0.07);
  border-radius: 14px;
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.04);
}

.card-title { font-weight: 600; }

/* 极简大模型接入面板 */
.llm-surface {
  background: var(--surface, #ffffff);
  border: 1px solid rgba(15, 23, 42, 0.07);
  border-radius: 14px;
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.04);
  overflow: hidden;
}

.llm-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 14px 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.06);
}

.llm-header-left {
  display: flex;
  align-items: center;
  gap: 8px;
}

.llm-title {
  margin: 0;
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
}

.llm-count {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  min-width: 20px;
  height: 20px;
  padding: 0 6px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  color: #64748b;
  background: #f1f5f9;
}

.add-btn {
  box-shadow: 0 2px 6px rgba(22, 119, 255, 0.25);
}

.empty-state {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 12px;
  padding: 40px 16px;
  color: #94a3b8;
  font-size: 13px;
}

.empty-state p { margin: 0; }

.llm-list {
  display: flex;
  flex-direction: column;
}

.llm-row {
  display: flex;
  align-items: center;
  gap: 14px;
  padding: 13px 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.05);
  transition: background-color 0.16s ease;
}

.llm-row:last-child {
  border-bottom: none;
}

.llm-row:hover {
  background: #f8fafc;
}

.llm-row.active {
  background: linear-gradient(90deg, rgba(22, 119, 255, 0.055), rgba(22, 119, 255, 0.01));
}

.active-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  flex-shrink: 0;
  background: #cbd5e1;
  transition: background-color 0.2s, box-shadow 0.2s;
}

.active-dot.on {
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.18);
}

.llm-row-main {
  min-width: 0;
  flex: 1;
}

.llm-row-head {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
}

.llm-name {
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.provider-chip {
  flex-shrink: 0;
  padding: 1px 7px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 500;
  color: #475569;
  background: #f1f5f9;
}

.warn-chip {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 16px;
  height: 16px;
  border-radius: 50%;
  font-size: 11px;
  font-weight: 700;
  color: #d97706;
  background: #fef3c7;
  flex-shrink: 0;
}

.probe-chip {
  flex-shrink: 0;
  padding: 1px 6px;
  border-radius: 999px;
  font-size: 11px;
  font-family: ui-monospace, monospace;
  font-weight: 600;
}

.probe-chip.ok {
  color: #059669;
  background: #d1fae5;
}

.probe-chip.fail {
  color: #dc2626;
  background: #fee2e2;
}

.llm-row-sub {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-top: 3px;
  font-size: 12px;
  color: #64748b;
  overflow: hidden;
  white-space: nowrap;
  text-overflow: ellipsis;
}

.mono-item {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  color: #334155;
  overflow: hidden;
  text-overflow: ellipsis;
}

.host-item,
.key-item {
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 11.5px;
  color: #94a3b8;
}

.sub-dot {
  color: #cbd5e1;
  flex-shrink: 0;
}

.llm-row-actions {
  display: flex;
  align-items: center;
  gap: 4px;
  flex-shrink: 0;
}

.action-icon-btn {
  color: #64748b;
  transition: color 0.15s, background-color 0.15s, transform 0.12s;
}

.action-icon-btn:hover {
  color: #0f172a;
  background: rgba(15, 23, 42, 0.06);
}

.action-icon-btn:active {
  transform: scale(0.92);
}

.action-icon-btn.is-active-icon,
.action-icon-btn.is-active-icon:disabled {
  color: #10b981;
  opacity: 1;
}

.action-icon-btn.danger-hover:hover {
  color: #dc2626;
  background: #fef2f2;
}

.icon-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.compact-form {
  margin-top: 10px;
}

.compact-form :deep(.ant-form-item) {
  margin-bottom: 14px;
}

.model-input-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

.modal-test-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding-top: 2px;
}

.form-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 0 14px;
}

.actions {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-top: 4px;
}

@media (max-width: 900px) {
  .settings-layout { grid-template-columns: 1fr; }
  .settings-sidebar { position: static; }
  .serial-grid { grid-template-columns: 1fr; }
}

@media (max-width: 640px) {
  .form-grid { grid-template-columns: 1fr; }
  .key-item { display: none; }
}
</style>
