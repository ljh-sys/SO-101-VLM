<template>
  <AppHeader :has-sidebar="true" :connected="connected" :status-text="statusText" />
  <div class="mobile-drawer-backdrop" :class="{ 'is-open': mobileSidebarOpen }" @click="closeMobileSidebar" />

  <main class="settings-workspace">
    <aside class="settings-sidebar mobile-drawer-rail" :class="{ 'is-open': mobileSidebarOpen }">
      <div class="mobile-drawer-head">
        <span class="mobile-drawer-title">系统设置</span>
        <button type="button" class="mobile-drawer-close" aria-label="收起侧边栏" @click="closeMobileSidebar">&times;</button>
      </div>
      <div class="rail-label">系统设置</div>
      <button
        v-for="item in visibleSections"
        :key="item.key"
        type="button"
        class="rail-nav-item"
        :class="{ active: activeSection === item.key }"
        @click="selectSection(item.key)"
      >
        <span>{{ item.label }}</span>
      </button>
    </aside>

    <section class="settings-canvas">
      <div class="settings-inner">
        <template v-if="activeSection === 'serial'">
          <header class="section-header">
            <div class="section-title-group">
              <h1 class="section-title">机械臂串口</h1>
              <span v-if="statusLoaded" class="conn-indicator" :class="{ on: connected }">
                <span class="conn-dot" />
                {{ connected ? '已连接' : '未连接' }}
              </span>
            </div>
          </header>

          <div class="setting-rows">
            <div class="setting-row">
              <div class="setting-row-info">
                <div class="setting-row-label">串口设备</div>
                <div class="setting-row-desc">选择连接 SO-101 机械臂总线的 USB 串口</div>
              </div>
              <div class="setting-row-control">
                <a-select
                  v-model:value="serialPort"
                  :options="portOptions"
                  :loading="loadingPorts"
                  placeholder="选择串口"
                  class="setting-select"
                  @dropdown-visible-change="refreshPorts"
                />
                <a-button class="icon-btn" aria-label="刷新串口列表" :loading="loadingPorts" @click="refreshPorts">
                  <template #icon><SyncOutlined /></template>
                </a-button>
              </div>
            </div>

            <div class="setting-row">
              <div class="setting-row-info">
                <div class="setting-row-label">通信波特率</div>
                <div class="setting-row-desc">飞特 STS 舵机默认通信速率为 1000000</div>
              </div>
              <div class="setting-row-control">
                <a-select
                  v-model:value="serialBaud"
                  :options="BAUD_OPTIONS"
                  class="setting-select"
                />
              </div>
            </div>

            <div class="setting-row">
              <div class="setting-row-info">
                <div class="setting-row-label">连接控制</div>
                <div class="setting-row-desc">
                  {{ connected ? `已建立串口连接${serialPort ? ` (${serialPort})` : ''}` : '点击右侧按钮建立与机械臂的实时通信' }}
                </div>
              </div>
              <div class="setting-row-control">
                <a-button v-if="connected" @click="disconnectSerial">
                  <template #icon><DisconnectOutlined /></template>
                  断开连接
                </a-button>
                <a-button type="primary" :loading="connecting" @click="connectSerial">
                  <template #icon><LinkOutlined /></template>
                  {{ connected ? '重新连接' : '连接串口' }}
                </a-button>
              </div>
            </div>
          </div>
        </template>

        <template v-else-if="activeSection === 'camera'">
          <CameraPanel :index="1" title="腕部相机" />
        </template>

        <template v-else-if="activeSection === 'storage'">
          <CloudStoragePanel />
        </template>

        <template v-else-if="activeSection === 'accounts' && isAdmin">
          <AccountManagePanel />
        </template>

        <template v-else>
          <header class="section-header">
            <div class="section-title-group">
              <h1 class="section-title">大模型接入</h1>
            </div>
            <button type="button" class="primary-pill-btn" @click="openCreateModal">
              <PlusOutlined />
              <span>添加模型</span>
            </button>
          </header>

          <div v-if="!profilesLoaded" class="empty-state" style="visibility: hidden" aria-hidden="true" />

          <div v-else-if="!profiles.length" class="empty-state">
            <p>暂未配置视觉大模型</p>
            <button type="button" class="primary-pill-btn" @click="openCreateModal">
              <PlusOutlined />
              <span>添加模型</span>
            </button>
          </div>

          <div v-else class="llm-list">
            <div
              v-for="item in profiles"
              :key="item.id"
              class="llm-row"
              :class="{ active: item.is_active }"
            >
              <span class="active-dot" :class="{ on: item.is_active }" />

              <div class="llm-row-main">
                <div class="llm-row-head">
                  <strong class="llm-name">{{ item.name }}</strong>
                  <span class="provider-chip">{{ providerLabel(item.provider) }}</span>
                  <span v-if="item.is_active" class="active-chip">当前使用</span>
                  <span v-if="!item.api_key_set" class="warn-chip">未填 Key</span>
                  <span
                    v-if="profileTestResults[item.id]"
                    class="probe-chip"
                    :class="profileTestResults[item.id].ok ? 'ok' : 'fail'"
                  >
                    {{
                      profileTestResults[item.id].ok
                        ? `${profileTestResults[item.id].latency_ms}ms`
                        : '连通失败'
                    }}
                  </span>
                </div>

                <div class="llm-row-sub">
                  <span class="mono-item">{{ item.model }}</span>
                  <span class="sub-dot">·</span>
                  <span class="host-item">{{ formatHost(item.base_url) }}</span>
                </div>
              </div>

              <div class="llm-row-actions">
                <a-button
                  type="text"
                  shape="circle"
                  size="small"
                  class="action-icon-btn"
                  aria-label="测试多模态连通性"
                  :loading="testingProfileId === item.id"
                  @click="testSavedProfile(item)"
                >
                  <template #icon><ApiOutlined /></template>
                </a-button>

                <a-button
                  type="text"
                  shape="circle"
                  size="small"
                  class="action-icon-btn"
                  aria-label="设为当前使用"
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

                <a-button
                  type="text"
                  shape="circle"
                  size="small"
                  class="action-icon-btn"
                  title="复制配置到下一栏"
                  aria-label="复制配置到下一栏"
                  :loading="duplicatingId === item.id"
                  @click="duplicateProfile(item)"
                >
                  <template #icon><CopyOutlined /></template>
                </a-button>

                <a-button
                  type="text"
                  shape="circle"
                  size="small"
                  class="action-icon-btn"
                  aria-label="编辑"
                  @click="openEditModal(item)"
                >
                  <template #icon><EditOutlined /></template>
                </a-button>

                <a-button
                  type="text"
                  shape="circle"
                  size="small"
                  class="action-icon-btn danger-hover"
                  aria-label="删除"
                  @click="confirmDeleteProfile(item)"
                >
                  <template #icon><DeleteOutlined /></template>
                </a-button>
              </div>
            </div>
          </div>
        </template>
      </div>
    </section>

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
              <a-button
                class="icon-btn"
                aria-label="从接口拉取模型列表"
                :loading="fetchingModels"
                @click="fetchRemoteModels"
              >
                <template #icon><SyncOutlined /></template>
              </a-button>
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
          <a-button
            size="small"
            class="icon-btn"
            aria-label="测试多模态连通性"
            :loading="testingModal"
            @click="testModalConnection"
          >
            <template #icon><ApiOutlined /></template>
          </a-button>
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
import { computed, onActivated, onMounted, reactive, ref, watch } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import {
  Alert as AAlert,
  App as AntApp,
  AutoComplete as AAutoComplete,
  Button as AButton,
  Checkbox as ACheckbox,
  Form as AForm,
  FormItem as AFormItem,
  Input as AInput,
  InputPassword as AInputPassword,
  Modal as AModal,
  Select as ASelect,
} from 'ant-design-vue'
import {
  ApiOutlined,
  CheckCircleFilled,
  CheckCircleOutlined,
  CopyOutlined,
  DeleteOutlined,
  DisconnectOutlined,
  EditOutlined,
  LinkOutlined,
  PlusOutlined,
  SyncOutlined,
} from '@ant-design/icons-vue'
import AccountManagePanel from '../components/AccountManagePanel.vue'
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
import CloudStoragePanel from '../components/CloudStoragePanel.vue'
import { api, errorMessage } from '../api'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useAuth } from '../composables/useAuth'
import { useMobileSidebar } from '../composables/useMobileSidebar'
import type {
  ConnectResponse,
  LlmProfile,
  LlmProfilesResponse,
  PortsResponse,
  SerialSettingsResponse,
  SettingsResponse,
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
const { user: authUser } = useAuth()
const { mobileSidebarOpen, closeMobileSidebar } = useMobileSidebar()

const isAdmin = computed(() => Boolean(authUser.value?.is_admin))

const SECTION_ITEMS = [
  { key: 'serial', label: '机械臂串口' },
  { key: 'camera', label: '腕部相机' },
  { key: 'llm', label: '大模型接入' },
  { key: 'storage', label: '云端存储' },
  { key: 'accounts', label: '账号管理' },
] as const

type SectionKey = (typeof SECTION_ITEMS)[number]['key']

const visibleSections = computed(() =>
  isAdmin.value ? SECTION_ITEMS : SECTION_ITEMS.filter((item) => item.key !== 'accounts'),
)

function normalizeSection(tab: unknown): SectionKey {
  if (tab === 'camera' || tab === 'llm' || tab === 'serial' || tab === 'storage') return tab
  if (tab === 'accounts' && isAdmin.value) return 'accounts'
  return 'serial'
}

const activeSection = ref<SectionKey>(normalizeSection(route.query.tab))

watch(
  [() => route.path, () => route.query.tab, isAdmin],
  ([path, tab, admin]) => {
    if (!admin && activeSection.value === 'accounts') {
      activeSection.value = 'serial'
    }
    if (path !== '/settings') return
    if (tab !== undefined && tab !== null && tab !== '') {
      activeSection.value = normalizeSection(tab)
    }
  },
)

onActivated(() => {
  const qTab = route.query.tab
  if (qTab !== undefined && qTab !== null && qTab !== '') {
    activeSection.value = normalizeSection(qTab)
  } else if (activeSection.value !== 'serial') {
    void router.replace({ path: '/settings', query: { tab: activeSection.value } })
  }
})

function selectSection(key: SectionKey): void {
  closeMobileSidebar()
  if (key === 'accounts' && !isAdmin.value) return
  activeSection.value = key
  void router.replace({ query: { ...route.query, tab: key } })
}

// 串口配置
const { snapshot: sharedStatus, statusLoaded: sharedStatusLoaded, refreshSharedRobotStatus } = useRobotStatus()
const serialPort = ref<string | undefined>(sharedStatus.value?.port || undefined)
const serialBaud = ref(sharedStatus.value?.baud || 1_000_000)
const ports = ref<string[]>([])
const loadingPorts = ref(false)
const connecting = ref(false)
const connected = ref(Boolean(sharedStatus.value?.connected))
const statusLoaded = ref(Boolean(sharedStatusLoaded.value || sharedStatus.value))
const activePort = ref<string | null>(sharedStatus.value?.port ?? null)
const servoIds = ref<number[]>(sharedStatus.value?.ids || [])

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

function applySharedStatus(status: { connected: boolean; port?: string; ids?: number[] }): void {
  statusLoaded.value = true
  if (connecting.value) return
  connected.value = status.connected
  activePort.value = status.port ?? null
  servoIds.value = status.ids || []
}

watch(sharedStatus, (st) => {
  if (st) applySharedStatus(st)
})

async function refreshStatus(): Promise<void> {
  try {
    const st = await refreshSharedRobotStatus(true)
    if (st) applySharedStatus(st)
  } finally {
    statusLoaded.value = true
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
    message.success(`已连接 ${serialPort.value}（${res.ids.length} 个舵机）`)
  } catch (err) {
    message.error(`连接失败：${errorMessage(err)}`)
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
const profilesLoaded = ref(false)
const loadingProfiles = ref(false)
const activatingId = ref<string | null>(null)
const duplicatingId = ref<string | null>(null)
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

async function loadProfiles(): Promise<void> {
  loadingProfiles.value = true
  try {
    const res = await api<LlmProfilesResponse>('/api/llm/profiles')
    profiles.value = res.profiles || []
  } catch (err) {
    console.warn('读取大模型列表失败', err)
  } finally {
    loadingProfiles.value = false
    profilesLoaded.value = true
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

async function duplicateProfile(item: LlmProfile): Promise<void> {
  duplicatingId.value = item.id
  try {
    const res = await api<LlmProfilesResponse>(
      `/api/llm/profiles/${encodeURIComponent(item.id)}/duplicate`,
      'POST',
      {},
    )
    profiles.value = res.profiles || []
    message.success('已复制配置到下一栏')
  } catch (err) {
    message.error(`复制失败: ${errorMessage(err)}`)
  } finally {
    duplicatingId.value = null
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
})
</script>

<style scoped>
/* 全屏无卡片分栏工作区：左侧轻灰导航栏 + 右侧纯白画布 */
.settings-workspace {
  display: grid;
  grid-template-columns: 236px minmax(0, 1fr);
  min-height: calc(100vh - 58px);
  background: #ffffff;
}

.settings-sidebar {
  position: sticky;
  top: 58px;
  align-self: start;
  height: calc(100vh - 58px);
  padding: 20px 12px;
  background: #f8f9fb;
  border-right: 1px solid rgba(15, 23, 42, 0.065);
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.rail-label {
  padding: 0 10px 8px;
  font-size: 11.5px;
  font-weight: 600;
  color: #94a3b8;
  letter-spacing: 0.03em;
}

.rail-nav-item {
  width: 100%;
  text-align: left;
  border: none;
  background: transparent;
  padding: 9px 12px;
  border-radius: 9px;
  font-size: 13.5px;
  font-weight: 500;
  color: #334155;
  cursor: pointer;
  transition: background-color 0.14s ease, box-shadow 0.14s ease, color 0.14s ease;
}

.rail-nav-item:hover {
  background: rgba(15, 23, 42, 0.045);
  color: #0f172a;
}

.rail-nav-item.active {
  background: #ffffff;
  color: #0f172a;
  font-weight: 600;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.06);
}

.settings-canvas {
  min-width: 0;
  padding: 34px 48px 52px;
  background: #ffffff;
}

.settings-inner {
  max-width: 920px;
  width: 100%;
  margin: 0 auto;
}

.section-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding-bottom: 16px;
  margin-bottom: 22px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.section-title-group {
  display: flex;
  align-items: center;
  gap: 10px;
}

.section-title {
  margin: 0;
  font-family: var(--font-display);
  font-size: 18px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.015em;
}

.conn-indicator {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 12px;
  color: #94a3b8;
}

.conn-indicator.on {
  color: #059669;
}

.conn-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #cbd5e1;
}

.conn-indicator.on .conn-dot {
  background: #10b981;
}

.primary-pill-btn {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 7px 14px;
  border: none;
  border-radius: 999px;
  background: #0f172a;
  color: #ffffff;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  transition: background-color 0.15s ease, transform 0.12s ease;
}

.primary-pill-btn:hover {
  background: #1e293b;
}

.primary-pill-btn:active {
  transform: scale(0.97);
}

.setting-rows {
  display: flex;
  flex-direction: column;
}

.setting-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 24px;
  padding: 20px 0;
  border-bottom: 1px solid rgba(15, 23, 42, 0.055);
}

.setting-row:first-child {
  padding-top: 6px;
}

.setting-row:last-child {
  border-bottom: none;
}

.setting-row-info {
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.setting-row-label {
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
}

.setting-row-desc {
  font-size: 12.5px;
  color: #64748b;
  line-height: 1.5;
}

.setting-row-control {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.setting-select {
  width: 280px;
}

.empty-state {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 14px;
  padding: 48px 16px;
  color: #94a3b8;
  font-size: 13.5px;
}

.empty-state p { margin: 0; }

/* 无卡片分割线列表 */
.llm-list {
  display: flex;
  flex-direction: column;
}

.llm-row {
  display: flex;
  align-items: center;
  gap: 14px;
  padding: 14px 10px;
  margin: 0 -10px;
  border-radius: 10px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.055);
  transition: background-color 0.15s ease;
}

.llm-row:last-child {
  border-bottom: none;
}

.llm-row:hover {
  background: #f8f9fb;
}

.active-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
  background: #cbd5e1;
  transition: background-color 0.2s, box-shadow 0.2s;
}

.active-dot.on {
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.16);
}

.llm-row-main {
  min-width: 0;
  flex: 1;
}

.llm-row-head {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
  flex-wrap: wrap;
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
  padding: 1px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 500;
  color: #64748b;
  background: #f1f5f9;
}

.active-chip {
  flex-shrink: 0;
  padding: 1px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 500;
  color: #059669;
  background: #ecfdf5;
}

.warn-chip {
  flex-shrink: 0;
  padding: 1px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 500;
  color: #b45309;
  background: #fffbeb;
}

.probe-chip {
  flex-shrink: 0;
  padding: 1px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-family: var(--font-mono);
  font-weight: 500;
}

.probe-chip.ok {
  color: #059669;
  background: #ecfdf5;
}

.probe-chip.fail {
  color: #dc2626;
  background: #fef2f2;
}

.llm-row-sub {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-top: 4px;
  font-size: 12px;
  color: #64748b;
  overflow: hidden;
  white-space: nowrap;
  text-overflow: ellipsis;
}

.mono-item {
  font-family: var(--font-mono);
  color: #475569;
  overflow: hidden;
  text-overflow: ellipsis;
}

.host-item {
  font-family: var(--font-mono);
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
  gap: 10px;
  margin-top: 6px;
}

@media (max-width: 900px) {
  .settings-workspace {
    grid-template-columns: minmax(0, 1fr);
    min-height: calc(100dvh - 92px);
  }
  .settings-sidebar .rail-label {
    display: none;
  }
  .settings-canvas {
    min-width: 0;
    padding: 16px 14px 28px;
  }
  .section-header {
    padding-bottom: 12px;
    margin-bottom: 16px;
  }
  .setting-row {
    flex-direction: column;
    align-items: stretch;
    gap: 10px;
  }
  .setting-row-control {
    width: 100%;
    min-width: 0;
    justify-content: flex-start;
  }
  .setting-select {
    width: 100%;
    min-width: 0;
    flex: 1;
  }
}

@media (max-width: 640px) {
  .form-grid { grid-template-columns: 1fr; }
}
</style>
