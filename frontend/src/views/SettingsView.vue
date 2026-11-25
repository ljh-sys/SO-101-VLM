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
                {{ connected ? '已连接' : '未连接' }}
              </a-tag>
            </template>

            <a-form layout="vertical">
              <div class="serial-grid">
                <a-form-item label="串口设备">
                  <a-select
                    v-model:value="serialPort"
                    :options="portOptions"
                    :loading="loadingPorts"
                    placeholder="选择外部串口"
                    @dropdown-visible-change="refreshPorts"
                  />
                </a-form-item>
                <a-form-item label="波特率">
                  <a-select v-model:value="serialBaud" :options="BAUD_OPTIONS" />
                </a-form-item>
              </div>

              <div class="actions">
                <a-button type="primary" :loading="connecting" @click="connectSerial">保存并连接</a-button>
                <a-button :loading="savingSerial" @click="saveSerialOnly">仅保存</a-button>
                <a-button :disabled="!connected" @click="disconnectSerial">断开</a-button>
              </div>
            </a-form>

            <a-descriptions :column="2" size="small" bordered class="serial-status">
              <a-descriptions-item label="当前连接">
                {{ connected ? `${activePort ?? '--'} @ ${activeBaud ?? '--'}` : '未连接' }}
              </a-descriptions-item>
              <a-descriptions-item label="舵机">
                {{ servoIds.length ? servoIds.join(', ') : '--' }}
              </a-descriptions-item>
            </a-descriptions>
          </a-card>
        </template>

        <template v-else-if="activeSection === 'heights'">
          <a-card :bordered="false" class="settings-card">
            <template #title>
              <span class="card-title">抓取高度与步长示教 (SQLite 持久化)</span>
              <a-tag color="blue">2D视觉对齐模式</a-tag>
            </template>

            <a-alert
              class="teaching-alert"
              type="info"
              show-icon
              message="工作原理说明"
              description="1. 第五轴恒定居中(2048)，第四轴动态俯仰补偿使末端始终垂直向下；2. 指令一旦触发，机械臂首先自动平稳下降到「巡航高度」进行平面二维寻球对齐；3. 视觉两点重合后自动下探至「抓取深度」闭爪抓取。"
            />

            <a-descriptions :column="3" size="small" bordered class="height-status">
              <a-descriptions-item label="当前末端高度 Z">
                <strong style="color: #1677ff">{{ currentZ !== null ? currentZ.toFixed(1) : '--' }} mm</strong>
              </a-descriptions-item>
              <a-descriptions-item label="当前保存巡航高度">
                <strong style="color: #52c41a">{{ savedCruiseZ.toFixed(1) }} mm</strong>
              </a-descriptions-item>
              <a-descriptions-item label="当前保存抓取深度">
                <strong style="color: #52c41a">{{ savedGraspZ.toFixed(1) }} mm</strong>
              </a-descriptions-item>
            </a-descriptions>

            <a-form layout="vertical" style="margin-top: 16px">
              <div class="form-grid">
                <a-form-item label="巡航搜索高度 Z (mm)" extra="支持键盘直接输入数值，按回车或点击下方保存">
                  <a-space direction="vertical" style="width: 100%">
                    <a-input-number
                      v-model:value="cruiseHeightZ"
                      :min="-40"
                      :max="300"
                      :step="0.5"
                      :precision="1"
                      placeholder="支持手动输入数值 (mm)"
                      style="width: 100%"
                      @pressEnter="saveHeights"
                    />
                    <a-button
                      type="dashed"
                      block
                      :loading="capturing"
                      @click="captureHeight('cruise')"
                    >
                      捕获当前末端位置为「巡航高度」
                    </a-button>
                  </a-space>
                </a-form-item>

                <a-form-item label="抓取下探深度 Z (mm)" extra="支持键盘直接输入数值，按回车或点击下方保存">
                  <a-space direction="vertical" style="width: 100%">
                    <a-input-number
                      v-model:value="graspHeightZ"
                      :min="-40"
                      :max="200"
                      :step="0.5"
                      :precision="1"
                      placeholder="支持手动输入数值 (mm)"
                      style="width: 100%"
                      @pressEnter="saveHeights"
                    />
                    <a-button
                      type="dashed"
                      block
                      :loading="capturing"
                      @click="captureHeight('grasp')"
                    >
                      捕获当前末端位置为「抓取深度」
                    </a-button>
                  </a-space>
                </a-form-item>

                <a-form-item label="单步对齐移动距离 (mm)" class="span-2">
                  <div class="slider-row">
                    <a-slider v-model:value="stepSizeMm" :min="5" :max="50" :step="1" />
                    <a-tag class="slider-value">{{ stepSizeMm }} mm</a-tag>
                  </div>
                </a-form-item>
              </div>

              <div class="actions">
                <a-button type="primary" :loading="savingHeights" @click="saveHeights">保存高度配置</a-button>
                <a-button :loading="descendingCruise" @click="testDescendCruise">移至巡航高度</a-button>
                <a-button @click="loadHeights(true)">重新读取</a-button>
              </div>
            </a-form>
          </a-card>

          <!-- 示教末端竖直向下卡片 -->
          <a-card :bordered="false" class="settings-card" style="margin-top: 16px">
            <template #title>
              <span class="card-title">示教末端竖直向下 (姿态自适应学习)</span>
              <a-tag :color="verticalData.calibrated ? 'green' : 'orange'">
                {{ verticalData.calibrated ? `已校准 (基于 ${verticalData.sample_count} 个示教点)` : '未校准 (使用默认理论模型)' }}
              </a-tag>
              <a-tag :color="verticalTeachMode ? 'blue' : 'default'">
                {{ verticalTeachMode ? '示教中 · 舵机释放扭矩' : '锁定中 · 舵机已使能' }}
              </a-tag>
            </template>

            <a-alert
              class="teaching-alert"
              type="info"
              show-icon
              message="示教末端竖直向下步骤说明"
              description="1. 点击「进入垂直示教模式」释放机械臂关节扭矩；2. 手动掰动机械臂摆动 3~6 个不同手臂伸展姿势（如近处、中距离、远处）；3. 在每个姿势下将夹爪手动微调至严格竖直向下，点击「采集当前竖直姿态点」；4. 采集满 3 个点后点击「完成示教并拟合学习」，系统通过多元线性回归自适应学习出末端垂直补偿模型并持久化存入 SQLite。"
            />

            <!-- 实时姿态与拟合模型状态 -->
            <a-descriptions :column="4" size="small" bordered class="height-status">
              <a-descriptions-item label="大臂 J2 实时点位">
                {{ liveServos['2'] ?? '--' }}
              </a-descriptions-item>
              <a-descriptions-item label="小臂 J3 实时点位">
                {{ liveServos['3'] ?? '--' }}
              </a-descriptions-item>
              <a-descriptions-item label="手腕 J4 实时点位">
                {{ liveServos['4'] ?? '--' }}
              </a-descriptions-item>
              <a-descriptions-item label="当前姿势预测 J4">
                <strong style="color: #1677ff">{{ predictedLiveJ4 ?? '--' }}</strong>
              </a-descriptions-item>
              <a-descriptions-item label="拟合模型" :span="3">
                <span v-if="verticalData.calibrated" style="color: #0958d9">
                  J4 = {{ verticalData.params.a.toFixed(4) }} × J2 + {{ verticalData.params.b.toFixed(4) }} × J3 + {{ verticalData.params.c.toFixed(2) }} (平均残差: ±{{ verticalData.params.mae.toFixed(1) }} ticks)
                </span>
                <span v-else style="color: #8c8c8c">
                  理论基准: J4 = -0.3824 × J2 + -0.8076 × J3 + 5441.00
                </span>
              </a-descriptions-item>
              <a-descriptions-item label="已采集点数">
                {{ verticalData.sample_count }} 个
              </a-descriptions-item>
            </a-descriptions>

            <!-- 示教操作按钮组 -->
            <div class="actions" style="margin-bottom: 16px">
              <a-button
                :danger="verticalTeachMode"
                :loading="togglingMode"
                @click="toggleVerticalTeachMode"
              >
                {{ verticalTeachMode ? '退出示教模式 (恢复舵机扭矩)' : '进入示教模式 (释放舵机扭矩)' }}
              </a-button>

              <a-button
                type="primary"
                :loading="capturingSample"
                @click="captureVerticalSample"
              >
                采集当前竖直姿态点 (第 {{ verticalData.sample_count + 1 }} 点)
              </a-button>

              <a-button
                type="dashed"
                :disabled="verticalData.sample_count < 3"
                :loading="fittingModel"
                @click="fitVerticalModel"
              >
                完成示教并拟合学习 (需 ≥ 3 点)
              </a-button>

              <a-button
                :disabled="verticalTeachMode"
                :loading="testingVertical"
                @click="testVerticalCompensation"
              >
                测试当前姿势垂直对齐
              </a-button>

              <a-button
                danger
                :disabled="!verticalData.samples.length"
                @click="clearVerticalSamples"
              >
                清空示教点
              </a-button>
            </div>

            <!-- 示教采集样本列表 -->
            <a-table
              v-if="verticalData.samples.length"
              :data-source="verticalTableData"
              :columns="SAMPLE_COLUMNS"
              size="small"
              :pagination="false"
              row-key="id"
            >
              <template #bodyCell="{ column, record }">
                <template v-if="column.key === 'action'">
                  <a-button type="link" danger size="small" @click="deleteVerticalSample(record.id)">
                    删除
                  </a-button>
                </template>
              </template>
            </a-table>
          </a-card>
        </template>

        <template v-else>
          <a-card :bordered="false" class="settings-card">
            <template #title>
              <span class="card-title">大模型接入</span>
              <a-tag :color="llmConfig.enabled ? 'green' : 'default'">
                {{ llmConfig.enabled ? '已启用' : '未启用' }}
              </a-tag>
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
                    placeholder="选择或直接输入模型名"
                  />
                </a-form-item>

                <a-form-item label="Base URL" class="span-2">
                  <a-input v-model:value="llmConfig.baseUrl" :placeholder="BASE_URL_HINT" />
                </a-form-item>

                <a-form-item label="API Key" class="span-2">
                  <a-input-password
                    v-model:value="llmConfig.apiKey"
                    :placeholder="apiKeySet ? '已保存,留空不修改' : 'sk-...'"
                    autocomplete="off"
                  />
                </a-form-item>

                <a-form-item label="启用该模型">
                  <a-switch v-model:checked="llmConfig.enabled" />
                </a-form-item>

                <a-form-item label="最大输出 Tokens">
                  <a-input-number
                    v-model:value="llmConfig.maxTokens"
                    :min="1"
                    :max="131072"
                    :step="256"
                    style="width: 100%"
                  />
                </a-form-item>

                <a-form-item label="Temperature" class="span-2">
                  <div class="slider-row">
                    <a-slider v-model:value="llmConfig.temperature" :min="0" :max="2" :step="0.1" />
                    <a-tag class="slider-value">{{ llmConfig.temperature.toFixed(1) }}</a-tag>
                  </div>
                </a-form-item>

                <a-form-item label="系统提示词" class="span-2">
                  <a-textarea
                    v-model:value="llmConfig.systemPrompt"
                    :rows="3"
                    placeholder="例如:你是一个机械臂控制助手,负责理解用户指令并生成动作序列。"
                  />
                </a-form-item>
              </div>
            </a-form>

            <div class="actions">
              <a-button type="primary" @click="saveConfig">保存配置</a-button>
              <a-button :loading="testing" @click="testConnection">测试连接</a-button>
              <a-button @click="resetConfig">恢复默认</a-button>
            </div>
          </a-card>

          <a-card title="当前配置摘要" :bordered="false" class="settings-card">
            <a-descriptions :column="2" size="small" bordered>
              <a-descriptions-item label="厂商">{{ providerLabel }}</a-descriptions-item>
              <a-descriptions-item label="模型">{{ llmConfig.model || '--' }}</a-descriptions-item>
              <a-descriptions-item label="Base URL" :span="2">{{ llmConfig.baseUrl || '--' }}</a-descriptions-item>
              <a-descriptions-item label="API Key">{{ maskedKey }}</a-descriptions-item>
              <a-descriptions-item label="温度">{{ llmConfig.temperature.toFixed(1) }}</a-descriptions-item>
              <a-descriptions-item label="最大 Tokens">{{ llmConfig.maxTokens ?? '--' }}</a-descriptions-item>
              <a-descriptions-item label="系统提示词" :span="2">
                {{ llmConfig.systemPrompt || '--' }}
              </a-descriptions-item>
            </a-descriptions>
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
  Alert as AAlert,
  App as AntApp,
  AutoComplete as AAutoComplete,
  Button as AButton,
  Card as ACard,
  Descriptions as ADescriptions,
  DescriptionsItem as ADescriptionsItem,
  Form as AForm,
  FormItem as AFormItem,
  Input as AInput,
  InputNumber as AInputNumber,
  InputPassword as AInputPassword,
  Menu as AMenu,
  Select as ASelect,
  Slider as ASlider,
  Space as ASpace,
  Switch as ASwitch,
  Table as ATable,
  Tag as ATag,
  Textarea as ATextarea,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type {
  ConnectResponse,
  HeightCaptureResponse,
  HeightsConfigResponse,
  LlmConfigResponse,
  PortsResponse,
  SerialSettingsResponse,
  SettingsResponse,
  StatusResponse,
  VerticalSample,
  VerticalTeachingResponse,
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
  temperature: number
  maxTokens: number | undefined
  systemPrompt: string
  enabled: boolean
}

const STORAGE_KEY = 'so101.llm.config'
const BASE_URL_HINT = 'https://api.example.com/v1'
const BAUD_OPTIONS = [
  { label: '1000000', value: 1_000_000 },
  { label: '500000', value: 500_000 },
  { label: '250000', value: 250_000 },
  { label: '115200', value: 115_200 },
  { label: '57600', value: 57_600 },
]

const PROVIDERS: ProviderPreset[] = [
  {
    key: 'openai',
    label: 'OpenAI',
    baseUrl: 'https://api.openai.com/v1',
    models: ['gpt-4o', 'gpt-4o-mini'],
  },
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
  {
    key: 'ernie',
    label: '百度文心',
    baseUrl: 'https://qianfan.baidubce.com/v2',
    models: ['ernie-4.0-8k'],
  },
  {
    key: 'zhipu',
    label: '智谱 GLM',
    baseUrl: 'https://open.bigmodel.cn/api/paas/v4',
    models: ['glm-4-plus'],
  },
  {
    key: 'deepseek',
    label: 'DeepSeek',
    baseUrl: 'https://api.deepseek.com',
    models: ['deepseek-chat', 'deepseek-reasoner'],
  },
  {
    key: 'moonshot',
    label: 'Moonshot Kimi',
    baseUrl: 'https://api.moonshot.cn/v1',
    models: ['moonshot-v1-8k'],
  },
  {
    key: 'ollama',
    label: 'Ollama 本地',
    baseUrl: 'http://127.0.0.1:11434/v1',
    models: ['llama3.1', 'qwen2.5'],
  },
  {
    key: 'custom',
    label: '自定义',
    baseUrl: '',
    models: [],
  },
]

const DEFAULT_CONFIG: LlmConfig = {
  provider: 'anthropic',
  model: 'claude-sonnet-5-5',
  baseUrl: 'https://api.anthropic.com',
  apiKey: '',
  temperature: 0.7,
  maxTokens: 4096,
  systemPrompt: '你是一个机械臂控制助手,负责理解用户指令并生成动作序列。',
  enabled: true,
}

const { message, modal } = AntApp.useApp()

const route = useRoute()
const router = useRouter()

const SECTION_ITEMS: MenuProps['items'] = [
  { key: 'serial', label: '机械臂串口' },
  { key: 'heights', label: '抓取高度示教' },
  { key: 'llm', label: '大模型配置' },
]

const activeSection = ref(route.query.tab === 'llm' ? 'llm' : (route.query.tab === 'heights' ? 'heights' : 'serial'))

const onMenuClick: MenuProps['onClick'] = ({ key }) => {
  activeSection.value = String(key)
  void router.replace({ query: { ...route.query, tab: String(key) } })
}

// 示教高度与米制步长状态
const savedCruiseZ = ref<number>(65.0)
const savedGraspZ = ref<number>(5.0)
const cruiseHeightZ = ref<number>(65.0)
const graspHeightZ = ref<number>(5.0)
const stepSizeMm = ref<number>(20.0)
const currentZ = ref<number | null>(null)
const capturing = ref(false)
const savingHeights = ref(false)
const descendingCruise = ref(false)

async function loadHeights(forceFormUpdate = false): Promise<void> {
  try {
    const res = await api<HeightsConfigResponse>('/api/settings/heights')
    if (res.ok) {
      savedCruiseZ.value = res.cruise_height_z
      savedGraspZ.value = res.grasp_height_z
      if (forceFormUpdate) {
        cruiseHeightZ.value = res.cruise_height_z
        graspHeightZ.value = res.grasp_height_z
        stepSizeMm.value = res.step_size_mm
      }
      if (res.current_z !== undefined) {
        currentZ.value = res.current_z
      }
    }
  } catch (err) {
    console.warn('读取高度示教失败', err)
  }
}

async function captureHeight(target: 'cruise' | 'grasp'): Promise<void> {
  capturing.value = true
  try {
    const res = await api<HeightCaptureResponse>('/api/settings/heights/capture', 'POST', { target })
    if (res.ok) {
      const captured = Number(res.captured_z.toFixed(1))
      if (target === 'cruise') {
        cruiseHeightZ.value = captured
        savedCruiseZ.value = captured
      } else {
        graspHeightZ.value = captured
        savedGraspZ.value = captured
      }
      currentZ.value = res.captured_z
      message.success(
        target === 'cruise'
          ? `已成功捕获当前高度 ${res.captured_z.toFixed(1)} mm 作为「巡航高度」`
          : `已成功捕获当前高度 ${res.captured_z.toFixed(1)} mm 作为「抓取深度」`
      )
    }
  } catch (err) {
    message.error(`高度捕获失败: ${errorMessage(err)}`)
  } finally {
    capturing.value = false
  }
}

async function saveHeights(): Promise<void> {
  if (cruiseHeightZ.value === null || cruiseHeightZ.value === undefined) {
    message.warning('请输入有效的巡航搜索高度数值')
    return
  }
  if (graspHeightZ.value === null || graspHeightZ.value === undefined) {
    message.warning('请输入有效的抓取下探深度数值')
    return
  }
  savingHeights.value = true
  try {
    const res = await api<HeightsConfigResponse>('/api/settings/heights', 'POST', {
      cruise_height_z: Number(cruiseHeightZ.value),
      grasp_height_z: Number(graspHeightZ.value),
      step_size_mm: Number(stepSizeMm.value),
    })
    if (res.ok) {
      savedCruiseZ.value = res.cruise_height_z
      savedGraspZ.value = res.grasp_height_z
      message.success('高度与步长配置已保存到 SQLite')
    }
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
  } finally {
    savingHeights.value = false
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
      message.success(`机械臂末端已平稳移动至巡航高度 (Z=${res.new_xyz.z.toFixed(1)} mm)，末端保持垂直向下`)
    }
  } catch (err) {
    message.error(`下降至巡航高度失败: ${errorMessage(err)}`)
  } finally {
    descendingCruise.value = false
  }
}

// 示教末端竖直向下状态与回归学习
const verticalData = reactive<VerticalTeachingResponse>({
  ok: true,
  calibrated: false,
  params: { calibrated: false, a: -0.3824, b: -0.8076, c: 5441.0, mae: 0.0 },
  samples: [],
  sample_count: 0,
  teach_mode: false,
  current_servos: {},
})
const liveServos = ref<Record<string, number>>({})
const verticalTeachMode = ref(false)
const togglingMode = ref(false)
const capturingSample = ref(false)
const fittingModel = ref(false)
const testingVertical = ref(false)

const SAMPLE_COLUMNS = [
  { title: '序号', key: 'index', dataIndex: 'index', width: 70 },
  { title: '大臂 J2', dataIndex: 't2', key: 't2' },
  { title: '小臂 J3', dataIndex: 't3', key: 't3' },
  { title: '示教竖直 J4', dataIndex: 't4', key: 't4' },
  { title: '拟合预测 J4', dataIndex: 'pred_t4', key: 'pred_t4' },
  { title: '拟合残差', dataIndex: 'error', key: 'error' },
  { title: '操作', key: 'action', width: 80 },
]

const predictedLiveJ4 = computed(() => {
  const t2 = liveServos.value['2']
  const t3 = liveServos.value['3']
  if (t2 === undefined || t3 === undefined) return null
  const { a, b, c } = verticalData.params
  return Math.round(a * t2 + b * t3 + c)
})

const verticalTableData = computed(() => {
  const { a, b, c } = verticalData.params
  return verticalData.samples.map((s, idx) => {
    const pred = Math.round(a * s.t2 + b * s.t3 + c)
    const err = pred - s.t4
    return {
      ...s,
      index: idx + 1,
      pred_t4: pred,
      error: (err > 0 ? `+${err}` : `${err}`) + ' ticks',
    }
  })
})

async function loadVerticalSamples(): Promise<void> {
  try {
    const res = await api<VerticalTeachingResponse>('/api/settings/vertical/samples')
    if (res.ok) {
      Object.assign(verticalData, res)
      verticalTeachMode.value = res.teach_mode
      if (res.current_servos) {
        liveServos.value = res.current_servos
      }
    }
  } catch (err) {
    console.warn('读取垂直示教样本失败', err)
  }
}

async function toggleVerticalTeachMode(): Promise<void> {
  togglingMode.value = true
  try {
    const nextMode = !verticalTeachMode.value
    const res = await api<{ ok: boolean; teach_mode: boolean }>('/api/settings/vertical/mode', 'POST', {
      enable: nextMode,
    })
    verticalTeachMode.value = res.teach_mode
    message.success(
      nextMode
        ? '已进入垂直示教模式：机械臂关节扭矩已释放，请用手轻轻摆动机械臂到不同姿势'
        : '已退出垂直示教模式：舵机扭矩已恢复使能'
    )
    await loadVerticalSamples()
  } catch (err) {
    message.error(`切换示教模式失败: ${errorMessage(err)}`)
  } finally {
    togglingMode.value = false
  }
}

async function captureVerticalSample(): Promise<void> {
  capturingSample.value = true
  try {
    const res = await api<VerticalTeachingResponse>('/api/settings/vertical/capture', 'POST')
    Object.assign(verticalData, res)
    message.success(
      `成功采集第 ${res.sample_count} 个竖直位姿点 (J2=${res.current_servos['2']}, J3=${res.current_servos['3']}, J4=${res.current_servos['4']})`
    )
  } catch (err) {
    message.error(`采集位姿点失败: ${errorMessage(err)}`)
  } finally {
    capturingSample.value = false
  }
}

async function deleteVerticalSample(id: number): Promise<void> {
  try {
    const res = await api<VerticalTeachingResponse>(`/api/settings/vertical/samples/${id}`, 'DELETE')
    Object.assign(verticalData, res)
    message.info('已删除该示教点')
  } catch (err) {
    message.error(`删除失败: ${errorMessage(err)}`)
  }
}

async function clearVerticalSamples(): Promise<void> {
  modal.confirm({
    title: '清空所有垂直示教点',
    content: '将清除已采集的所有示教样本，并恢复默认理论模型，确定清空？',
    async onOk() {
      try {
        const res = await api<VerticalTeachingResponse>('/api/settings/vertical/samples', 'DELETE')
        Object.assign(verticalData, res)
        message.info('已清空所有示教点')
      } catch (err) {
        message.error(`清空失败: ${errorMessage(err)}`)
      }
    },
  })
}

async function fitVerticalModel(): Promise<void> {
  fittingModel.value = true
  try {
    const res = await api<VerticalTeachingResponse>('/api/settings/vertical/fit', 'POST')
    Object.assign(verticalData, res)
    verticalTeachMode.value = false
    message.success(
      `自适应学习完成！已拟合出高精度垂直补偿模型 (平均残差: ±${res.params.mae.toFixed(1)} ticks)`
    )
  } catch (err) {
    message.error(`拟合学习失败: ${errorMessage(err)}`)
  } finally {
    fittingModel.value = false
  }
}

async function testVerticalCompensation(): Promise<void> {
  testingVertical.value = true
  try {
    const res = await api<{ ok: boolean; t2: number; t3: number; t4_target: number }>(
      '/api/settings/vertical/test',
      'POST'
    )
    if (res.ok) {
      message.success(`已应用末端垂直对齐控制 (J4 -> ${res.t4_target})`)
      await loadVerticalSamples()
    }
  } catch (err) {
    message.error(`测试对齐失败: ${errorMessage(err)}`)
  } finally {
    testingVertical.value = false
  }
}

const serialPort = ref<string | undefined>(undefined)
const serialBaud = ref(1_000_000)
const ports = ref<string[]>([])
const loadingPorts = ref(false)
const connecting = ref(false)
const savingSerial = ref(false)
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
  if (connected.value) {
    return `已连接 ${activePort.value ?? '--'} @ ${activeBaud.value ?? '--'}`
  }
  return serialPort.value ? `未连接 · ${serialPort.value}` : '未连接'
})

const llmConfig = reactive<LlmConfig>({ ...DEFAULT_CONFIG })
const testing = ref(false)
const apiKeySet = ref(false)

const providerOptions = PROVIDERS.map((item) => ({ label: item.label, value: item.key }))

const provider = computed(() => (
  PROVIDERS.find((item) => item.key === llmConfig.provider) || PROVIDERS[PROVIDERS.length - 1]
))
const providerLabel = computed(() => provider.value.label)
const modelOptions = computed(() => provider.value.models.map((model) => ({ value: model })))

const maskedKey = computed(() => {
  const key = llmConfig.apiKey.trim()
  if (key) {
    if (key.length <= 8) return '••••••••'
    return `${key.slice(0, 4)}••••${key.slice(-4)}`
  }
  return apiKeySet.value ? '已保存' : '未填写'
})

function clampTemperature(value: number): number {
  return Math.min(2, Math.max(0, value))
}

async function refreshPorts(): Promise<void> {
  loadingPorts.value = true
  try {
    const res = await api<PortsResponse>('/api/ports')
    ports.value = res.ports || []
    if (!serialPort.value && ports.value.length) {
      serialPort.value = ports.value[0]
    }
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
    if (typeof data.serial_baud === 'number' && data.serial_baud > 0) {
      serialBaud.value = data.serial_baud
    }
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

async function saveSerialOnly(): Promise<void> {
  if (!serialPort.value) {
    message.warning('请选择串口')
    return
  }
  savingSerial.value = true
  try {
    const data = await api<SerialSettingsResponse>('/api/settings/serial', 'POST', {
      port: serialPort.value,
      baud: serialBaud.value,
    })
    serialPort.value = data.serial_port
    serialBaud.value = data.serial_baud
    message.success('串口配置已保存')
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
  } finally {
    savingSerial.value = false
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

function applyLlmConfig(data: LlmConfigResponse): void {
  Object.assign(llmConfig, {
    provider: data.provider,
    model: data.model,
    baseUrl: data.base_url,
    apiKey: '',
    temperature: clampTemperature(data.temperature),
    maxTokens: data.max_tokens,
    systemPrompt: data.system_prompt,
    enabled: data.enabled,
  })
  apiKeySet.value = data.api_key_set
}

async function loadLlmConfig(): Promise<void> {
  try {
    let data = await api<LlmConfigResponse>('/api/llm/config')
    let migrated = false
    const raw = localStorage.getItem(STORAGE_KEY)
    if (!data.stored && raw) {
      try {
        const legacy = JSON.parse(raw) as Partial<LlmConfig>
        data = await api<LlmConfigResponse>('/api/llm/config', 'POST', {
          provider: legacy.provider ?? DEFAULT_CONFIG.provider,
          model: legacy.model ?? DEFAULT_CONFIG.model,
          base_url: legacy.baseUrl ?? DEFAULT_CONFIG.baseUrl,
          api_key: legacy.apiKey ?? '',
          temperature: legacy.temperature ?? DEFAULT_CONFIG.temperature,
          max_tokens: legacy.maxTokens ?? DEFAULT_CONFIG.maxTokens ?? 4096,
          system_prompt: legacy.systemPrompt ?? DEFAULT_CONFIG.systemPrompt,
          enabled: legacy.enabled ?? DEFAULT_CONFIG.enabled,
        })
        migrated = true
      } catch (err) {
        console.warn('迁移本地大模型配置失败', err)
      }
    }
    if (data.stored || migrated) {
      localStorage.removeItem(STORAGE_KEY)
    }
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
      temperature: llmConfig.temperature,
      max_tokens: llmConfig.maxTokens ?? 4096,
      system_prompt: llmConfig.systemPrompt,
      enabled: llmConfig.enabled,
    })
    applyLlmConfig(data)
    message.success('配置已保存到 SQLite')
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
  }
}

async function testConnection(): Promise<void> {
  if (!llmConfig.baseUrl.trim()) {
    message.warning('请填写 Base URL')
    return
  }
  if (llmConfig.provider !== 'ollama' && !llmConfig.apiKey.trim() && !apiKeySet.value) {
    message.warning('请填写 API Key')
    return
  }
  testing.value = true
  await new Promise((resolve) => window.setTimeout(resolve, 900))
  testing.value = false
  message.success('连接测试通过(模拟,未发起真实请求)')
}

function resetConfig(): void {
  modal.confirm({
    title: '恢复默认配置',
    content: '将清除 SQLite 中保存的大模型配置,确定继续?',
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
  await loadLlmConfig()
  await loadSerialSettings()
  await loadHeights(true)
  await loadVerticalSamples()
  await refreshPorts()
  await refreshStatus()
  statusTimer = setInterval(async () => {
    await refreshStatus()
    await loadHeights(false)
    await loadVerticalSamples()
  }, 1000)
})

onBeforeUnmount(() => {
  if (statusTimer) clearInterval(statusTimer)
})
</script>

<style scoped>
.settings-page { max-width: 1180px; }

.settings-layout {
  display: grid;
  grid-template-columns: 220px minmax(0, 1fr);
  gap: 16px;
  align-items: start;
}

.settings-sidebar {
  position: sticky;
  top: 80px;
  padding: 8px;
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
  grid-template-columns: minmax(0, 1fr) 200px;
  gap: 0 18px;
}

.serial-status { margin-top: 18px; }

.teaching-alert { margin-bottom: 16px; }
.height-status { margin-bottom: 16px; }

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
  gap: 0 18px;
}

.span-2 { grid-column: span 2; }

.slider-row {
  display: flex;
  align-items: center;
  gap: 16px;
}

.slider-row :deep(.ant-slider) {
  flex: 1;
  margin: 8px 0;
}

.slider-value { min-width: 44px; text-align: center; }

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
  .span-2 { grid-column: span 1; }
}
</style>
