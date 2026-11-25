<template>
  <AppHeader :connected="connected" status-text="智能体已就绪">
    <a-button danger type="primary" :disabled="!connected" @click="emergencyStop">
      软件急停
    </a-button>
  </AppHeader>

  <main class="page agent-page">
    <a-alert
      v-if="!connected"
      class="notice-alert"
      type="warning"
      show-icon
      message="机械臂尚未连接"
      description="请先到「设置」页面检查串口连接，连接成功后方可使用智能体驱动。"
    />

    <div class="agent-layout">
      <!-- 左栏：视觉画面与当前空间位姿 -->
      <div class="left-col">
        <!-- 实时相机画面卡片 -->
        <a-card :bordered="false" class="panel-card vision-card">
          <template #title>
            <span class="card-title">实时视觉感知</span>
            <a-tag :color="cameraOnline ? 'green' : 'default'">
              {{ cameraOnline ? '画面正常' : '视频流载入中' }}
            </a-tag>
          </template>
          <template #extra>
            <a-button size="small" @click="refreshCamera">刷新画面</a-button>
          </template>

          <div class="camera-stage">
            <img
              ref="cameraImg"
              class="camera-stream"
              :src="streamUrl"
              alt="机械臂视觉感知画面"
              @load="cameraOnline = true"
              @error="cameraOnline = false"
            >
            <div class="view-overlay">
              <span class="overlay-tag">单目俯视视点 (0°)</span>
            </div>
          </div>
        </a-card>

        <!-- 当前末端空间坐标与示教高度卡片 -->
        <a-card :bordered="false" class="panel-card pos-card">
          <template #title>
            <span class="card-title">末端工具中心 (TCP) 与示教高度</span>
            <a-tag color="cyan">第五轴固定 · 第四轴垂直补偿</a-tag>
          </template>

          <div class="coord-grid">
            <div class="coord-box">
              <span class="coord-label">X 轴 (前后)</span>
              <span class="coord-val">{{ cartesian.x }}<small> mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Y 轴 (左右)</span>
              <span class="coord-val">{{ cartesian.y }}<small> mm</small></span>
            </div>
            <div class="coord-box">
              <span class="coord-label">Z 轴 (垂直高度)</span>
              <span class="coord-val">{{ cartesian.z }}<small> mm</small></span>
            </div>
          </div>

          <!-- 示教高度指示与下降控制 -->
          <div class="cruise-height-bar">
            <div class="cruise-info">
              <span>巡航搜索高度: <strong>{{ cruiseHeightZ.toFixed(1) }} mm</strong></span>
              <span>抓取下探深度: <strong>{{ graspHeightZ.toFixed(1) }} mm</strong></span>
              <a-tag :color="atCruiseHeight ? 'green' : 'orange'">
                {{ atCruiseHeight ? '已就位巡航高度' : '未在巡航高度' }}
              </a-tag>
            </div>
            <a-button
              size="small"
              type="primary"
              ghost
              :loading="descendingCruise"
              @click="descendToCruise"
            >
              下降至巡航高度
            </a-button>
          </div>

          <div class="gripper-indicator">
            <span>末端夹爪状态：</span>
            <a-tag :color="gripperOpen ? 'blue' : 'orange'">
              {{ gripperOpen ? '张开中 (Open)' : '闭合抓取中 (Grip)' }}
            </a-tag>
          </div>
        </a-card>

        <!-- 纯两字原子点动控制板 -->
        <a-card :bordered="false" class="panel-card jog-card">
          <template #title>
            <span class="card-title">纯 2 字原子点动微调</span>
          </template>
          <template #extra>
            <a-radio-group v-model:value="stepDistance" size="small">
              <a-radio-button :value="10">10mm</a-radio-button>
              <a-radio-button :value="20">20mm</a-radio-button>
              <a-radio-button :value="30">30mm</a-radio-button>
            </a-radio-group>
          </template>

          <div class="jog-grid">
            <div class="jog-section">
              <span class="jog-section-title">平面两点对齐</span>
              <div class="jog-dpad">
                <div class="dpad-row">
                  <a-button :loading="jogging" @click="manualMove('向前')">向前 ↑</a-button>
                </div>
                <div class="dpad-row dpad-middle">
                  <a-button :loading="jogging" @click="manualMove('向左')">← 向左</a-button>
                  <a-button :loading="jogging" @click="manualMove('向右')">向右 →</a-button>
                </div>
                <div class="dpad-row">
                  <a-button :loading="jogging" @click="manualMove('向后')">向后 ↓</a-button>
                </div>
              </div>
            </div>

            <div class="jog-section">
              <span class="jog-section-title">下探与闭爪抓取</span>
              <div class="jog-vertical">
                <a-button block type="dashed" :loading="jogging" @click="manualMove('下探')">
                  下探 ▼ (张爪降至抓取深度)
                </a-button>
                <div class="gripper-buttons">
                  <a-button type="primary" :loading="jogging" @click="manualMove('闭爪')">闭爪抓紧</a-button>
                  <a-button :loading="jogging" @click="manualMove('抬起')">抬起拿取 ▲</a-button>
                </div>
                <a-button block size="small" :loading="jogging" @click="manualMove('张爪')">
                  张爪释放
                </a-button>
              </div>
            </div>
          </div>
        </a-card>
      </div>

      <!-- 右栏：大模型多模态自主闭环决策 -->
      <div class="right-col">
        <!-- 指令输入与决策触发 -->
        <a-card :bordered="false" class="panel-card agent-control-card">
          <template #title>
            <span class="card-title">大模型纯大脑决策 (无计算 · 纯2字指令)</span>
            <a-tag v-if="inferring" color="processing">模型思考推理中...</a-tag>
          </template>

          <!-- 推荐快捷指令标签 -->
          <div class="preset-chips">
            <span class="chip-label">快捷指令推荐：</span>
            <a-tag class="chip" color="blue" @click="setInstruction('观察画面，对齐网球并在重合后抓取抬起')">
              抓取网球全流程
            </a-tag>
            <a-tag class="chip" color="cyan" @click="setInstruction('向前向右微调对齐网球')">
              微调对齐两点
            </a-tag>
            <a-tag class="chip" color="purple" @click="setInstruction('两点已重合，下探并闭爪抓紧网球')">
              下探并闭爪
            </a-tag>
            <a-tag class="chip" @click="setInstruction('垂直向上抬起拿取')">
              抬起网球
            </a-tag>
          </div>

          <a-form layout="vertical">
            <a-form-item label="自然语言任务指令">
              <a-textarea
                v-model:value="instruction"
                :rows="3"
                placeholder="例如：观察画面，将夹爪点B与物品点A在平面上重合，然后下探闭爪抬起"
              />
            </a-form-item>

            <div class="agent-actions-row">
              <a-checkbox v-model:checked="autoExecute">
                推理后立即自动执行生成的动作序列
              </a-checkbox>

              <a-space :size="12">
                <a-button
                  type="primary"
                  size="large"
                  :loading="inferring"
                  :disabled="!instruction.trim() || !connected"
                  @click="runAgentInference"
                >
                  <template #icon><ThunderboltOutlined /></template>
                  视觉推理与执行
                </a-button>
              </a-space>
            </div>
          </a-form>
        </a-card>

        <!-- 二维平面两点对齐状态卡片 -->
        <a-card v-if="lastPlan.thought || lastPlan.target_point" :bordered="false" class="panel-card align-card">
          <template #title>
            <span class="card-title">二维平面两点对齐状态</span>
            <a-tag :color="lastPlan.coincided ? 'success' : 'processing'">
              {{ lastPlan.coincided ? '两点已重合 (下探条件成立)' : '尚未重合 (平面对齐中)' }}
            </a-tag>
          </template>

          <div class="points-grid">
            <div class="point-box point-a">
              <span class="point-tag">点 A (目标物品)</span>
              <span class="point-val">{{ lastPlan.target_point || lastPlan.target_object || '未识别' }}</span>
            </div>
            <div class="point-vs">⟷</div>
            <div class="point-box point-b">
              <span class="point-tag">点 B (夹爪中心投影)</span>
              <span class="point-val">{{ lastPlan.gripper_point || '俯视夹爪中心' }}</span>
            </div>
          </div>
        </a-card>

        <!-- 大模型视觉思考与空间观察 -->
        <a-card v-if="lastPlan.thought" :bordered="false" class="panel-card thought-card">
          <template #title>
            <span class="card-title">大模型纯大脑思考决策</span>
            <span v-if="lastPlan.latency_ms" class="latency-tag">耗时: {{ lastPlan.latency_ms }} ms</span>
          </template>

          <div class="thought-content">
            {{ lastPlan.thought }}
          </div>
        </a-card>

        <!-- 生成的动作指令序列卡片 -->
        <a-card v-if="normalizedCommands.length" :bordered="false" class="panel-card commands-card">
          <template #title>
            <span class="card-title">下发的纯 2 字动作序列</span>
            <a-tag color="green">共 {{ normalizedCommands.length }} 步</a-tag>
          </template>

          <div class="command-flow">
            <div
              v-for="(cmd, i) in normalizedCommands"
              :key="i"
              class="command-item"
            >
              <div class="cmd-badge">{{ i + 1 }}</div>
              <div class="cmd-info">
                <span class="cmd-name">{{ cmd.action }}</span>
                <span class="cmd-val">{{ cmd.desc }}</span>
              </div>
            </div>
          </div>

          <!-- 执行日志记录 -->
          <div v-if="lastPlan.execution_log && lastPlan.execution_log.length" class="exec-log-section">
            <a-divider orientation="left">执行反馈详情</a-divider>
            <a-timeline>
              <a-timeline-item
                v-for="log in lastPlan.execution_log"
                :key="log.step"
                :color="log.status === 'success' ? 'green' : 'red'"
              >
                <div class="timeline-entry">
                  <strong>第 {{ log.step }} 步：{{ log.desc }}</strong>
                  <span v-if="log.xyz" class="coord-trace">
                    -> TCP到达: X={{ log.xyz.x }}, Y={{ log.xyz.y }}, Z={{ log.xyz.z }}
                  </span>
                </div>
              </a-timeline-item>
            </a-timeline>
          </div>
        </a-card>
      </div>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  Alert as AAlert,
  App as AntApp,
  Button as AButton,
  Card as ACard,
  Checkbox as ACheckbox,
  Divider as ADivider,
  Form as AForm,
  FormItem as AFormItem,
  RadioGroup as ARadioGroup,
  RadioButton as ARadioButton,
  Space as ASpace,
  Tag as ATag,
  Textarea as ATextarea,
  Timeline as ATimeline,
  TimelineItem as ATimelineItem,
} from 'ant-design-vue'
import { ThunderboltOutlined } from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type {
  AgentInferResponse,
  AgentStateResponse,
  ManualCommandResponse,
  StatusResponse,
} from '../types'

const { message } = AntApp.useApp()

const connected = ref(false)
const cameraOnline = ref(true)
const streamUrl = ref('/api/camera/stream?rotate=0')
const cartesian = ref({ x: 0, y: 0, z: 0 })
const gripperOpen = ref(true)
const stepDistance = ref(20)
const jogging = ref(false)
const inferring = ref(false)
const autoExecute = ref(true)
const instruction = ref('观察画面，将夹爪点B与网球点A在平面上重合，然后下探闭爪抬起')

const cruiseHeightZ = ref<number>(65.0)
const graspHeightZ = ref<number>(5.0)
const atCruiseHeight = ref<boolean>(false)
const descendingCruise = ref<boolean>(false)

const lastPlan = ref<Partial<AgentInferResponse>>({
  thought: '',
  target_point: '',
  gripper_point: '',
  coincided: false,
  commands: [],
  execution_log: [],
  latency_ms: 0,
})

const normalizedCommands = computed(() => {
  const raw = lastPlan.value.commands || []
  return raw.map((item) => {
    if (typeof item === 'string') {
      const descMap: Record<string, string> = {
        向前: '平面向前靠近',
        向后: '平面向后微调',
        向左: '平面向左微调',
        向右: '平面向右微调',
        下探: '张爪垂直下探至抓取深度',
        闭爪: '闭合夹爪紧握物品',
        抬起: '垂直向上抬起拿取',
        张爪: '张开末端夹爪',
        完成: '任务已顺利完成',
      }
      return { action: item, desc: descMap[item] || '原子操作' }
    }
    return { action: item.action, desc: item.value_mm ? `${item.value_mm} mm` : '原子操作' }
  })
})

let pollTimer: ReturnType<typeof setInterval> | null = null

function refreshCamera(): void {
  streamUrl.value = `/api/camera/stream?rotate=0&t=${Date.now()}`
}

function setInstruction(text: string): void {
  instruction.value = text
}

async function fetchState(): Promise<void> {
  try {
    const statusData = await api<StatusResponse>('/api/status')
    connected.value = statusData.connected

    if (connected.value) {
      const stateData = await api<AgentStateResponse>('/api/agent/state')
      cartesian.value = stateData.cartesian
      gripperOpen.value = stateData.gripper_open
      if (stateData.cruise_height_z !== undefined) cruiseHeightZ.value = stateData.cruise_height_z
      if (stateData.grasp_height_z !== undefined) graspHeightZ.value = stateData.grasp_height_z
      atCruiseHeight.value = Boolean(stateData.at_cruise_height)
    }
  } catch (err) {
    // Silent polling failure handling
  }
}

async function descendToCruise(): Promise<void> {
  descendingCruise.value = true
  try {
    const res = await api<{ ok: boolean; new_xyz: { x: number; y: number; z: number } }>(
      '/api/agent/cruise_descend',
      'POST'
    )
    if (res.ok) {
      message.success(`机械臂已平稳下降至示教巡航高度 (Z=${res.new_xyz.z.toFixed(1)} mm)`)
      await fetchState()
    }
  } catch (err) {
    message.error(`下降至巡航高度失败: ${errorMessage(err)}`)
  } finally {
    descendingCruise.value = false
  }
}

async function manualMove(action: string): Promise<void> {
  if (jogging.value || inferring.value) return
  jogging.value = true
  try {
    const val = action.includes('爪') || action === '下探' || action === '抬起' ? 0 : stepDistance.value
    const res = await api<ManualCommandResponse>('/api/agent/manual_command', 'POST', {
      action,
      value_mm: val,
    })
    message.success(res.description)
    cartesian.value = res.after
    if (action.includes('张爪') || action.includes('松爪') || action === '下探') gripperOpen.value = true
    if (action.includes('闭爪') || action.includes('抓爪') || action === '抬起') gripperOpen.value = false
  } catch (err) {
    message.error(`单步移动失败: ${errorMessage(err)}`)
  } finally {
    jogging.value = false
    await fetchState()
  }
}

async function emergencyStop(): Promise<void> {
  try {
    await api('/api/agent/stop', 'POST')
    message.warning('已向机械臂下发急停中断指令！')
  } catch (err) {
    message.error(`急停失败: ${errorMessage(err)}`)
  }
}

async function runAgentInference(): Promise<void> {
  if (inferring.value) return
  inferring.value = true
  try {
    message.loading({ content: '大模型正在观察二维平面两点方位并下发2字指令...', key: 'agent_run' })
    const res = await api<AgentInferResponse>('/api/agent/infer_and_execute', 'POST', {
      instruction: instruction.value.trim(),
      auto_execute: autoExecute.value,
    })
    lastPlan.value = res
    if (res.executed) {
      message.success({ content: `抓取任务执行完成！共下发 ${res.commands.length} 步 2 字指令。`, key: 'agent_run' })
    } else {
      message.info({ content: '大模型已完成 2 字指令规划，等待执行。', key: 'agent_run' })
    }
    await fetchState()
  } catch (err) {
    message.error({ content: `智能体执行失败: ${errorMessage(err)}`, key: 'agent_run' })
  } finally {
    inferring.value = false
  }
}

onMounted(async () => {
  await fetchState()
  pollTimer = setInterval(fetchState, 1000)
})

onBeforeUnmount(() => {
  if (pollTimer) clearInterval(pollTimer)
})
</script>

<style scoped>
.agent-page {
  max-width: 1380px;
  margin: 0 auto;
  padding: 16px 24px;
}

.notice-alert {
  margin-bottom: 16px;
}

.agent-layout {
  display: grid;
  grid-template-columns: 500px minmax(0, 1fr);
  gap: 20px;
}

.panel-card {
  margin-bottom: 16px;
  border-radius: 8px;
  box-shadow: 0 1px 4px rgba(0, 0, 0, 0.05);
}

.card-title {
  font-weight: 600;
  font-size: 15px;
}

.camera-stage {
  position: relative;
  background: #000;
  border-radius: 6px;
  overflow: hidden;
  height: 340px;
  display: flex;
  align-items: center;
  justify-content: center;
}

.camera-stream {
  width: 100%;
  height: 100%;
  object-fit: contain;
}

.view-overlay {
  position: absolute;
  bottom: 8px;
  right: 8px;
}

.overlay-tag {
  background: rgba(0, 0, 0, 0.6);
  color: #fff;
  padding: 2px 8px;
  border-radius: 4px;
  font-size: 12px;
}

.coord-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 12px;
  margin-bottom: 12px;
}

.coord-box {
  background: #f7f9fa;
  border: 1px solid #edf2f5;
  border-radius: 6px;
  padding: 10px 12px;
  text-align: center;
}

.coord-label {
  display: block;
  font-size: 12px;
  color: #7a889b;
  margin-bottom: 4px;
}

.coord-val {
  font-size: 20px;
  font-weight: 700;
  color: #1a2233;
}

.coord-val small {
  font-size: 12px;
  color: #8c9ba5;
  font-weight: normal;
}

.cruise-height-bar {
  display: flex;
  justify-content: space-between;
  align-items: center;
  background: #f0f7ff;
  border: 1px solid #d6e4ff;
  border-radius: 6px;
  padding: 8px 12px;
  margin-bottom: 12px;
  font-size: 12px;
}

.cruise-info {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 10px;
  color: #1d39c4;
}

.gripper-indicator {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  font-size: 13px;
  color: #555;
}

.jog-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 16px;
}

.jog-section-title {
  display: block;
  font-size: 12px;
  font-weight: 600;
  color: #64748b;
  margin-bottom: 10px;
  text-align: center;
}

.jog-dpad {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 6px;
}

.dpad-row {
  display: flex;
  gap: 8px;
}

.jog-vertical {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.gripper-buttons {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.preset-chips {
  margin-bottom: 14px;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
}

.chip-label {
  font-size: 12px;
  color: #64748b;
}

.chip {
  cursor: pointer;
  user-select: none;
  transition: transform 0.15s ease;
}

.chip:hover {
  transform: translateY(-1px);
}

.agent-actions-row {
  display: flex;
  justify-content: space-between;
  align-items: center;
  margin-top: 8px;
}

.latency-tag {
  font-size: 12px;
  color: #8c9ba5;
  margin-left: 8px;
}

.align-card {
  border: 1px solid #b7eb8f;
  background: #f6ffed;
}

.points-grid {
  display: flex;
  align-items: center;
  justify-content: space-around;
  padding: 8px 0;
}

.point-box {
  background: #fff;
  border-radius: 6px;
  padding: 10px 16px;
  border: 1px solid #d9d9d9;
  text-align: center;
  min-width: 160px;
}

.point-tag {
  display: block;
  font-size: 12px;
  color: #8c8c8c;
  margin-bottom: 4px;
}

.point-val {
  font-size: 15px;
  font-weight: 600;
  color: #262626;
}

.point-vs {
  font-size: 20px;
  font-weight: 700;
  color: #52c41a;
}

.thought-content {
  background: #f8fafc;
  border-left: 4px solid #1677ff;
  padding: 12px 16px;
  border-radius: 4px;
  line-height: 1.6;
  color: #334155;
  white-space: pre-wrap;
}

.command-flow {
  display: flex;
  flex-wrap: wrap;
  gap: 12px;
  margin-bottom: 16px;
}

.command-item {
  background: #f0f7ff;
  border: 1px solid #bae0ff;
  border-radius: 6px;
  padding: 8px 14px;
  display: flex;
  align-items: center;
  gap: 10px;
}

.cmd-badge {
  background: #1677ff;
  color: #fff;
  width: 22px;
  height: 22px;
  border-radius: 50%;
  display: flex;
  align-items: center;
  justify-content: center;
  font-size: 12px;
  font-weight: 700;
}

.cmd-name {
  font-weight: 600;
  color: #0958d9;
  display: block;
}

.cmd-val {
  font-size: 12px;
  color: #595959;
}

.exec-log-section {
  margin-top: 16px;
}

.timeline-entry {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.coord-trace {
  font-size: 12px;
  color: #8c8c8c;
}
</style>
