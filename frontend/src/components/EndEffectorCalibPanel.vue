<template>
  <div class="ee-wizard">
    <a-card v-if="!isEeLocked" :bordered="false" size="small" class="step-card">
      <a-steps :current="activeStep" size="small" class="clickable-steps" @change="onStepChange">
        <a-step title="夹爪行程标定" :status="stepStatus(0)" />
        <a-step title="多姿态定点采点" :status="stepStatus(1)" />
        <a-step title="TCP 确认与完成" :status="stepStatus(2)" />
      </a-steps>
    </a-card>

    <!-- 标定结束锁定只读视图（不可回看/点击流程） -->
    <a-card v-if="isEeLocked" :bordered="false" size="small" class="panel-card">
      <template #title>
        <div class="head-row">
          <span class="card-title">末端标定已完成</span>
          <span class="done-badge">已生效</span>
          <span v-if="calib.updated_at" class="live-meta">{{ calib.updated_at }}</span>
        </div>
      </template>
      <template #extra>
        <span class="hold-pill" :class="{ active: robot.gripper_holding }">
          {{ robot.connected ? (robot.gripper_holding ? '已夹持' : '未夹持') : '未连接' }}
        </span>
      </template>

      <div class="gauge-wrap">
        <div class="gauge-track">
          <div
            class="gauge-hold-band"
            :style="{ left: `${holdBandLeftPct}%`, width: `${holdBandWidthPct}%` }"
          />
          <div
            v-if="robot.gripper_tick != null"
            class="gauge-pointer"
            :style="{ left: `${livePointerPct}%` }"
          />
        </div>
        <div class="gauge-labels">
          <span>空闭 {{ calib.close_tick }} tick</span>
          <span class="gauge-hold-text">持物区间 {{ calib.hold_min_tick }} ~ {{ calib.hold_max_tick }} tick</span>
          <span>张开 {{ calib.open_tick }} tick</span>
        </div>
      </div>

      <div class="result-grid two">
        <div class="res-box">
          <span class="res-k">指尖长度 |Z|</span>
          <span class="res-v">{{ Math.abs(calib.tip_z_mm).toFixed(1) }} mm</span>
        </div>
        <div class="res-box">
          <span class="res-k">TCP 拟合误差</span>
          <span class="res-v" :class="{ good: (calib.tcp_fit_error_mm ?? 99) < 2.5 }">
            {{ calib.tcp_fit_error_mm != null ? `${calib.tcp_fit_error_mm} mm` : '已锁定' }}
          </span>
        </div>
      </div>

      <div class="locked-footer">
        <div class="locked-note">
          标定已结束并锁定生效；如需重新标定，请点击左下角「恢复默认」。
        </div>
        <a-button type="primary" size="small" @click="emit('go-handeye')">
          下一步：前往手眼标定
        </a-button>
      </div>
    </a-card>

    <!-- 第 1 步：夹爪行程与持物阈值 -->
    <a-card v-else-if="activeStep === 0" :bordered="false" size="small" class="panel-card">
      <template #title>
        <div class="head-row">
          <span class="card-title">夹爪行程与持物阈值</span>
          <span v-if="robot.gripper_tick != null" class="live-meta">
            实时 {{ robot.gripper_tick }} tick · {{ robot.gripper_pct ?? 0 }}%
          </span>
        </div>
      </template>
      <template #extra>
        <span class="hold-pill" :class="{ active: robot.gripper_holding }">
          {{ robot.connected ? (robot.gripper_holding ? '已夹持' : '未夹持') : '未连接' }}
        </span>
      </template>

      <div class="gauge-wrap">
        <div class="gauge-track">
          <div
            class="gauge-hold-band"
            :style="{ left: `${holdBandLeftPct}%`, width: `${holdBandWidthPct}%` }"
          />
          <div
            v-if="robot.gripper_tick != null"
            class="gauge-pointer"
            :style="{ left: `${livePointerPct}%` }"
          />
        </div>
        <div class="gauge-labels">
          <span>空闭 {{ calib.close_tick }} tick</span>
          <span class="gauge-hold-text">持物区间 {{ calib.hold_min_tick }} ~ {{ calib.hold_max_tick }} tick</span>
          <span>张开 {{ calib.open_tick }} tick</span>
        </div>
      </div>

      <!-- 流程 A：依次采集夹爪关键位 -->
      <div class="flow-section">
        <div class="flow-sec-head">
          <span class="flow-badge">流程 A</span>
          <span class="flow-sec-title">实机采集行程刻度</span>
          <span class="flow-sec-hint">建议开启顶部「示教模式」手掰夹爪依次记录</span>
        </div>

        <div class="capture-cards">
          <div class="capture-card">
            <div class="cap-top">
              <span class="cap-step">1</span>
              <span class="cap-title">最大张开位</span>
              <span class="cap-val">{{ calib.open_tick }} <small>tick</small></span>
            </div>
            <p class="cap-desc">将夹爪掰至最大张开状态</p>
            <a-button
              block
              :disabled="!robot.connected"
              :loading="busy === 'rec_open'"
              @click="recordGripper('open')"
            >
              记录张开位
            </a-button>
          </div>

          <div class="capture-card">
            <div class="cap-top">
              <span class="cap-step">2</span>
              <span class="cap-title">完全空闭位</span>
              <span class="cap-val">{{ calib.close_tick }} <small>tick</small></span>
            </div>
            <p class="cap-desc">将空爪闭合至指尖轻触即可，记录当前位置</p>
            <a-button
              block
              :disabled="!robot.connected"
              :loading="busy === 'rec_close'"
              @click="recordGripper('close')"
            >
              记录空闭位
            </a-button>
          </div>

          <div class="capture-card">
            <div class="cap-top">
              <span class="cap-step">3</span>
              <span class="cap-title">夹持样本 <em class="opt-tag">可选</em></span>
              <span class="cap-val">{{ calib.hold_min_tick }}~{{ calib.hold_max_tick }}</span>
            </div>
            <p class="cap-desc">夹住测试物后记录以精调阈值</p>
            <a-button
              block
              :disabled="!robot.connected"
              :loading="busy === 'rec_hold'"
              @click="recordGripper('hold_sample')"
            >
              记录夹持样本
            </a-button>
          </div>
        </div>
      </div>

      <!-- 流程 B：退出示教后实机验证 -->
      <div class="verify-strip">
        <div class="verify-info">
          <span class="flow-badge neutral">流程 B</span>
          <span class="flow-sec-title">开合验证</span>
          <span class="flow-sec-hint">
            {{ robot.teach_mode ? '请先关闭顶部「示教模式」后再测试驱动' : '驱动夹爪确认张开与闭合行程准确' }}
          </span>
        </div>
        <div class="verify-btns">
          <a-button
            size="small"
            :disabled="!robot.connected || robot.teach_mode"
            :loading="busy === 'test_open'"
            @click="testGripper(true)"
          >
            <template #icon><ArrowsAltOutlined /></template>
            张开
          </a-button>
          <a-button
            size="small"
            type="primary"
            :disabled="!robot.connected || robot.teach_mode"
            :loading="busy === 'test_close'"
            @click="testGripper(false)"
          >
            <template #icon><ShrinkOutlined /></template>
            闭合
          </a-button>
        </div>
      </div>

      <div class="manual-toggle-row">
        <a-button size="small" type="link" @click="showManualGripper = !showManualGripper">
          {{ showManualGripper ? '收起参数微调' : '手动微调行程与持物刻度' }}
        </a-button>
      </div>

      <div v-if="showManualGripper" class="manual-box">
        <div class="num-grid four">
          <label class="num-item">
            <span>张开 (open)</span>
            <a-input-number v-model:value="form.open_tick" :min="0" :max="4095" size="small" class="num-input" @change="formDirty = true" />
          </label>
          <label class="num-item">
            <span>空闭 (close)</span>
            <a-input-number v-model:value="form.close_tick" :min="0" :max="4095" size="small" class="num-input" @change="formDirty = true" />
          </label>
          <label class="num-item">
            <span>持物下限</span>
            <a-input-number v-model:value="form.hold_min_tick" :min="0" :max="4095" size="small" class="num-input" @change="formDirty = true" />
          </label>
          <label class="num-item">
            <span>持物上限</span>
            <a-input-number v-model:value="form.hold_max_tick" :min="0" :max="4095" size="small" class="num-input" @change="formDirty = true" />
          </label>
        </div>
        <div class="manual-box-actions">
          <a-button size="small" type="primary" :loading="busy === 'save_gripper'" @click="saveGripperParams">
            保存手动刻度
          </a-button>
        </div>
      </div>

      <div class="wizard-footer end">
        <a-button type="primary" @click="goStep(1)">
          下一步：多姿态定点采点
        </a-button>
      </div>
    </a-card>

    <!-- 第 2 步：3D 示范姿态 + T1~T4 采点 -->
    <div v-else-if="activeStep === 1" class="tcp-step-layout">
      <a-card :bordered="false" size="small" class="panel-card">
        <template #title>
          <div class="head-row">
            <span class="card-title">3D 示范姿态</span>
            <span class="live-meta">{{ activeDemoSlot }} · {{ SLOT_GUIDES[activeDemoSlot] }}</span>
          </div>
        </template>
        <template #extra>
          <a-radio-group v-model:value="previewMode" size="small">
            <a-radio-button value="demo">3D示范</a-radio-button>
            <a-radio-button value="live">当前真机</a-radio-button>
          </a-radio-group>
        </template>

        <div class="demo-stage-bar">
          <a-radio-group v-model:value="activeDemoSlot" size="small">
            <a-radio-button v-for="slot in TCP_SLOTS" :key="slot" :value="slot">
              {{ slot }} {{ SLOT_HINTS[slot] }}
            </a-radio-button>
          </a-radio-group>
        </div>

        <div class="demo-viewport">
          <RobotViewer
            :ticks="viewerTicks"
            :calibration="viewerCalibration"
            :show-grid="true"
            :show-axes="false"
            :target-marker="previewMode === 'demo' ? DEMO_MARKER : null"
          />
          <div class="demo-caption">
            <strong>{{ activeDemoSlot }} {{ SLOT_HINTS[activeDemoSlot] }}</strong>
            <span>{{ SLOT_GUIDES[activeDemoSlot] }}</span>
          </div>
        </div>
      </a-card>

      <a-card :bordered="false" size="small" class="panel-card">
        <template #title>
          <div class="head-row">
            <span class="card-title">录入 4 组定点姿态</span>
            <span v-if="robot.pose" class="live-meta">
              Pitch {{ robot.pose.pitch_deg }}° · Roll {{ robot.pose.roll_deg }}°
            </span>
          </div>
        </template>
        <template #extra>
          <a-button
            size="small"
            type="text"
            danger
            :disabled="recordedSampleCount === 0"
            :loading="busy === 'clear_samples'"
            @click="clearTcpSamples"
          >
            <template #icon><DeleteOutlined /></template>
            清空
          </a-button>
        </template>

        <div class="flow-guide">
          开启示教模式，让闭合爪尖始终顶住桌面同一固定点，依次摆出 4 种姿态并点击录入（至少 3 组即可解算）。
        </div>

        <div class="sample-list">
          <div v-for="slot in TCP_SLOTS" :key="slot" class="sample-row">
            <div class="sample-id" @click="selectDemoSlot(slot)">
              <span class="sample-dot" :class="{ ok: Boolean(calib.tcp_samples[slot]) }" />
              <strong>{{ slot }}</strong>
              <span class="sample-hint">{{ SLOT_HINTS[slot] }}</span>
            </div>
            <div class="sample-vals" @click="selectDemoSlot(slot)">
              <template v-if="calib.tcp_samples[slot]">
                <span class="sample-val ok">
                  Pitch {{ calib.tcp_samples[slot]!.pitch_deg }}° · Roll {{ calib.tcp_samples[slot]!.roll_deg }}°
                  <em
                    v-if="calib.tcp_samples[slot]!.error_mm != null"
                    class="sample-err-tag"
                    :class="{ warn: (calib.tcp_samples[slot]!.error_mm ?? 0) > 4.0 }"
                  >
                    误差 {{ calib.tcp_samples[slot]!.error_mm }}mm
                  </em>
                </span>
              </template>
              <span v-else class="sample-val">待录姿态</span>
            </div>
            <a-space :size="6">
              <a-button
                size="small"
                :type="previewMode === 'demo' && activeDemoSlot === slot ? 'primary' : 'default'"
                @click="selectDemoSlot(slot)"
              >
                <template #icon><EyeOutlined /></template>
                预览
              </a-button>
              <a-button
                size="small"
                type="primary"
                :disabled="!robot.connected"
                :loading="busy === `tcp_${slot}`"
                @click="recordTcpSample(slot)"
              >
                <template #icon><PushpinOutlined /></template>
                录入
              </a-button>
            </a-space>
          </div>
        </div>

        <div class="wizard-footer stacked">
          <div class="wizard-footer-row">
            <a-button @click="goStep(0)">上一步</a-button>
            <a-button
              type="primary"
              :disabled="recordedSampleCount < 3"
              :loading="busy === 'solve_tcp'"
              @click="solveTcpAndNext"
            >
              解算并下一步
            </a-button>
          </div>
        </div>
      </a-card>
    </div>

    <!-- 第 3 步：TCP 参数确认、微调与完成 -->
    <a-card v-else :bordered="false" size="small" class="panel-card">
      <template #title>
        <div class="head-row">
          <span class="card-title">末端指尖偏置 (TCP) 确认</span>
          <span v-if="robot.pose" class="live-meta">
            当前爪尖 ({{ robot.pose.x_mm }}, {{ robot.pose.y_mm }}, {{ robot.pose.z_mm }}) mm
          </span>
        </div>
      </template>

      <div class="result-grid three">
        <div class="res-box">
          <span class="res-k">指尖长度 |Z|</span>
          <span class="res-v">{{ Math.abs(calib.tip_z_mm).toFixed(1) }} mm</span>
        </div>
        <div class="res-box">
          <span class="res-k">定点拟合残差</span>
          <span class="res-v" :class="{ good: (calib.tcp_fit_error_mm ?? 99) < 2.5 }">
            {{ calib.tcp_fit_error_mm != null ? `${calib.tcp_fit_error_mm} mm` : '未解算' }}
          </span>
        </div>
        <div class="res-box">
          <span class="res-k">夹爪持物区间</span>
          <span class="res-v">{{ calib.hold_min_tick }} ~ {{ calib.hold_max_tick }} tick</span>
        </div>
      </div>

      <div v-if="!calib.gripper_calibrated" class="ee-warn-strip">
        <span>尚未完成第 1 步「夹爪行程标定」，直接锁定会沿用出厂默认空闭刻度（{{ defaults.close_tick }}），可能导致空爪误判持物。</span>
        <a-button size="small" type="link" @click="goStep(0)">返回第 1 步</a-button>
      </div>
      <div v-else-if="(calib.tcp_fit_error_mm ?? 0) > 3.0" class="ee-warn-strip">
        <span>
          当前 TCP 拟合残差偏大（{{ calib.tcp_fit_error_mm }} mm > 3.0 mm）{{ worstTcpSlotLabel }}，建议返回重采该姿态以提升手眼标定精度。
        </span>
        <a-button size="small" type="link" @click="goStep(1)">返回重采</a-button>
      </div>

      <div class="manual-toggle-row">
        <a-button size="small" type="link" @click="showManualTcp = !showManualTcp">
          {{ showManualTcp ? '收起参数微调' : '手动微调 TCP 偏置坐标' }}
        </a-button>
      </div>

      <div v-if="showManualTcp" class="manual-box">
        <div class="num-grid three">
          <label class="num-item">
            <span>偏心 ΔX (mm)</span>
            <a-input-number v-model:value="form.tip_x_mm" :min="-80" :max="80" :step="0.5" size="small" class="num-input" @change="formDirty = true" />
          </label>
          <label class="num-item">
            <span>偏心 ΔY (mm)</span>
            <a-input-number v-model:value="form.tip_y_mm" :min="-80" :max="80" :step="0.5" size="small" class="num-input" @change="formDirty = true" />
          </label>
          <label class="num-item">
            <span>指尖 Z (mm)</span>
            <a-input-number v-model:value="form.tip_z_mm" :min="-200" :max="-20" :step="0.5" size="small" class="num-input" @change="formDirty = true" />
          </label>
        </div>
        <div class="manual-box-actions">
          <a-button size="small" type="primary" :loading="busy === 'save_tcp'" @click="saveTcpParams">
            保存 TCP 坐标
          </a-button>
        </div>
      </div>

      <div class="wizard-footer">
        <a-space :size="8">
          <a-button @click="goStep(1)">上一步：重采姿态</a-button>
          <a-button :loading="busy === 'reset_tcp'" @click="restoreDefaultTcp">
            恢复原厂指尖 ({{ defaults.tip_z_mm }}mm)
          </a-button>
        </a-space>
        <a-button type="primary" :loading="busy === 'finalize'" @click="finalizeEndEffector">
          完成并锁定标定
        </a-button>
      </div>
    </a-card>
  </div>
</template>

<script setup lang="ts">
import { computed, defineAsyncComponent, onBeforeUnmount, onDeactivated, onMounted, reactive, ref, watch } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Card as ACard,
  InputNumber as AInputNumber,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Space as ASpace,
  Step as AStep,
  Steps as ASteps,
} from 'ant-design-vue'
import {
  ArrowsAltOutlined,
  DeleteOutlined,
  EyeOutlined,
  PushpinOutlined,
  ShrinkOutlined,
} from '@ant-design/icons-vue'
const RobotViewer = defineAsyncComponent(() => import('./RobotViewer.vue'))
import { api, errorMessage } from '../api'
import { defaultArmViewCalibration, normalizeArmViewCalibration } from '../utils/armCalibration'
import type { ArmViewCalibration } from '../utils/armCalibration'
import { useTeachMode } from '../composables/useTeachMode'
import { useSmartPoll } from '../composables/useSmartPoll'
import type { EndEffectorCalibrationData, EndEffectorStateResponse } from '../types'

type TcpSlot = 'T1' | 'T2' | 'T3' | 'T4'
const TCP_SLOTS: TcpSlot[] = ['T1', 'T2', 'T3', 'T4']
const SLOT_HINTS: Record<TcpSlot, string> = {
  T1: '垂直正面',
  T2: '腕翻侧转',
  T3: '腕翻反面',
  T4: '倾斜姿态',
}
const SLOT_GUIDES: Record<TcpSlot, string> = {
  T1: '闭合爪尖竖直向下顶住红点（固定爪在左、活动爪在右，两爪左右平齐正对前方）',
  T2: '爪尖不离红点，只把第5轴拧约90°（两爪转为前后向）',
  T3: '爪尖不离红点，继续把第5轴拧至约150°~180°（接近反面翻转即可，勿硬顶限位）',
  T4: '回到正面姿态（固定爪在左、活动爪在右），爪尖不离红点，手腕明显前倾斜顶住',
}
// 四组经逆解验证的固定标准示范刻度：以垂直正面（roll=0°，固定爪在左、活动爪在右）为 T1 基准，闭合爪尖均精准落在同一桌面红点 (240, 0, 12)mm
const DEMO_MARKER: [number, number, number] = [0.24, 0.0, 0.012]
const DEMO_POSE_TICKS: Record<TcpSlot, Record<string, number>> = {
  T1: { 1: 2073, 2: 2154, 3: 2225, 4: 2789, 5: 2048, 6: 1450 },
  T2: { 1: 2048, 2: 2197, 3: 2165, 4: 2806, 5: 3072, 6: 1450 },
  T3: { 1: 2024, 2: 2170, 3: 2203, 4: 2795, 5: 3868, 6: 1450 },
  T4: { 1: 2073, 2: 1757, 3: 2826, 4: 2186, 5: 2048, 6: 1450 },
}

const emit = defineEmits<{
  (e: 'status-change', payload: {
    connected: boolean
    calibrated: boolean
    finalized?: boolean
    updated_at?: string | null
  }): void
  (e: 'go-handeye'): void
}>()

const { message, modal } = AntApp.useApp()
const { setTeachModeLocal } = useTeachMode()

const showManualGripper = ref(false)
const showManualTcp = ref(false)
const activeStep = ref(0)
const previewMode = ref<'demo' | 'live'>('demo')
const activeDemoSlot = ref<TcpSlot>('T1')
const demoAnimTicks = ref<Record<string, number>>({ ...DEMO_POSE_TICKS.T1 })
const liveArmCalib = ref<ArmViewCalibration>(defaultArmViewCalibration())
const demoArmCalib = defaultArmViewCalibration()
const busy = ref<string | null>(null)
const formDirty = ref(false)
let animRaf = 0

const calib = reactive<EndEffectorCalibrationData>({
  calibrated: false,
  finalized: false,
  gripper_calibrated: false,
  tcp_calibrated: false,
  open_tick: 2850,
  close_tick: 1450,
  hold_min_tick: 1535,
  hold_max_tick: 2730,
  relief_ticks: 40,
  tip_x_mm: -7.9,
  tip_y_mm: -0.22,
  tip_z_mm: -98.13,
  tcp_samples: { T1: null, T2: null, T3: null, T4: null },
  tcp_fit_error_mm: null,
  updated_at: null,
})

const defaults = reactive<EndEffectorCalibrationData>({ ...calib })

const form = reactive({
  open_tick: 2850,
  close_tick: 1450,
  hold_min_tick: 1535,
  hold_max_tick: 2730,
  tip_x_mm: -7.9,
  tip_y_mm: -0.22,
  tip_z_mm: -98.13,
})

const robot = reactive<EndEffectorStateResponse['robot']>({
  connected: false,
  teach_mode: false,
  ticks: {},
  pose: null,
  gripper_tick: null,
  gripper_pct: null,
  gripper_load: 0,
  gripper_holding: false,
})

const recordedSampleCount = computed(() =>
  TCP_SLOTS.filter((slot) => Boolean(calib.tcp_samples[slot])).length,
)

const isEeLocked = computed(() => Boolean(calib.finalized && calib.calibrated))

const hasExistingEeData = computed(() =>
  Boolean(
    calib.calibrated
    || calib.finalized
    || calib.gripper_calibrated
    || calib.tcp_calibrated
    || recordedSampleCount.value > 0,
  ),
)

const viewerTicks = computed(() =>
  previewMode.value === 'demo' ? demoAnimTicks.value : robot.ticks,
)

const viewerCalibration = computed(() =>
  previewMode.value === 'demo' ? demoArmCalib : liveArmCalib.value,
)

function stepStatus(idx: number): 'finish' | 'process' | 'wait' {
  if (idx === activeStep.value) return 'process'
  if (idx === 0 && calib.gripper_calibrated) return 'finish'
  if (idx === 1 && (recordedSampleCount.value >= 3 || calib.tcp_calibrated)) return 'finish'
  if (idx === 2 && calib.tcp_calibrated) return 'finish'
  return 'wait'
}

function goStep(step: number): void {
  if (isEeLocked.value) return
  activeStep.value = Math.max(0, Math.min(2, step))
}

function onStepChange(step: number): void {
  goStep(step)
}

function animateToDemoSlot(slot: TcpSlot): void {
  if (animRaf) cancelAnimationFrame(animRaf)
  const from = { ...demoAnimTicks.value }
  const to = DEMO_POSE_TICKS[slot]
  const startTs = performance.now()
  const duration = 320
  const tickStep = (now: number) => {
    const t = Math.min(1, (now - startTs) / duration)
    const ease = 1 - Math.pow(1 - t, 3)
    const cur: Record<string, number> = {}
    for (const k of ['1', '2', '3', '4', '5', '6']) {
      const a = from[k] ?? to[k]
      const b = to[k]
      cur[k] = Math.round(a + (b - a) * ease)
    }
    demoAnimTicks.value = cur
    if (t < 1) {
      animRaf = requestAnimationFrame(tickStep)
    } else {
      animRaf = 0
    }
  }
  animRaf = requestAnimationFrame(tickStep)
}

function selectDemoSlot(slot: TcpSlot): void {
  previewMode.value = 'demo'
  activeDemoSlot.value = slot
}

watch(activeDemoSlot, (slot) => {
  animateToDemoSlot(slot)
})

function tickToTrackPct(tick: number): number {
  const lo = Math.min(form.close_tick, form.open_tick)
  const hi = Math.max(form.close_tick, form.open_tick)
  const span = Math.max(1, hi - lo)
  const ratio = (tick - lo) / span
  return Math.max(0, Math.min(100, ratio * 100))
}

const holdBandLeftPct = computed(() => tickToTrackPct(Math.min(form.hold_min_tick, form.hold_max_tick)))
const holdBandWidthPct = computed(() => {
  const left = holdBandLeftPct.value
  const right = tickToTrackPct(Math.max(form.hold_min_tick, form.hold_max_tick))
  return Math.max(2, right - left)
})
const livePointerPct = computed(() =>
  robot.gripper_tick != null ? tickToTrackPct(robot.gripper_tick) : 0,
)

function syncFormFromCalib(data: EndEffectorCalibrationData): void {
  form.open_tick = data.open_tick
  form.close_tick = data.close_tick
  form.hold_min_tick = data.hold_min_tick
  form.hold_max_tick = data.hold_max_tick
  form.tip_x_mm = data.tip_x_mm
  form.tip_y_mm = data.tip_y_mm
  form.tip_z_mm = data.tip_z_mm
}

async function fetchState(forceSyncForm = false): Promise<void> {
  try {
    const res = await api<EndEffectorStateResponse>('/api/calibration/end-effector/state')
    Object.assign(calib, res.calibration)
    Object.assign(defaults, res.defaults)
    Object.assign(robot, res.robot)
    setTeachModeLocal(res.robot.teach_mode, res.robot.connected)
    if (forceSyncForm || !formDirty.value) {
      syncFormFromCalib(res.calibration)
    }
    emit('status-change', {
      connected: res.robot.connected,
      calibrated: res.calibration.calibrated,
      finalized: Boolean(res.calibration.finalized),
      updated_at: res.calibration.updated_at ?? null,
    })
  } catch {
    // 静默忽略轮询抖动
  }
}

async function recordGripper(kind: 'open' | 'close' | 'hold_sample'): Promise<void> {
  busy.value = kind === 'open' ? 'rec_open' : kind === 'close' ? 'rec_close' : 'rec_hold'
  try {
    const res = await api<{ recorded_tick: number; margin_note?: string; calibration: EndEffectorCalibrationData }>(
      '/api/calibration/end-effector/record-gripper',
      'POST',
      { kind },
    )
    Object.assign(calib, res.calibration)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    const label = kind === 'open' ? '张开位' : kind === 'close' ? '空闭位' : '夹持样本'
    const note = res.margin_note ? `（${res.margin_note}）` : ''
    message.success(`已录入${label} (${res.recorded_tick} tick)${note}，持物区间 ${res.calibration.hold_min_tick}~${res.calibration.hold_max_tick}`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function saveGripperParams(): Promise<void> {
  busy.value = 'save_gripper'
  try {
    const res = await api<{ calibration: EndEffectorCalibrationData }>(
      '/api/calibration/end-effector/save',
      'POST',
      {
        open_tick: form.open_tick,
        close_tick: form.close_tick,
        hold_min_tick: form.hold_min_tick,
        hold_max_tick: form.hold_max_tick,
      },
    )
    Object.assign(calib, res.calibration)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    message.success('夹爪行程与持物参数已保存生效')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function testGripper(open: boolean): Promise<void> {
  busy.value = open ? 'test_open' : 'test_close'
  try {
    const res = await api<{
      result: { gripper_tick: number; gripper_pct: number; holding: boolean; warning?: string; jammed?: boolean }
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/test-gripper', 'POST', { open })
    Object.assign(robot, res.robot)
    const r = res.result
    if (r.warning) {
      message.warning(r.warning)
    } else if (open) {
      message.success(`张爪完成 (${r.gripper_tick} tick · ${r.gripper_pct}%)`)
    } else {
      message.success(`闭爪完成 (${r.gripper_tick} tick) · ${r.holding ? '检测到夹持物体' : '空爪（未夹持）'}`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function saveTcpParams(): Promise<void> {
  busy.value = 'save_tcp'
  try {
    const res = await api<{ calibration: EndEffectorCalibrationData }>(
      '/api/calibration/end-effector/save',
      'POST',
      {
        tip_x_mm: form.tip_x_mm,
        tip_y_mm: form.tip_y_mm,
        tip_z_mm: form.tip_z_mm,
      },
    )
    Object.assign(calib, res.calibration)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    message.success(`TCP 偏置已保存 (${res.calibration.tip_x_mm}, ${res.calibration.tip_y_mm}, ${res.calibration.tip_z_mm}) mm`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function restoreDefaultTcp(): Promise<void> {
  form.tip_x_mm = defaults.tip_x_mm
  form.tip_y_mm = defaults.tip_y_mm
  form.tip_z_mm = defaults.tip_z_mm
  await saveTcpParams()
}

async function recordTcpSample(slot: TcpSlot): Promise<void> {
  busy.value = `tcp_${slot}`
  try {
    const res = await api<{ calibration: EndEffectorCalibrationData; warning?: string }>(
      '/api/calibration/end-effector/tcp/record',
      'POST',
      { slot },
    )
    Object.assign(calib, res.calibration)
    const nextMissing = TCP_SLOTS.find((s) => s !== slot && !calib.tcp_samples[s])
    if (nextMissing) {
      activeDemoSlot.value = nextMissing
    }
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success(`已录入姿态 ${slot}`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

const worstTcpSlotLabel = computed(() => {
  let worstSlot: TcpSlot | null = null
  let worstErr = -1
  for (const slot of TCP_SLOTS) {
    const e = calib.tcp_samples[slot]?.error_mm
    if (typeof e === 'number' && e > worstErr) {
      worstErr = e
      worstSlot = slot
    }
  }
  return worstSlot ? `，误差最大点为 ${worstSlot}（${worstErr} mm）` : ''
})

async function solveTcpAndNext(): Promise<void> {
  busy.value = 'solve_tcp'
  try {
    const res = await api<{
      tip_mm: { x: number; y: number; z: number }
      mean_error_mm: number
      warning?: string
      calibration: EndEffectorCalibrationData
    }>('/api/calibration/end-effector/tcp/solve', 'POST')
    Object.assign(calib, res.calibration)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    if (res.warning) {
      message.warning(res.warning, 6)
    } else {
      message.success(`TCP 反算完成：(${res.tip_mm.x}, ${res.tip_mm.y}, ${res.tip_mm.z}) mm，残差 ${res.mean_error_mm} mm`)
    }
    activeStep.value = 2
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function clearTcpSamples(): Promise<void> {
  busy.value = 'clear_samples'
  try {
    const res = await api<{ calibration: EndEffectorCalibrationData }>(
      '/api/calibration/end-effector/tcp/clear-samples',
      'POST',
    )
    Object.assign(calib, res.calibration)
    activeDemoSlot.value = 'T1'
    message.success('已清空 TCP 姿态点')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function exportEndEffector(): Promise<void> {
  busy.value = 'export'
  try {
    const res = await api<{
      schema: string
      exported_at: string
      calibration: EndEffectorCalibrationData
    }>('/api/calibration/end-effector/export')
    const d = new Date()
    const pad = (n: number) => String(n).padStart(2, '0')
    const stamp = `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`
    const blob = new Blob([JSON.stringify(res, null, 2)], { type: 'application/json;charset=utf-8' })
    const url = URL.createObjectURL(blob)
    const link = document.createElement('a')
    link.href = url
    link.download = `so101-end-effector-calibration-${stamp}.json`
    document.body.appendChild(link)
    link.click()
    document.body.removeChild(link)
    URL.revokeObjectURL(url)
    message.success('已导出末端标定配置')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

function triggerImport(inputEl?: HTMLInputElement | null): void {
  modal.confirm({
    title: '导入末端标定配置',
    content: hasExistingEeData.value
      ? '请选择从本系统导出的末端标定 .json 文件；检测到当前已有标定数据，选定文件后将进行覆盖二次确认。'
      : '请选择从本系统导出的末端标定 .json 文件进行恢复。',
    okText: '选择 JSON 文件',
    cancelText: '取消',
    onOk: () => {
      inputEl?.click()
    },
  })
}

async function applyEeImport(parsed: unknown): Promise<void> {
  busy.value = 'import'
  try {
    const res = await api<{
      calibration: EndEffectorCalibrationData
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/import', 'POST', parsed)
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    emit('status-change', {
      connected: res.robot.connected,
      calibrated: res.calibration.calibrated,
      finalized: Boolean(res.calibration.finalized),
      updated_at: res.calibration.updated_at ?? null,
    })
    if (res.calibration.tcp_calibrated) {
      activeStep.value = 2
    } else if (res.calibration.gripper_calibrated) {
      activeStep.value = 1
    }
    message.success(
      `末端标定导入成功（行程 ${res.calibration.close_tick}~${res.calibration.open_tick}，TCP Z=${res.calibration.tip_z_mm}mm）`,
    )
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function handleImportFileChange(ev: Event): Promise<void> {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return

  let parsed: unknown
  try {
    const text = await file.text()
    parsed = JSON.parse(text)
  } catch {
    message.error('所选文件不是合法的 JSON 格式')
    return
  }

  if (hasExistingEeData.value) {
    modal.confirm({
      title: '确认覆盖已有末端标定数据？',
      content: `当前已存在末端标定记录（行程 ${calib.close_tick}~${calib.open_tick}，TCP Z=${calib.tip_z_mm}mm），确认使用「${file.name}」覆盖现有结果吗？`,
      okText: '确认覆盖',
      okType: 'danger',
      cancelText: '取消',
      onOk: () => applyEeImport(parsed),
    })
    return
  }

  await applyEeImport(parsed)
}

async function runFinalizeEndEffector(): Promise<void> {
  busy.value = 'finalize'
  try {
    const res = await api<{
      warning?: string
      calibration: EndEffectorCalibrationData
      robot: EndEffectorStateResponse['robot']
    }>('/api/calibration/end-effector/finalize', 'POST')
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    emit('status-change', {
      connected: res.robot.connected,
      calibrated: res.calibration.calibrated,
      finalized: Boolean(res.calibration.finalized),
      updated_at: res.calibration.updated_at ?? null,
    })
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success('末端标定已完成并锁定生效')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function finalizeEndEffector(): Promise<void> {
  if (!calib.gripper_calibrated) {
    modal.confirm({
      title: '尚未完成第 1 步「夹爪行程标定」',
      content: '直接锁定会沿用出厂默认空闭/张开刻度，可能导致空爪被误判为持物。建议先返回第 1 步记录夹爪张开与空闭位，确认仍要直接锁定吗？',
      okText: '仍要锁定',
      cancelText: '返回第 1 步',
      onCancel: () => {
        activeStep.value = 0
      },
      onOk: () => runFinalizeEndEffector(),
    })
    return
  }
  await runFinalizeEndEffector()
}

async function resetAll(): Promise<void> {
  busy.value = 'reset'
  try {
    const res = await api<{ calibration: EndEffectorCalibrationData }>(
      '/api/calibration/end-effector/reset',
      'POST',
    )
    Object.assign(calib, res.calibration)
    syncFormFromCalib(res.calibration)
    formDirty.value = false
    activeStep.value = 0
    activeDemoSlot.value = 'T1'
    emit('status-change', {
      connected: robot.connected,
      calibrated: res.calibration.calibrated,
      finalized: Boolean(res.calibration.finalized),
      updated_at: res.calibration.updated_at ?? null,
    })
    message.success('已恢复末端默认参数')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

defineExpose({ resetAll, exportEndEffector, triggerImport, handleImportFileChange })

const eePoller = useSmartPoll(() => fetchState(false), {
  getIntervalMs: () => (isEeLocked.value ? 3000 : 700),
})

onMounted(async () => {
  void api<{ calibration?: unknown }>('/api/settings/arm-view')
    .then((res) => {
      if (res?.calibration) {
        liveArmCalib.value = normalizeArmViewCalibration(res.calibration)
      }
    })
    .catch(() => {
      // 保持默认姿态校准
    })
  await fetchState(true)
  if (calib.tcp_calibrated) {
    activeStep.value = 2
  } else if (calib.gripper_calibrated) {
    activeStep.value = 1
  } else {
    activeStep.value = 0
  }
  const firstMissing = TCP_SLOTS.find((s) => !calib.tcp_samples[s])
  if (firstMissing) {
    activeDemoSlot.value = firstMissing
    demoAnimTicks.value = { ...DEMO_POSE_TICKS[firstMissing] }
  }
  formDirty.value = true
  eePoller.start(false)
})

onDeactivated(() => {
  if (animRaf) {
    cancelAnimationFrame(animRaf)
    animRaf = 0
  }
})

onBeforeUnmount(() => {
  if (animRaf) cancelAnimationFrame(animRaf)
})
</script>

<style scoped>
.ee-wizard {
  max-width: 1040px;
  display: flex;
  flex-direction: column;
  gap: 20px;
}

.done-badge {
  font-size: 11.5px;
  font-weight: 500;
  padding: 2px 8px;
  border-radius: 999px;
  background: #ecfdf5;
  color: #059669;
}

.result-grid.two {
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

.locked-footer {
  margin-top: 16px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 11px 14px;
  border-radius: 10px;
  background: #f8f9fb;
  flex-wrap: wrap;
}

.locked-note {
  font-size: 12.5px;
  color: #475569;
  line-height: 1.55;
}

.manual-toggle-row {
  margin-top: 12px;
  display: flex;
  justify-content: flex-end;
}

.manual-box {
  margin-top: 8px;
  padding: 14px;
  border-radius: 10px;
  background: #f8f9fb;
}

.manual-box .num-grid {
  margin-top: 0;
}

.manual-box-actions {
  margin-top: 12px;
  display: flex;
  justify-content: flex-end;
}

.step-card {
  padding-bottom: 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.06) !important;
}

.step-card :deep(.ant-card-body) {
  padding: 0 !important;
}

.clickable-steps :deep(.ant-steps-item) {
  cursor: pointer;
}

.tcp-step-layout {
  display: grid;
  grid-template-columns: minmax(0, 1.2fr) minmax(340px, 1fr);
  gap: 32px;
  align-items: start;
}

.head-row {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
}

.live-meta {
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.hold-pill {
  font-size: 11.5px;
  font-weight: 500;
  padding: 2px 9px;
  border-radius: 999px;
  background: #f1f5f9;
  color: #64748b;
}

.hold-pill.active {
  background: #ecfdf5;
  color: #059669;
}

.gauge-wrap {
  margin-bottom: 20px;
}

.gauge-track {
  position: relative;
  height: 12px;
  border-radius: 999px;
  background: #eef2f6;
  overflow: visible;
}

.gauge-hold-band {
  position: absolute;
  top: 0;
  bottom: 0;
  border-radius: 999px;
  background: rgba(16, 185, 129, 0.28);
}

.gauge-pointer {
  position: absolute;
  top: -3px;
  width: 6px;
  height: 18px;
  margin-left: -3px;
  border-radius: 3px;
  background: #0f172a;
  box-shadow: 0 0 0 2px #ffffff;
  transition: left 0.12s linear;
}

.gauge-labels {
  display: flex;
  justify-content: space-between;
  margin-top: 7px;
  font-size: 12px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.gauge-hold-text {
  color: #059669;
  font-weight: 500;
}

.btn-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.btn-divider {
  width: 1px;
  height: 18px;
  background: rgba(15, 23, 42, 0.08);
  margin: 0 4px;
}

.num-grid {
  display: grid;
  gap: 12px;
  margin-top: 16px;
}

.num-grid.four {
  grid-template-columns: repeat(4, minmax(0, 1fr));
}

.num-grid.three {
  grid-template-columns: repeat(3, minmax(0, 1fr));
}

.num-item {
  display: flex;
  flex-direction: column;
  gap: 4px;
  font-size: 12px;
  color: #64748b;
}

.num-input {
  width: 100%;
}

.demo-stage-bar {
  margin-bottom: 12px;
}

.demo-stage-bar :deep(.ant-radio-group) {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  width: 100%;
}

.demo-stage-bar :deep(.ant-radio-button-wrapper) {
  text-align: center;
  padding-inline: 4px;
  font-size: 12px;
}

.demo-viewport {
  position: relative;
  width: 100%;
  height: 360px;
  border-radius: 12px;
  overflow: hidden;
  background: #f1f4f9;
}

.flow-section {
  margin-top: 20px;
}

.flow-sec-head {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-bottom: 12px;
  flex-wrap: wrap;
}

.flow-badge {
  display: inline-flex;
  align-items: center;
  padding: 1px 8px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  color: #0f172a;
  background: #eef2f6;
}

.flow-badge.neutral {
  color: #64748b;
  background: #f1f5f9;
}

.flow-sec-title {
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
}

.flow-sec-hint {
  font-size: 12px;
  color: #64748b;
}

.capture-cards {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 12px;
}

.capture-card {
  padding: 14px 15px;
  border-radius: 10px;
  background: #f8f9fb;
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.cap-top {
  display: flex;
  align-items: center;
  gap: 7px;
}

.cap-step {
  width: 19px;
  height: 19px;
  border-radius: 50%;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 11px;
  font-weight: 600;
  color: #0f172a;
  background: #e2e8f0;
  flex-shrink: 0;
}

.cap-title {
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
  flex: 1;
}

.opt-tag {
  font-style: normal;
  font-size: 10.5px;
  font-weight: 500;
  color: #94a3b8;
  margin-left: 2px;
}

.cap-val {
  font-family: var(--font-mono);
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.cap-val small {
  font-size: 10.5px;
  font-weight: 400;
  color: #94a3b8;
}

.cap-desc {
  margin: 0;
  font-size: 12px;
  color: #64748b;
  line-height: 1.45;
}

.verify-strip {
  margin-top: 14px;
  padding: 12px 14px;
  border-radius: 10px;
  background: #f8f9fb;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
}

.verify-info {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.verify-btns {
  display: flex;
  align-items: center;
  gap: 8px;
}

.flow-guide {
  margin-bottom: 12px;
  padding: 10px 12px;
  border-radius: 10px;
  background: #f8f9fb;
  color: #475569;
  font-size: 12.5px;
  line-height: 1.5;
}

.demo-caption {
  position: absolute;
  left: 10px;
  top: 10px;
  z-index: 2;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 5px 10px;
  border-radius: 8px;
  background: rgba(15, 23, 42, 0.78);
  backdrop-filter: blur(4px);
  color: #f8fafc;
  font-size: 12px;
  pointer-events: none;
}

.demo-caption strong {
  color: #facc15;
}

.demo-caption span {
  color: #cbd5e1;
}

.sample-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.sample-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 10px 12px;
  border-radius: 10px;
  background: #f8f9fb;
}

.sample-id {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 96px;
  cursor: pointer;
}

.sample-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #cbd5e1;
}

.sample-dot.ok {
  background: #10b981;
}

.sample-hint {
  font-size: 11px;
  color: #94a3b8;
}

.sample-vals {
  flex: 1;
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
  cursor: pointer;
}

.sample-val.ok {
  color: #0f172a;
  font-weight: 500;
}

.sample-err-tag {
  font-style: normal;
  margin-left: 6px;
  font-size: 11px;
  padding: 1px 6px;
  border-radius: 999px;
  background: #ecfdf5;
  color: #059669;
}

.sample-err-tag.warn {
  background: #fffbeb;
  color: #d97706;
}

.ee-warn-strip {
  margin-top: 12px;
  padding: 9px 12px;
  border-radius: 10px;
  border: 1px solid rgba(217, 119, 6, 0.25);
  background: #fffbeb;
  color: #92400e;
  font-size: 12px;
  line-height: 1.5;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.result-grid {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 10px;
}

.result-grid.three {
  grid-template-columns: repeat(3, minmax(0, 1fr));
  margin-top: 10px;
}

.res-box {
  padding: 12px 14px;
  border-radius: 10px;
  background: #f8f9fb;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.res-k {
  font-size: 11.5px;
  color: #64748b;
}

.res-v {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.res-v.good {
  color: #059669;
}

.wizard-footer {
  margin-top: 20px;
  padding-top: 14px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}

.wizard-footer.end {
  justify-content: flex-end;
}

.wizard-footer.stacked {
  display: block;
}

.wizard-footer-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}

@media (max-width: 1080px) {
  .tcp-step-layout,
  .capture-cards {
    grid-template-columns: 1fr;
  }
  .result-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}
</style>
