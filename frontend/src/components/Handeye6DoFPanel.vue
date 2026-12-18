<template>
  <div v-if="props.loaded" class="he6-root">
    <!-- 顶部精简状态条 -->
    <div class="he6-topbar">
      <div class="he6-status-group">
        <span class="he6-page-title">手眼标定</span>
        <span class="he6-badge" :class="modeBadgeClass">
          <span class="he6-badge-dot" />
          {{ modeBadgeText }}
        </span>
        <span v-if="modeAlertText" class="he6-subtitle" :class="{ active: isAutoRunning }">
          {{ modeAlertText }}
        </span>
        <span v-else-if="calib.updated_at && is6DoF" class="he6-time">{{ calib.updated_at }}</span>
      </div>
      <div class="he6-top-actions">
        <a-button
          v-if="is6DoF"
          size="small"
          :loading="busy === 'watchdog'"
          :disabled="!cameraDevice"
          @click="runWatchdogCheck"
        >
          <template #icon><SafetyCertificateOutlined /></template>
          偏移自检
        </a-button>

        <a-popconfirm
          v-if="hasBackup"
          title="确认回退到上一次自动备份的手眼标定？"
          ok-text="确认回退"
          cancel-text="取消"
          @confirm="rollbackCalib"
        >
          <a-button size="small" :loading="busy === 'rollback'">
            <template #icon><RollbackOutlined /></template>
            回退旧版
          </a-button>
        </a-popconfirm>

        <button type="button" class="he6-link-btn" @click="emit('switch-legacy')">
          旧版 5 点
        </button>
      </div>
    </div>

    <!-- 主页未设置初始位置提示 -->
    <div v-if="!hasHomePose" class="he6-notice warn">
      <span>主页尚未设置初始位置，建议先前往「主页」记录初始位姿作为默认扫描位。</span>
      <button type="button" class="he6-notice-action" @click="goHomePage">前往主页</button>
    </div>

    <!-- 相机漂移自检提示（仅检查后展示） -->
    <div v-if="watchdogResult" class="he6-notice" :class="watchdogResult.drifted ? 'warn' : 'ok'">
      <span>
        {{
          watchdogResult.drifted
            ? watchdogResult.warning
            : watchdogResult.checked
              ? `相机视角正常（偏移 ${watchdogResult.shift_px ?? 0} px）`
              : watchdogResult.warning || '未检测到固定爪轮廓，请回扫描位重试'
        }}
      </span>
      <button type="button" class="he6-notice-close" aria-label="关闭提示" @click="watchdogResult = null">&times;</button>
    </div>

    <!-- 主体双栏：左视口 + 右三步紧凑操作栏 -->
    <div class="he6-grid">
      <section class="he6-card stage-card">
        <div class="he6-card-head">
          <div class="he6-head-left">
            <span class="he6-card-title">{{ stageTitle }}</span>
            <span v-if="previewInfo && stageMode === 'preview'" class="he6-chip" :class="previewInfo.found ? 'ok' : 'idle'">
              {{ previewInfo.corner_count }}/{{ previewInfo.total_corners }} 角点
            </span>
          </div>
          <a-radio-group
            v-if="!isAutoRunning"
            v-model:value="stageMode"
            size="small"
            @change="onStageModeChange"
          >
            <a-radio-button value="live">实时</a-radio-button>
            <a-radio-button value="preview" :disabled="!previewTs">角点</a-radio-button>
          </a-radio-group>
        </div>

        <div
          class="he6-viewport"
          :class="{ clickable: is6DoF && !isAutoRunning }"
          @click="onViewportClick"
        >
          <img
            v-if="showPreviewOverlay && previewImgUrl"
            ref="viewportImgEl"
            :src="previewImgUrl"
            alt="ChArUco 角点检测画面"
            class="he6-video"
            draggable="false"
          >
          <img
            v-else-if="liveStreamUrl"
            ref="viewportImgEl"
            :src="liveStreamUrl"
            alt="腕部相机实时画面"
            class="he6-video"
            draggable="false"
            @error="onLiveError"
          >
          <div v-else class="he6-empty">
            <span>{{ cameraDevice ? '等待相机画面...' : '请先在「设置」页配置腕部相机' }}</span>
          </div>

          <!-- 点击画布选点准星（脉冲光环 + 悬浮坐标胶囊） -->
          <svg
            v-if="verifyPin && !isAutoRunning"
            class="he6-pin-svg"
            :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
            preserveAspectRatio="xMidYMid meet"
          >
            <circle class="he6-pin-pulse" :cx="verifyPin.u" :cy="verifyPin.v" r="16" fill="none" stroke="#10b981" stroke-width="1.8" />
            <circle :cx="verifyPin.u" :cy="verifyPin.v" r="9" fill="rgba(16,185,129,0.16)" stroke="#10b981" stroke-width="2.2" />
            <line :x1="verifyPin.u - 16" :y1="verifyPin.v" :x2="verifyPin.u - 5" :y2="verifyPin.v" stroke="#10b981" stroke-width="1.8" />
            <line :x1="verifyPin.u + 5" :y1="verifyPin.v" :x2="verifyPin.u + 16" :y2="verifyPin.v" stroke="#10b981" stroke-width="1.8" />
            <line :x1="verifyPin.u" :y1="verifyPin.v - 16" :x2="verifyPin.u" :y2="verifyPin.v - 5" stroke="#10b981" stroke-width="1.8" />
            <line :x1="verifyPin.u" :y1="verifyPin.v + 5" :x2="verifyPin.u" :y2="verifyPin.v + 16" stroke="#10b981" stroke-width="1.8" />
            <circle :cx="verifyPin.u" :cy="verifyPin.v" r="2.4" fill="#ffffff" stroke="#059669" stroke-width="1.2" />
            <g :transform="`translate(${Math.min((calib.image_width || 640) - 122, verifyPin.u + 14)}, ${Math.max(22, verifyPin.v - 14)})`">
              <rect x="0" y="-13" width="110" height="20" rx="6" fill="rgba(15, 23, 42, 0.84)" />
              <text x="55" y="1" text-anchor="middle" fill="#f8fafc" font-size="11" font-family="ui-monospace, monospace">
                {{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}
              </text>
            </g>
          </svg>

          <!-- 选点轻提示角标（仅 PC 且未选点时显示） -->
          <div v-if="is6DoF && !isAutoRunning && !verifyPin && liveStreamUrl" class="he6-pick-hint">
            点击画面选点验收
          </div>

          <!-- 自动标定进度浮层 -->
          <div v-if="isAutoRunning" class="he6-run-overlay">
            <div class="he6-run-pill">
              <span class="he6-dot-pulse" />
              <span>{{ autoStatus.current_label || '采集中' }}</span>
              <span class="he6-mono">{{ autoStatus.current_idx }}/{{ autoStatus.total_poses || 14 }}</span>
              <span v-if="autoStatus.valid_views > 0" class="he6-mono">· {{ autoStatus.valid_views }} 帧</span>
            </div>
          </div>
        </div>

        <div class="he6-stage-foot">
          <div class="he6-pose-readout">
            <span class="he6-pose-label">爪尖</span>
            <span v-if="robot.pose" class="he6-mono">
              ({{ robot.pose.x_mm }}, {{ robot.pose.y_mm }}, {{ robot.pose.z_mm }}) mm
            </span>
            <span v-else class="he6-muted">未连接</span>
          </div>
          <div class="he6-foot-btns">
            <a-button
              size="small"
              :disabled="!robot.connected || robot.teach_mode || (!calib.scan_ticks && !hasHomePose) || isAutoRunning"
              :loading="busy === 'goto_scan'"
              @click="gotoScanPose"
            >
              <template #icon><HomeOutlined /></template>
              回扫描位
            </a-button>
          </div>
        </div>
      </section>

      <!-- 右侧三步紧凑卡片 -->
      <aside class="he6-side">
        <!-- 卡片 1：6-DoF 自动标定 -->
        <section class="he6-card" :class="{ 'step-active': activeStep === 1 }">
          <div class="he6-card-head">
            <div class="he6-head-left">
              <span class="he6-step-dot" :class="{ done: is6DoF }">1</span>
              <span class="he6-card-title">一键自动标定</span>
            </div>
            <div class="he6-card-head-right">
              <a
                class="he6-inline-action"
                href="/api/calibration/charuco/board-pdf"
                download="so101_charuco_A4.pdf"
              >
                <DownloadOutlined />
                <span>标定板</span>
              </a>
              <button
                type="button"
                class="he6-inline-action"
                :disabled="!cameraDevice || isAutoRunning || busy === 'preview'"
                @click="checkBoardLive"
              >
                <ScanOutlined />
                <span>{{ busy === 'preview' ? '检测中' : '检测角点' }}</span>
              </button>
            </div>
          </div>

          <div class="he6-primary-cta">
            <a-button
              v-if="!isAutoRunning"
              type="primary"
              block
              :disabled="!robot.connected || robot.teach_mode || !cameraDevice"
              :loading="busy === 'start'"
              @click="startAutoCalib"
            >
              <template #icon><ThunderboltOutlined /></template>
              {{ is6DoF ? '重新执行自动标定' : '开始一键自动标定' }}
            </a-button>
            <div v-else class="he6-progress-box">
              <div class="he6-progress-top">
                <div class="he6-progress-meta">
                  <span v-if="autoStatus.total_poses" class="he6-step-counter he6-mono">
                    {{ autoStatus.current_idx }}/{{ autoStatus.total_poses }}
                  </span>
                  <span class="he6-progress-msg">{{ autoStatus.current_label || autoStatus.message || '采集中' }}</span>
                </div>
                <a-button danger size="small" :loading="busy === 'abort'" @click="abortAutoCalib">
                  中止
                </a-button>
              </div>
              <a-progress :percent="autoProgressPct" :show-info="false" size="small" status="active" />
            </div>
          </div>

          <div v-if="robot.teach_mode && !isAutoRunning" class="he6-hint-line warn">
            请先关闭顶部「示教模式」再执行自动操作。
          </div>

          <div v-if="autoStatus.status === 'failed' && autoStatus.error" class="he6-error-box">
            {{ autoStatus.error }}
          </div>

          <!-- 单行四项工业遥测条（带状态指示点） -->
          <div v-if="is6DoF" class="he6-telemetry-strip">
            <div class="he6-metric">
              <span class="he6-metric-k">
                <i class="he6-qdot" :class="reprojQualityClass" />重投影
              </span>
              <span class="he6-metric-v" :class="reprojQualityClass">
                {{ calib.metrics?.reproj_mean_px != null ? `${calib.metrics.reproj_mean_px.toFixed(2)} px` : '--' }}
              </span>
            </div>
            <div class="he6-metric">
              <span class="he6-metric-k">
                <i class="he6-qdot" :class="stdQualityClass" />3D 一致
              </span>
              <span class="he6-metric-v" :class="stdQualityClass">
                {{ calib.metrics?.board_pos_std_mm != null ? `${calib.metrics.board_pos_std_mm.toFixed(2)} mm` : '--' }}
              </span>
            </div>
            <div class="he6-metric">
              <span class="he6-metric-k">深度偏置</span>
              <span class="he6-metric-v">
                {{ calib.depth_z_bias_mm != null ? `${calib.depth_z_bias_mm >= 0 ? '+' : ''}${calib.depth_z_bias_mm.toFixed(1)} mm` : '0.0 mm' }}
              </span>
            </div>
            <div class="he6-metric">
              <span class="he6-metric-k">桌面 Z</span>
              <span class="he6-metric-v">
                {{ calib.surface_z_mm != null ? `${calib.surface_z_mm.toFixed(1)} mm` : '--' }}
              </span>
            </div>
          </div>
        </section>

        <!-- 卡片 2：桌面触板消零 -->
        <section class="he6-card" :class="{ 'step-active': activeStep === 2 }">
          <div class="he6-card-head">
            <div class="he6-head-left">
              <span class="he6-step-dot" :class="{ done: Boolean(calib.sag_model?.calibrated) }">2</span>
              <span class="he6-card-title">机身下垂消零</span>
              <span class="he6-tag-pill" :class="calib.sag_model?.calibrated ? 'ok' : 'idle'">
                {{ calib.sag_model?.calibrated ? '已生效' : '装机 1 次' }}
              </span>
            </div>
            <div class="he6-card-head-right">
              <button type="button" class="he6-link-btn" @click="showManualSag = !showManualSag">
                {{ showManualSag ? '收起' : '手动' }}
              </button>
              <button
                v-if="calib.sag_model?.calibrated || calib.sag_samples?.near || calib.sag_samples?.far"
                type="button"
                class="he6-link-btn"
                :disabled="busy === 'sag_reset'"
                @click="resetSag"
              >
                重置
              </button>
            </div>
          </div>

          <a-button
            type="primary"
            block
            :disabled="!is6DoF || !robot.connected || robot.teach_mode || isAutoRunning"
            :loading="busy === 'sag_auto'"
            @click="autoProbeSag"
          >
            <template #icon><AimOutlined /></template>
            {{ calib.sag_model?.calibrated ? '重新自动触板消零' : '一键自动触板消零' }}
          </a-button>

          <div v-if="calib.sag_model?.calibrated" class="he6-sag-panel">
            <div v-if="sagPointChips.length" class="he6-touch-chips">
              <div v-for="pt in sagPointChips" :key="pt.slot" class="he6-touch-chip">
                <span class="he6-touch-k">{{ pt.label }}</span>
                <span class="he6-touch-v he6-mono">{{ pt.zText }}</span>
              </div>
            </div>
            <div class="he6-sag-pills he6-mono">
              <span class="he6-sag-pill">斜率 {{ (calib.sag_model.k_sag * 100) >= 0 ? '+' : '' }}{{ (calib.sag_model.k_sag * 100).toFixed(1) }} mm/100mm</span>
              <span class="he6-sag-pill">偏置 {{ calib.sag_model.c0_mm >= 0 ? '+' : '' }}{{ calib.sag_model.c0_mm.toFixed(1) }} mm</span>
              <span v-if="calib.sag_model.j4_closed_loop_deg" class="he6-sag-pill accent">
                闭环 J4 {{ calib.sag_model.j4_closed_loop_deg > 0 ? '+' : '' }}{{ calib.sag_model.j4_closed_loop_deg.toFixed(1) }}°
              </span>
            </div>
          </div>

          <div v-if="calib.sag_model?.posture_warning" class="he6-hint-line warn">
            {{ calib.sag_model.posture_warning }}
          </div>

          <div v-if="showManualSag" class="he6-sag-grid">
            <div class="he6-sag-slot" :class="{ filled: Boolean(calib.sag_samples?.near) }">
              <div class="he6-sag-top">
                <span class="he6-sag-name">近端触板</span>
                <span class="he6-mono he6-sag-val">
                  {{
                    calib.sag_samples?.near
                      ? `r=${calib.sag_samples.near.radius_mm} · z=${calib.sag_samples.near.z_mm}`
                      : '未录入'
                  }}
                </span>
              </div>
              <a-button
                size="small"
                block
                :disabled="!is6DoF || !robot.connected || isAutoRunning"
                :loading="busy === 'sag_near'"
                @click="recordSag('near')"
              >
                {{ calib.sag_samples?.near ? '重录近点' : '记录近点' }}
              </a-button>
            </div>

            <div class="he6-sag-slot" :class="{ filled: Boolean(calib.sag_samples?.far) }">
              <div class="he6-sag-top">
                <span class="he6-sag-name">远端触板</span>
                <span class="he6-mono he6-sag-val">
                  {{
                    calib.sag_samples?.far
                      ? `r=${calib.sag_samples.far.radius_mm} · z=${calib.sag_samples.far.z_mm}`
                      : '未录入'
                  }}
                </span>
              </div>
              <a-button
                size="small"
                block
                :disabled="!is6DoF || !robot.connected || isAutoRunning"
                :loading="busy === 'sag_far'"
                @click="recordSag('far')"
              >
                {{ calib.sag_samples?.far ? '重录远点' : '记录远点' }}
              </a-button>
            </div>
          </div>
        </section>

        <!-- 卡片 3：点图精度验收 -->
        <section class="he6-card" :class="{ 'step-active': activeStep === 3 }">
          <div class="he6-card-head">
            <div class="he6-head-left">
              <span class="he6-step-dot" :class="{ done: Boolean(verifyResult) }">3</span>
              <span class="he6-card-title">点图精度验收</span>
            </div>
            <div class="he6-hover-seg" role="group" aria-label="悬停高度">
              <button
                v-for="opt in HOVER_OPTIONS"
                :key="opt.value"
                type="button"
                class="he6-seg-btn"
                :class="{ active: verifyHoverMm === opt.value }"
                @click="verifyHoverMm = opt.value"
              >
                {{ opt.label }}
              </button>
            </div>
          </div>

          <div class="he6-verify-row">
            <a-button
              type="primary"
              block
              :disabled="!is6DoF || !verifyPin || !robot.connected || robot.teach_mode || isAutoRunning"
              :loading="busy === 'verify_pin'"
              @click="verifySelectedPin"
            >
              <template #icon><SendOutlined /></template>
              {{ verifyPin ? `飞往 (${verifyPin.x_mm}, ${verifyPin.y_mm}) mm` : '点击左侧画面选点验收' }}
            </a-button>
          </div>

          <div v-if="verifyResult" class="he6-verify-card he6-mono">
            <div class="he6-verify-coords">
              <span>实到 ({{ verifyResult.achieved.x_mm }}, {{ verifyResult.achieved.y_mm }}, {{ verifyResult.achieved.z_mm }})</span>
              <span class="he6-verify-time">{{ verifyResult.elapsed_s }}s</span>
            </div>
            <span class="he6-verify-err" :class="verifyErrClass">
              ΔXY {{ verifyXyErrMm.toFixed(1) }} mm
            </span>
          </div>
        </section>
      </aside>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import {
  App as AntApp,
  Button as AButton,
  Popconfirm as APopconfirm,
  Progress as AProgress,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
} from 'ant-design-vue'
import {
  AimOutlined,
  DownloadOutlined,
  HomeOutlined,
  RollbackOutlined,
  SafetyCertificateOutlined,
  ScanOutlined,
  SendOutlined,
  ThunderboltOutlined,
} from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import { useSmartPoll } from '../composables/useSmartPoll'
import type { Auto6DoFStatus, CalibrationStateResponse } from '../types'

const props = withDefaults(defineProps<{
  calib: CalibrationStateResponse['calibration']
  robot: CalibrationStateResponse['robot']
  cameraDevice: string
  cameraResolution: string
  cameraRotation: number
  hasBackup: boolean
  hasHomePose: boolean
  loaded?: boolean
  initialAuto6dof?: Auto6DoFStatus
  active: boolean
}>(), {
  loaded: true,
})

const emit = defineEmits<{
  (e: 'refresh'): void
  (e: 'switch-legacy'): void
}>()

const { message } = AntApp.useApp()
const router = useRouter()

function goHomePage(): void {
  void router.push('/')
}

const busy = ref<string | null>(null)
const showManualSag = ref(false)
const stageMode = ref<'live' | 'preview'>('live')
const viewportImgEl = ref<HTMLImageElement | null>(null)
const verifyPin = ref<{ u: number; v: number; x_mm: number; y_mm: number } | null>(null)
const previewTs = ref<number>(props.initialAuto6dof?.preview_ts || 0)
const previewInfo = ref<{ found: boolean; corner_count: number; total_corners: number } | null>(null)
const verifyHoverMm = ref<number>(10)
const verifyResult = ref<{
  target: { x_mm: number; y_mm: number; z_mm: number }
  achieved: { x_mm: number; y_mm: number; z_mm: number }
  elapsed_s: number
} | null>(null)
const watchdogResult = ref<{
  checked: boolean
  drifted: boolean
  shift_px?: number
  warning?: string
} | null>(null)
const liveRetryTs = ref(0)

const autoStatus = ref<Auto6DoFStatus>(
  props.initialAuto6dof ?? {
    status: 'idle',
    current_idx: 0,
    total_poses: 0,
    valid_views: 0,
    current_label: '',
    last_corner_count: 0,
    preview_ts: 0,
    message: '',
    error: '',
    gate_reasons: [],
    metrics: null,
  },
)

watch(
  () => props.initialAuto6dof,
  (val) => {
    if (!val) return
    autoStatus.value = val
    if (val.preview_ts) previewTs.value = val.preview_ts
  },
)

const is6DoF = computed(() => props.calib.version === 'v2_6dof' && props.calib.calibrated)
const isAutoRunning = computed(() => autoStatus.value.status === 'running' || autoStatus.value.status === 'solving')
const showPreviewOverlay = computed(() => isAutoRunning.value || stageMode.value === 'preview')

const autoProgressPct = computed(() => {
  const st = autoStatus.value
  if (st.status === 'solving') return 94
  if (st.status === 'done') return 100
  if (!st.total_poses) return 6
  return Math.min(90, Math.round((st.current_idx / st.total_poses) * 90))
})

const modeBadgeClass = computed(() => {
  if (isAutoRunning.value) return 'running'
  if (is6DoF.value) return 'ok'
  if (props.calib.calibrated) return 'legacy'
  return 'idle'
})

const modeBadgeText = computed(() => {
  if (isAutoRunning.value) return '自动标定中'
  if (is6DoF.value) return '已生效'
  if (props.calib.calibrated) return '旧版 5 点'
  return '未标定'
})

const HOVER_OPTIONS = [
  { value: 0, label: '贴桌' },
  { value: 10, label: '+10mm' },
  { value: 20, label: '+20mm' },
] as const

const activeStep = computed(() => {
  if (!is6DoF.value) return 1
  if (!props.calib.sag_model?.calibrated) return 2
  return 3
})

const reprojQualityClass = computed(() => {
  const v = props.calib.metrics?.reproj_mean_px
  if (v == null) return ''
  if (v <= 1.8) return 'good'
  if (v <= 2.6) return 'warn'
  return 'bad'
})

const stdQualityClass = computed(() => {
  const v = props.calib.metrics?.board_pos_std_mm
  if (v == null) return ''
  if (v <= 3.0) return 'good'
  if (v <= 4.5) return 'warn'
  return 'bad'
})

const sagPointChips = computed(() => {
  const list = props.calib.sag_model?.samples
  if (!Array.isArray(list) || !list.length) return []
  const labels: Record<string, string> = { near_left: '近左', near_right: '近右', near: '近端', far: '远端' }
  return list.map((s) => ({
    slot: s.slot,
    label: labels[s.slot] || s.slot,
    zText: `${Number(s.z_mm).toFixed(1)} mm`,
  }))
})

const verifyXyErrMm = computed(() => {
  if (!verifyResult.value) return 0
  const dx = verifyResult.value.achieved.x_mm - verifyResult.value.target.x_mm
  const dy = verifyResult.value.achieved.y_mm - verifyResult.value.target.y_mm
  return Math.hypot(dx, dy)
})

const verifyErrClass = computed(() => {
  if (verifyXyErrMm.value <= 5.0) return 'good'
  if (verifyXyErrMm.value <= 10.0) return 'warn'
  return 'bad'
})

const modeAlertText = computed(() => {
  if (isAutoRunning.value) return '采集中'
  return ''
})

const stageTitle = computed(() => {
  if (isAutoRunning.value) return '自动采集视角'
  return stageMode.value === 'preview' ? '角点检测' : '腕部画面'
})

const liveStreamUrl = computed(() => {
  if (!props.active || !props.cameraDevice || showPreviewOverlay.value) return ''
  const [w, h] = (props.cameraResolution || '640x480').split('x').map(Number)
  const isRemote = !['localhost', '127.0.0.1', '::1'].includes(location.hostname)
    && !/^(10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.)/.test(location.hostname)
  const maxFps = isRemote ? 12 : 24
  return `/api/camera/stream?device=${encodeURIComponent(props.cameraDevice)}&width=${w || 640}&height=${h || 480}&fps=30&max_fps=${maxFps}&rotate=${props.cameraRotation || 0}&t=${liveRetryTs.value}`
})

const previewImgUrl = computed(() => {
  if (!previewTs.value) return ''
  return `/api/calibration/charuco/preview.jpg?t=${previewTs.value}`
})

function onLiveError(): void {
  window.setTimeout(() => {
    if (props.active && !showPreviewOverlay.value) {
      liveRetryTs.value = Date.now()
    }
  }, 1500)
}

function onStageModeChange(): void {
  if (stageMode.value === 'live') {
    liveRetryTs.value = Date.now()
  }
}

async function pollAutoStatus(): Promise<void> {
  if (!isAutoRunning.value) return
  try {
    const res = await api<{ auto6dof: Auto6DoFStatus }>('/api/calibration/auto6dof/status')
    const prevSt = autoStatus.value.status
    autoStatus.value = res.auto6dof
    if (res.auto6dof.preview_ts) {
      previewTs.value = res.auto6dof.preview_ts
    }
    if (prevSt !== res.auto6dof.status) {
      if (res.auto6dof.status === 'done') {
        message.success(res.auto6dof.message || '手眼自动标定完成')
        stageMode.value = 'preview'
        emit('refresh')
      } else if (res.auto6dof.status === 'failed') {
        message.error(res.auto6dof.error || '自动标定未通过门禁')
        emit('refresh')
      } else if (res.auto6dof.status === 'aborted') {
        message.info(res.auto6dof.message || '已中止自动标定')
        stageMode.value = 'live'
      }
    }
  } catch {
    // 忽略瞬时抖动
  }
}

const autoPoll = useSmartPoll(pollAutoStatus, {
  getIntervalMs: () => (isAutoRunning.value ? 550 : null),
  enabled: () => props.active && isAutoRunning.value,
  runOnResume: true,
})

watch(
  [isAutoRunning, () => props.active],
  ([running, active]) => {
    if (running && active) {
      autoPoll.start(true)
    } else {
      autoPoll.pause()
    }
  },
  { immediate: true },
)

async function checkBoardLive(): Promise<void> {
  busy.value = 'preview'
  try {
    const res = await api<{
      found: boolean
      corner_count: number
      total_corners: number
      preview_ts: number
    }>('/api/calibration/charuco/preview')
    previewInfo.value = {
      found: res.found,
      corner_count: res.corner_count,
      total_corners: res.total_corners,
    }
    if (res.preview_ts) {
      previewTs.value = res.preview_ts
      stageMode.value = 'preview'
    }
    if (res.found) {
      message.success(`识别成功：检出 ${res.corner_count}/${res.total_corners} 个角点，可直接启动自动标定`)
    } else {
      message.warning(`当前仅检出 ${res.corner_count}/${res.total_corners} 个角点，请调整标定板位置或光线`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function startAutoCalib(): Promise<void> {
  busy.value = 'start'
  try {
    const res = await api<{ auto6dof: Auto6DoFStatus }>('/api/calibration/auto6dof/start', 'POST')
    autoStatus.value = res.auto6dof
    watchdogResult.value = null
    message.info('已启动自动标定，机械臂将依次采集多视角')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function abortAutoCalib(): Promise<void> {
  busy.value = 'abort'
  try {
    const res = await api<{ auto6dof: Auto6DoFStatus }>('/api/calibration/auto6dof/abort', 'POST')
    autoStatus.value = res.auto6dof
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function autoProbeSag(): Promise<void> {
  busy.value = 'sag_auto'
  try {
    await api('/api/calibration/sag/auto-probe', 'POST')
    emit('refresh')
    message.success('自动触板消零完成，机身下垂补偿曲线已永久生效')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function recordSag(slot: 'near' | 'far'): Promise<void> {
  busy.value = `sag_${slot}`
  try {
    const res = await api<{ fitted: boolean; warning?: string }>('/api/calibration/sag/record', 'POST', {
      slot,
      use_commanded: true,
    })
    emit('refresh')
    if (res.warning) message.warning(res.warning, 5)
    if (res.fitted) {
      message.success('近/远两点采集完成，机身下垂补偿曲线已生效')
    } else {
      message.success(slot === 'near' ? '已记录近端触板点，请继续轻触远端' : '已记录远端触板点，请继续轻触近端')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function resetSag(): Promise<void> {
  busy.value = 'sag_reset'
  try {
    await api('/api/calibration/sag/reset', 'POST')
    emit('refresh')
    message.success('已清除下垂补偿参数')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function onViewportClick(ev: MouseEvent): Promise<void> {
  if (!is6DoF.value || isAutoRunning.value) return
  const img = viewportImgEl.value
  if (!img) return
  const rect = img.getBoundingClientRect()
  const natW = props.calib.image_width || img.naturalWidth || 640
  const natH = props.calib.image_height || img.naturalHeight || 480
  const scale = Math.min(rect.width / natW, rect.height / natH)
  const dispW = natW * scale
  const dispH = natH * scale
  const offsetX = (rect.width - dispW) / 2
  const offsetY = (rect.height - dispH) / 2
  const u = (ev.clientX - rect.left - offsetX) / scale
  const v = (ev.clientY - rect.top - offsetY) / scale
  if (u < 0 || u > natW || v < 0 || v > natH) return
  try {
    const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', {
      u,
      v,
      use_live_pose: stageMode.value === 'live',
    })
    verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
  } catch (err) {
    message.error(errorMessage(err))
  }
}

async function verifySelectedPin(): Promise<void> {
  if (!verifyPin.value) return
  busy.value = 'verify_pin'
  try {
    const pin = verifyPin.value
    const res = await api<{
      predicted: { x_mm: number; y_mm: number; z_mm: number }
      achieved: { x_mm: number; y_mm: number; z_mm: number }
      elapsed_s: number
      warning?: string
    }>('/api/calibration/verify-goto', 'POST', {
      u: pin.u,
      v: pin.v,
      x_mm: pin.x_mm,
      y_mm: pin.y_mm,
      hover_mm: verifyHoverMm.value,
      close_gripper: true,
    })
    verifyResult.value = {
      target: res.predicted,
      achieved: res.achieved,
      elapsed_s: res.elapsed_s,
    }
    verifyPin.value = null
    emit('refresh')
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success(`已闭合爪尖并抵达选中点上方 +${verifyHoverMm.value}mm`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function gotoScanPose(): Promise<void> {
  if (!props.hasHomePose && !props.calib.scan_ticks) {
    message.warning('主页尚未设置初始位置，请先前往「主页」记录初始位姿')
    return
  }
  busy.value = 'goto_scan'
  try {
    await api('/api/calibration/scan-pose/goto', 'POST')
    emit('refresh')
    message.success('已回到扫描位')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function runWatchdogCheck(): Promise<void> {
  busy.value = 'watchdog'
  try {
    const res = await api<{ checked: boolean; drifted: boolean; shift_px?: number; warning?: string }>(
      '/api/calibration/watchdog/check',
      'POST',
    )
    watchdogResult.value = res
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function rollbackCalib(): Promise<void> {
  busy.value = 'rollback'
  try {
    await api('/api/calibration/rollback', 'POST')
    emit('refresh')
    message.success('已回退到上一次手眼标定')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}
</script>

<style scoped>
.he6-root {
  display: flex;
  flex-direction: column;
  gap: 18px;
}

.he6-topbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
  padding: 0 0 14px;
  background: transparent;
  border: none;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
  border-radius: 0;
  box-shadow: none;
}

.he6-page-title {
  font-size: 16px;
  font-weight: 600;
  color: var(--text, #0f172a);
  letter-spacing: -0.01em;
}

.he6-status-group {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}

.he6-badge {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 3px 10px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.01em;
}

.he6-badge-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}

.he6-badge.ok {
  background: #ecfdf5;
  color: #15803d;
  border: 1px solid #bbf7d0;
}

.he6-badge.running {
  background: #eff6ff;
  color: #1d4ed8;
  border: 1px solid #bfdbfe;
}

.he6-badge.legacy {
  background: #f0f9ff;
  color: #0369a1;
  border: 1px solid #bae6fd;
}

.he6-badge.idle {
  background: #f1f5f9;
  color: #475569;
  border: 1px solid #e2e8f0;
}

.he6-subtitle {
  font-size: 12.5px;
  color: var(--text-secondary, #475569);
}

.he6-subtitle.active {
  color: #1d4ed8;
  font-weight: 500;
}

.he6-top-actions {
  display: flex;
  align-items: center;
  gap: 8px;
}

.he6-link-btn {
  border: none;
  background: transparent;
  color: var(--text-secondary, #64748b);
  font-size: 12px;
  cursor: pointer;
  padding: 3px 6px;
  border-radius: 6px;
  transition: color 0.15s ease, background 0.15s ease;
}

.he6-link-btn:hover {
  color: var(--text, #0f172a);
  background: rgba(15, 23, 42, 0.05);
}

.he6-inline-action {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  border: none;
  background: transparent;
  color: var(--text-secondary, #475569);
  font-size: 12px;
  font-weight: 500;
  text-decoration: none;
  cursor: pointer;
  padding: 3px 7px;
  border-radius: 6px;
  transition: color 0.15s ease, background 0.15s ease;
}

.he6-inline-action:hover:not(:disabled) {
  color: var(--text, #0f172a);
  background: rgba(15, 23, 42, 0.05);
}

.he6-inline-action:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.he6-notice {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 9px 14px;
  border-radius: 12px;
  font-size: 12.5px;
}

.he6-notice.ok {
  background: #f0fdf4;
  border: 1px solid #bbf7d0;
  color: #166534;
}

.he6-notice.warn {
  background: #fffbeb;
  border: 1px solid #fde68a;
  color: #92400e;
}

.he6-notice-close {
  border: none;
  background: transparent;
  color: inherit;
  font-size: 16px;
  line-height: 1;
  cursor: pointer;
  opacity: 0.7;
}

.he6-notice-action {
  border: 1px solid rgba(146, 64, 14, 0.28);
  background: rgba(255, 255, 255, 0.75);
  color: #92400e;
  font-size: 12px;
  font-weight: 500;
  padding: 2px 10px;
  border-radius: 999px;
  cursor: pointer;
  flex-shrink: 0;
  transition: background 0.15s ease;
}

.he6-notice-action:hover {
  background: #ffffff;
}

.he6-grid {
  display: grid;
  grid-template-columns: minmax(0, 1.24fr) minmax(320px, 0.96fr);
  gap: 28px;
  align-items: start;
}

.he6-side {
  display: flex;
  flex-direction: column;
  gap: 0;
}

.he6-card {
  background: transparent;
  border: none;
  border-radius: 0;
  box-shadow: none;
  padding: 0;
  display: flex;
  flex-direction: column;
  gap: 11px;
}

.he6-side > .he6-card {
  padding: 16px 0;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.he6-side > .he6-card:first-child {
  padding-top: 0;
}

.he6-side > .he6-card:last-child {
  padding-bottom: 0;
  border-bottom: none;
}

.he6-card-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.he6-head-left {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
}

.he6-card-head-right {
  display: flex;
  align-items: center;
  gap: 4px;
  flex-shrink: 0;
}

.he6-step-dot {
  width: 20px;
  height: 20px;
  border-radius: 999px;
  background: #f1f5f9;
  color: #334155;
  font-size: 11.5px;
  font-weight: 700;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}

.he6-step-dot.done {
  background: #dcfce7;
  color: #15803d;
}

.he6-card-title {
  font-size: 13.5px;
  font-weight: 600;
  color: var(--text, #0f172a);
}

.he6-time {
  font-size: 12px;
  color: var(--text-tertiary, #94a3b8);
  font-variant-numeric: tabular-nums;
}

.he6-chip,
.he6-tag-pill {
  font-size: 11px;
  font-weight: 600;
  padding: 1px 8px;
  border-radius: 999px;
  font-variant-numeric: tabular-nums;
}

.he6-chip.ok,
.he6-tag-pill.ok {
  background: #ecfdf5;
  color: #15803d;
}

.he6-chip.idle,
.he6-tag-pill.idle {
  background: #f1f5f9;
  color: #64748b;
}

.he6-viewport {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
  border: 1px solid rgba(15, 23, 42, 0.08);
  border-radius: 10px;
  overflow: hidden;
  display: flex;
  align-items: center;
  justify-content: center;
}

.he6-viewport.clickable {
  cursor: crosshair;
}

.he6-pin-svg {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  pointer-events: none;
}

.he6-pick-hint {
  position: absolute;
  left: 10px;
  bottom: 10px;
  padding: 3px 9px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.56);
  color: rgba(248, 250, 252, 0.92);
  font-size: 11.5px;
  pointer-events: none;
  backdrop-filter: blur(4px);
}

.he6-pin-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 11.5px;
  font-weight: 600;
  color: #6b21a8;
  background: #faf5ff;
  border: 1px solid #e9d5ff;
  border-radius: 999px;
  padding: 1px 8px;
}

.he6-pin-clear {
  border: none;
  background: transparent;
  color: inherit;
  font-size: 14px;
  line-height: 1;
  cursor: pointer;
  padding: 0;
  opacity: 0.7;
}

.he6-pin-clear:hover {
  opacity: 1;
}

.he6-video {
  width: 100%;
  height: 100%;
  object-fit: contain;
  display: block;
}

.he6-empty {
  color: #94a3b8;
  font-size: 13px;
  padding: 16px;
  text-align: center;
}

.he6-run-overlay {
  position: absolute;
  top: 10px;
  left: 10px;
  right: 10px;
  display: flex;
  justify-content: center;
  pointer-events: none;
}

.he6-run-pill {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  padding: 5px 12px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.82);
  color: #f8fafc;
  font-size: 12px;
  font-weight: 500;
  backdrop-filter: blur(6px);
}

.he6-dot-pulse {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #38bdf8;
  animation: he6-pulse 1.2s ease-in-out infinite;
}

@keyframes he6-pulse {
  0%, 100% { opacity: 1; transform: scale(1); }
  50% { opacity: 0.4; transform: scale(0.82); }
}

.he6-stage-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}

.he6-pose-readout {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  color: var(--text, #0f172a);
}

.he6-pose-label {
  color: var(--text-tertiary, #94a3b8);
}

.he6-muted {
  color: var(--text-tertiary, #94a3b8);
}

.he6-mono {
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
}

.he6-foot-btns {
  display: flex;
  align-items: center;
  gap: 8px;
}

.he6-brief-tip {
  margin: 0;
  font-size: 12px;
  line-height: 1.45;
  color: var(--text-secondary, #64748b);
}

.he6-primary-cta {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.he6-progress-box {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 9px 11px;
  border-radius: 10px;
  background: #eff6ff;
  border: 1px solid #bfdbfe;
}

.he6-progress-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.he6-progress-msg {
  font-size: 12px;
  font-weight: 500;
  color: #1e3a8a;
}

.he6-hint-line {
  font-size: 12px;
  padding: 7px 10px;
  border-radius: 9px;
}

.he6-hint-line.warn {
  background: #fffbeb;
  color: #92400e;
  border: 1px solid #fde68a;
}

.he6-error-box {
  font-size: 12px;
  line-height: 1.5;
  padding: 9px 11px;
  border-radius: 10px;
  background: #fef2f2;
  border: 1px solid #fecaca;
  color: #b91c1c;
}

.he6-telemetry-strip {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  background: var(--surface-muted, #f8fafc);
  border: 1px solid rgba(15, 23, 42, 0.06);
  border-radius: 10px;
  overflow: hidden;
}

.he6-metric {
  padding: 8px 8px;
  display: flex;
  flex-direction: column;
  gap: 2px;
  border-right: 1px solid rgba(15, 23, 42, 0.055);
}

.he6-metric:last-child {
  border-right: none;
}

.he6-metric-k {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 11px;
  color: var(--text-tertiary, #94a3b8);
}

.he6-metric-v {
  font-size: 12.5px;
  font-weight: 600;
  color: var(--text, #0f172a);
  font-family: var(--font-mono, ui-monospace, SFMono-Regular, Menlo, Consolas, monospace);
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.he6-metric-v.good {
  color: #15803d;
}

.he6-sag-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}

.he6-sag-slot {
  padding: 9px 10px;
  border-radius: 10px;
  border: 1px solid rgba(15, 23, 42, 0.08);
  background: var(--surface-muted, #f8fafc);
  display: flex;
  flex-direction: column;
  gap: 7px;
}

.he6-sag-slot.filled {
  background: #f0fdf4;
  border-color: #bbf7d0;
}

.he6-sag-top {
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.he6-sag-name {
  font-size: 12px;
  font-weight: 600;
  color: var(--text, #0f172a);
}

.he6-sag-val {
  font-size: 11px;
  color: var(--text-secondary, #64748b);
}

.he6-sag-summary {
  display: flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  font-size: 11.5px;
  font-weight: 500;
  color: #15803d;
  background: #f0fdf4;
  border: 1px solid #bbf7d0;
  border-radius: 9px;
  padding: 6px 10px;
}

.he6-sep {
  opacity: 0.45;
}

.he6-verify-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.he6-verify-res {
  font-size: 11.5px;
  color: var(--text-secondary, #475569);
  background: var(--surface-muted, #f8fafc);
  border: 1px solid rgba(15, 23, 42, 0.06);
  border-radius: 9px;
  padding: 6px 10px;
}

@media (max-width: 980px) {
  .he6-grid {
    grid-template-columns: 1fr;
    gap: 20px;
  }
}

@media (max-width: 600px) {
  .he6-topbar {
    padding: 0 0 12px;
  }

  .he6-pick-hint {
    display: none;
  }

  .he6-telemetry-strip {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }

  .he6-metric:nth-child(2) {
    border-right: none;
  }

  .he6-metric:nth-child(1),
  .he6-metric:nth-child(2) {
    border-bottom: 1px solid rgba(15, 23, 42, 0.055);
  }

  .he6-sag-grid {
    grid-template-columns: 1fr;
  }
}

.he6-card.step-active .he6-step-dot:not(.done) {
  background: #0f172a;
  color: #ffffff;
}

.he6-pin-pulse {
  transform-box: fill-box;
  transform-origin: center;
  animation: he6PinPulse 1.6s ease-out infinite;
}

@keyframes he6PinPulse {
  0% { transform: scale(0.75); opacity: 0.9; }
  100% { transform: scale(1.45); opacity: 0; }
}

.he6-progress-meta {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
}

.he6-step-counter {
  font-size: 11px;
  font-weight: 600;
  color: #0f172a;
  background: rgba(15, 23, 42, 0.07);
  padding: 1px 7px;
  border-radius: 999px;
  flex-shrink: 0;
}

.he6-qdot {
  display: inline-block;
  width: 6px;
  height: 6px;
  border-radius: 50%;
  flex-shrink: 0;
  background: #94a3b8;
}

.he6-qdot.good { background: #16a34a; }
.he6-qdot.warn { background: #d97706; }
.he6-qdot.bad { background: #dc2626; }

.he6-metric-v.warn { color: #b45309; }
.he6-metric-v.bad { color: #dc2626; }

.he6-sag-panel {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.he6-touch-chips {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
}

.he6-touch-chip {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 1px;
  padding: 5px 6px;
  border-radius: 8px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.06);
}

.he6-touch-k {
  font-size: 10.5px;
  color: #64748b;
}

.he6-touch-v {
  font-size: 11.5px;
  font-weight: 600;
  color: #0f172a;
}

.he6-sag-pills {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
}

.he6-sag-pill {
  font-size: 11px;
  font-weight: 500;
  color: #334155;
  background: #f1f5f9;
  border: 1px solid rgba(15, 23, 42, 0.06);
  border-radius: 999px;
  padding: 2px 9px;
}

.he6-sag-pill.accent {
  color: #15803d;
  background: #f0fdf4;
  border-color: #bbf7d0;
  font-weight: 600;
}

.he6-hover-seg {
  display: inline-flex;
  padding: 2px;
  border-radius: 8px;
  background: #f1f5f9;
  border: 1px solid rgba(15, 23, 42, 0.06);
}

.he6-seg-btn {
  border: none;
  background: transparent;
  padding: 2px 8px;
  border-radius: 6px;
  font-size: 11.5px;
  font-weight: 500;
  color: #64748b;
  cursor: pointer;
  transition: background 0.15s ease, color 0.15s ease, box-shadow 0.15s ease;
}

.he6-seg-btn.active {
  background: #ffffff;
  color: #0f172a;
  font-weight: 600;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.08);
}

.he6-verify-card {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 7px 10px;
  border-radius: 9px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.06);
  font-size: 11.5px;
}

.he6-verify-coords {
  display: flex;
  align-items: center;
  gap: 8px;
  color: #334155;
  min-width: 0;
}

.he6-verify-time {
  color: #94a3b8;
}

.he6-verify-err {
  font-size: 11px;
  font-weight: 600;
  padding: 2px 8px;
  border-radius: 999px;
  white-space: nowrap;
}

.he6-verify-err.good {
  color: #15803d;
  background: #dcfce7;
}

.he6-verify-err.warn {
  color: #b45309;
  background: #fef3c7;
}

.he6-verify-err.bad {
  color: #dc2626;
  background: #fee2e2;
}

</style>
