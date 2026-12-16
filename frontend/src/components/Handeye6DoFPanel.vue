<template>
  <div class="he6-root">
    <!-- 顶部状态条：模式状态 + 自检/回滚/高级切换 -->
    <div class="he6-topbar">
      <div class="he6-status-group">
        <span class="he6-badge" :class="modeBadgeClass">{{ modeBadgeText }}</span>
        <span class="he6-subtitle">{{ modeSubtitle }}</span>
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

    <!-- 相机漂移自检提示条（仅触发或刚检查后展示） -->
    <div v-if="watchdogResult" class="he6-notice" :class="watchdogResult.drifted ? 'warn' : 'ok'">
      <span>
        {{
          watchdogResult.drifted
            ? watchdogResult.warning
            : watchdogResult.checked
              ? `相机视角正常（相对标定基准偏移 ${watchdogResult.shift_px ?? 0} px）`
              : watchdogResult.warning || '未检测到固定爪轮廓，请回到扫描位重试'
        }}
      </span>
      <button type="button" class="he6-notice-close" aria-label="关闭提示" @click="watchdogResult = null">&times;</button>
    </div>

    <!-- 主体双栏布局：左视口，右三步极简卡片 -->
    <div class="he6-grid">
      <!-- 左侧：腕部相机与 ChArUco 角点实时视口 -->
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
            <a-radio-button value="preview" :disabled="!previewTs">角点检测</a-radio-button>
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
            <span>{{ cameraDevice ? '等待相机画面...' : '尚未配置腕部相机，请先在「设置」页选择设备' }}</span>
          </div>

          <!-- 点击画布选点验收准星覆盖层 -->
          <svg
            v-if="verifyPin && !isAutoRunning"
            class="he6-pin-svg"
            :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
            preserveAspectRatio="xMidYMid meet"
          >
            <circle :cx="verifyPin.u" :cy="verifyPin.v" r="10" fill="none" stroke="#9333ea" stroke-width="2.4" />
            <line :x1="verifyPin.u - 16" :y1="verifyPin.v" :x2="verifyPin.u + 16" :y2="verifyPin.v" stroke="#9333ea" stroke-width="1.8" />
            <line :x1="verifyPin.u" :y1="verifyPin.v - 16" :x2="verifyPin.u" :y2="verifyPin.v + 16" stroke="#9333ea" stroke-width="1.8" />
            <circle :cx="verifyPin.u" :cy="verifyPin.v" r="2.6" fill="#9333ea" />
            <text
              :x="Math.min((calib.image_width || 640) - 135, verifyPin.u + 14)"
              :y="Math.max(20, verifyPin.v - 10)"
              fill="#9333ea"
              font-size="13"
              font-weight="700"
              stroke="#ffffff"
              stroke-width="3.5"
              paint-order="stroke"
            >({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</text>
          </svg>

          <!-- 自动标定进行中的浮层进度条 -->
          <div v-if="isAutoRunning" class="he6-run-overlay">
            <div class="he6-run-pill">
              <span class="he6-dot-pulse" />
              <span>{{ autoStatus.current_label || '采集中' }}</span>
              <span class="he6-mono">{{ autoStatus.current_idx }}/{{ autoStatus.total_poses || 14 }}</span>
              <span v-if="autoStatus.valid_views > 0" class="he6-mono">· 有效 {{ autoStatus.valid_views }} 帧</span>
            </div>
          </div>
        </div>

        <!-- 视口底部：实时坐标 + 扫描位快捷操作 -->
        <div class="he6-stage-foot">
          <div class="he6-pose-readout">
            <span class="he6-pose-label">当前爪尖</span>
            <span v-if="robot.pose" class="he6-mono">
              ({{ robot.pose.x_mm }}, {{ robot.pose.y_mm }}, {{ robot.pose.z_mm }}) mm
            </span>
            <span v-else class="he6-muted">未连接机械臂</span>
          </div>
          <div class="he6-foot-btns">
            <a-button
              size="small"
              :disabled="!robot.connected || isAutoRunning"
              :loading="busy === 'save_scan'"
              @click="saveScanPose"
            >
              <template #icon><SaveOutlined /></template>
              设为扫描位
            </a-button>
            <a-button
              size="small"
              :disabled="!robot.connected || robot.teach_mode || !calib.scan_ticks || isAutoRunning"
              :loading="busy === 'goto_scan'"
              @click="gotoScanPose"
            >
              <template #icon><HomeOutlined /></template>
              回扫描位
            </a-button>
          </div>
        </div>
      </section>

      <!-- 右侧：3 张清晰操作卡 -->
      <aside class="he6-side">
        <!-- 卡片 1：一键 6-DoF 自动标定 -->
        <section class="he6-card">
          <div class="he6-card-head">
            <div class="he6-head-left">
              <span class="he6-step-dot" :class="{ done: is6DoF }">1</span>
              <span class="he6-card-title">一键 6-DoF 自动标定</span>
            </div>
            <span v-if="calib.updated_at && is6DoF" class="he6-time">{{ calib.updated_at }}</span>
          </div>

          <p class="he6-desc">
            将 A4 标定板平放于机械臂正前方桌面，机械臂自动采集多视角并联合解算内参与腕部外参。换桌或倾斜桌面时由深度相机实时自适应，仅拆装或碰歪摄像头时需重跑。
          </p>

          <!-- 准备工具行：下载标定板 + 预览检测 -->
          <div class="he6-prep-row">
            <a
              class="he6-pdf-link"
              href="/api/calibration/charuco/board-pdf"
              download="so101_charuco_A4.pdf"
            >
              <DownloadOutlined />
              <span>下载 A4 标定板（9×6 · 30mm）</span>
            </a>
            <a-button
              size="small"
              :disabled="!cameraDevice || isAutoRunning"
              :loading="busy === 'preview'"
              @click="checkBoardLive"
            >
              <template #icon><ScanOutlined /></template>
              检测标定板
            </a-button>
          </div>

          <!-- 主按钮 / 进度 -->
          <div class="he6-primary-cta">
            <a-button
              v-if="!isAutoRunning"
              type="primary"
              block
              size="large"
              :disabled="!robot.connected || robot.teach_mode || !cameraDevice"
              :loading="busy === 'start'"
              @click="startAutoCalib"
            >
              <template #icon><ThunderboltOutlined /></template>
              {{ is6DoF ? '重新执行 18 秒一键标定' : '开始 18 秒一键自动标定' }}
            </a-button>
            <div v-else class="he6-progress-box">
              <div class="he6-progress-top">
                <span class="he6-progress-msg">{{ autoStatus.message || '正在自动采集多视角...' }}</span>
                <a-button danger size="small" :loading="busy === 'abort'" @click="abortAutoCalib">
                  安全中止
                </a-button>
              </div>
              <a-progress :percent="autoProgressPct" :show-info="false" size="small" status="active" />
            </div>
          </div>

          <div v-if="robot.teach_mode && !isAutoRunning" class="he6-hint-line warn">
            当前为卸力示教模式，请先关闭顶部「示教模式」再开始自动标定。
          </div>

          <div v-if="autoStatus.status === 'failed' && autoStatus.error" class="he6-error-box">
            {{ autoStatus.error }}
          </div>

          <!-- 标定 KPI 指标 -->
          <div v-if="is6DoF" class="he6-kpi-grid">
            <div class="he6-kpi">
              <span class="he6-kpi-k">重投影误差</span>
              <span class="he6-kpi-v" :class="{ good: (calib.metrics?.reproj_mean_px ?? 9) <= 1.2 }">
                {{ calib.metrics?.reproj_mean_px != null ? `${calib.metrics.reproj_mean_px.toFixed(2)} px` : '--' }}
              </span>
            </div>
            <div class="he6-kpi">
              <span class="he6-kpi-k">3D 一致性</span>
              <span class="he6-kpi-v" :class="{ good: (calib.metrics?.board_pos_std_mm ?? 9) <= 1.8 }">
                {{ calib.metrics?.board_pos_std_mm != null ? `${calib.metrics.board_pos_std_mm.toFixed(2)} mm` : '--' }}
              </span>
            </div>
            <div class="he6-kpi">
              <span class="he6-kpi-k">深度 Z 偏置</span>
              <span class="he6-kpi-v">
                {{ calib.depth_z_bias_mm != null ? `${calib.depth_z_bias_mm >= 0 ? '+' : ''}${calib.depth_z_bias_mm.toFixed(1)} mm` : '0.0 mm' }}
              </span>
            </div>
            <div class="he6-kpi">
              <span class="he6-kpi-k">当前桌面 Z</span>
              <span class="he6-kpi-v">
                {{ calib.surface_z_mm != null ? `${calib.surface_z_mm.toFixed(1)} mm` : '--' }}
              </span>
            </div>
          </div>
        </section>

        <!-- 卡片 2：机身下垂消零（装机仅做 1 次，支持一键全自动触板） -->
        <section class="he6-card">
          <div class="he6-card-head">
            <div class="he6-head-left">
              <span class="he6-step-dot" :class="{ done: Boolean(calib.sag_model?.calibrated) }">2</span>
              <span class="he6-card-title">机身下垂消零</span>
              <span class="he6-tag-pill" :class="calib.sag_model?.calibrated ? 'ok' : 'idle'">
                {{ calib.sag_model?.calibrated ? '已生效 · 永久复用' : '装机仅需 1 次' }}
              </span>
            </div>
            <div class="he6-card-head-right">
              <button
                type="button"
                class="he6-link-btn"
                @click="showManualSag = !showManualSag"
              >
                {{ showManualSag ? '收起手动' : '手动录点' }}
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

          <p class="he6-desc">
            自动闭合夹爪并温和下探轻触桌面近左、近右、远中 3 点，检测到轻触即刻抬起，消除前后左右倾角偏置与远伸下垂。
          </p>

          <a-button
            type="primary"
            block
            :disabled="!is6DoF || !robot.connected || robot.teach_mode || isAutoRunning"
            :loading="busy === 'sag_auto'"
            @click="autoProbeSag"
          >
            <template #icon><AimOutlined /></template>
            {{ calib.sag_model?.calibrated ? '重新自动触板消零（约 10 秒）' : '一键自动触板消零（约 10 秒）' }}
          </a-button>

          <div v-if="calib.sag_model?.calibrated" class="he6-sag-summary">
            径向补偿斜率 <strong>{{ (calib.sag_model.k_sag * 100).toFixed(1) }} mm / 100mm</strong>
            · 基准偏置 <strong>{{ calib.sag_model.c0_mm >= 0 ? '+' : '' }}{{ calib.sag_model.c0_mm.toFixed(1) }} mm</strong>
          </div>

          <!-- 手动录点回退（默认收起，修正按钮对比度） -->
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

        <!-- 卡片 3：点图直观精度验收 -->
        <section class="he6-card">
          <div class="he6-card-head">
            <div class="he6-head-left">
              <span class="he6-step-dot" :class="{ done: Boolean(verifyResult) }">3</span>
              <span class="he6-card-title">点图精度验收</span>
            </div>
            <button
              v-if="verifyPin"
              type="button"
              class="he6-link-btn"
              @click="verifyPin = null"
            >
              清除选点
            </button>
          </div>

          <p class="he6-desc">
            在左侧扫描位画面中<strong>点击任意棋盘格角点或桌面物体</strong>，再点击「飞往选中点」目视核对闭合爪尖是否精准悬停正上方。
          </p>

          <div v-if="verifyPin" class="he6-pin-banner">
            已选目标点 <strong class="he6-mono">({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</strong>
          </div>

          <div class="he6-verify-row">
            <a-select v-model:value="verifyHoverMm" size="middle" style="width: 132px; flex: 0 0 132px">
              <a-select-option :value="10">悬停 +10mm</a-select-option>
              <a-select-option :value="20">悬停 +20mm</a-select-option>
              <a-select-option :value="0">贴桌 +0mm</a-select-option>
            </a-select>
            <a-button
              type="primary"
              style="flex: 1"
              :disabled="!is6DoF || !verifyPin || !robot.connected || robot.teach_mode || isAutoRunning"
              :loading="busy === 'verify_pin'"
              @click="verifySelectedPin"
            >
              <template #icon><SendOutlined /></template>
              飞往选中点
            </a-button>
          </div>

          <div v-if="verifyResult" class="he6-verify-res">
            目标 ({{ verifyResult.target.x_mm }}, {{ verifyResult.target.y_mm }}, {{ verifyResult.target.z_mm }}) mm
            · 实到 ({{ verifyResult.achieved.x_mm }}, {{ verifyResult.achieved.y_mm }}, {{ verifyResult.achieved.z_mm }}) mm
            · 耗时 {{ verifyResult.elapsed_s }}s
          </div>
        </section>
      </aside>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Popconfirm as APopconfirm,
  Progress as AProgress,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Select as ASelect,
  SelectOption as ASelectOption,
} from 'ant-design-vue'
import {
  AimOutlined,
  DownloadOutlined,
  HomeOutlined,
  RollbackOutlined,
  SafetyCertificateOutlined,
  SaveOutlined,
  ScanOutlined,
  SendOutlined,
  ThunderboltOutlined,
} from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import { useSmartPoll } from '../composables/useSmartPoll'
import type { Auto6DoFStatus, CalibrationStateResponse } from '../types'

const props = defineProps<{
  calib: CalibrationStateResponse['calibration']
  robot: CalibrationStateResponse['robot']
  cameraDevice: string
  cameraResolution: string
  cameraRotation: number
  hasBackup: boolean
  initialAuto6dof?: Auto6DoFStatus
  active: boolean
}>()

const emit = defineEmits<{
  (e: 'refresh'): void
  (e: 'switch-legacy'): void
}>()

const { message } = AntApp.useApp()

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
  if (is6DoF.value) return '6-DoF 自适应 · 已生效'
  if (props.calib.calibrated) return '旧版 5 点标定生效中'
  return '尚未标定'
})

const modeSubtitle = computed(() => {
  if (isAutoRunning.value) return '机械臂自动采集多视角中，请勿触碰标定板'
  if (is6DoF.value) return '换桌、倾斜桌面或调整扫描位均自动适配，无需重标'
  if (props.calib.calibrated) return '可一键升级至 6-DoF 自动标定，原有标定将自动备份支持回退'
  return '只需 18 秒一键自动标定 + 首次 2 点下垂消零'
})

const stageTitle = computed(() => {
  if (isAutoRunning.value) return 'ChArUco 自动采集视角'
  return stageMode.value === 'preview' ? 'ChArUco 角点检测' : '腕部实时画面'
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
        message.success(res.auto6dof.message || '6-DoF 自动标定完成')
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
    message.info('已启动 6-DoF 自动标定，机械臂将依次采集多视角')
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

async function saveScanPose(): Promise<void> {
  busy.value = 'save_scan'
  try {
    const res = await api<{ warning?: string }>('/api/calibration/scan-pose/save', 'POST')
    emit('refresh')
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success(is6DoF.value ? '扫描位已更新并自动刷新实时单应' : '已保存扫描位')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function gotoScanPose(): Promise<void> {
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
  gap: 14px;
}

.he6-topbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
  padding: 12px 16px;
  background: #ffffff;
  border: 1px solid #e5e7eb;
  border-radius: 12px;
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
  padding: 3px 10px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.01em;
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
  font-size: 13px;
  color: #64748b;
}

.he6-top-actions {
  display: flex;
  align-items: center;
  gap: 8px;
}

.he6-link-btn {
  border: none;
  background: transparent;
  color: #64748b;
  font-size: 12px;
  cursor: pointer;
  padding: 4px 6px;
  border-radius: 6px;
  transition: color 0.15s ease, background 0.15s ease;
}

.he6-link-btn:hover {
  color: #0f172a;
  background: #f1f5f9;
}

.he6-notice {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 10px 14px;
  border-radius: 10px;
  font-size: 13px;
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

.he6-grid {
  display: grid;
  grid-template-columns: minmax(0, 1.18fr) minmax(320px, 1fr);
  gap: 14px;
  align-items: start;
}

.he6-side {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.he6-card {
  background: #ffffff;
  border: 1px solid #e5e7eb;
  border-radius: 12px;
  padding: 16px;
  display: flex;
  flex-direction: column;
  gap: 12px;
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
  width: 22px;
  height: 22px;
  border-radius: 999px;
  background: #f1f5f9;
  color: #334155;
  font-size: 12px;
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
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
}

.he6-time {
  font-size: 12px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.he6-chip {
  font-size: 11px;
  font-weight: 600;
  padding: 2px 8px;
  border-radius: 999px;
  font-variant-numeric: tabular-nums;
}

.he6-chip.ok {
  background: #ecfdf5;
  color: #15803d;
}

.he6-chip.idle {
  background: #f1f5f9;
  color: #64748b;
}

.he6-tag-pill {
  font-size: 11px;
  font-weight: 500;
  padding: 2px 8px;
  border-radius: 999px;
}

.he6-tag-pill.ok {
  background: #ecfdf5;
  color: #15803d;
}

.he6-tag-pill.idle {
  background: #f1f5f9;
  color: #64748b;
}

.he6-viewport {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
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

.he6-pin-banner {
  font-size: 12.5px;
  color: #6b21a8;
  background: #faf5ff;
  border: 1px solid #e9d5ff;
  border-radius: 8px;
  padding: 7px 10px;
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
  top: 12px;
  left: 12px;
  right: 12px;
  display: flex;
  justify-content: center;
  pointer-events: none;
}

.he6-run-pill {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  padding: 6px 12px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.82);
  color: #f8fafc;
  font-size: 12px;
  font-weight: 500;
  backdrop-filter: blur(6px);
}

.he6-dot-pulse {
  width: 8px;
  height: 8px;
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
  padding-top: 4px;
}

.he6-pose-readout {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: #334155;
}

.he6-pose-label {
  color: #64748b;
}

.he6-muted {
  color: #94a3b8;
}

.he6-mono {
  font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
  font-variant-numeric: tabular-nums;
}

.he6-foot-btns {
  display: flex;
  align-items: center;
  gap: 8px;
}

.he6-desc {
  margin: 0;
  font-size: 12.5px;
  line-height: 1.55;
  color: #64748b;
}

.he6-prep-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
  padding: 9px 12px;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  border-radius: 9px;
}

.he6-pdf-link {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 12.5px;
  font-weight: 500;
  color: #1677ff;
  text-decoration: none;
}

.he6-pdf-link:hover {
  text-decoration: underline;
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
  padding: 10px 12px;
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
  font-size: 12.5px;
  font-weight: 500;
  color: #1e3a8a;
}

.he6-hint-line {
  font-size: 12px;
  padding: 8px 10px;
  border-radius: 8px;
}

.he6-hint-line.warn {
  background: #fffbeb;
  color: #92400e;
  border: 1px solid #fde68a;
}

.he6-error-box {
  font-size: 12.5px;
  line-height: 1.5;
  padding: 10px 12px;
  border-radius: 9px;
  background: #fef2f2;
  border: 1px solid #fecaca;
  color: #b91c1c;
}

.he6-kpi-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}

.he6-kpi {
  padding: 9px 11px;
  border-radius: 9px;
  background: #f8fafc;
  border: 1px solid #f1f5f9;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.he6-kpi-k {
  font-size: 11.5px;
  color: #64748b;
}

.he6-kpi-v {
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.he6-kpi-v.good {
  color: #15803d;
}

.he6-sag-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 10px;
}

.he6-sag-slot {
  padding: 10px 11px;
  border-radius: 9px;
  border: 1px solid #e2e8f0;
  background: #f8fafc;
  display: flex;
  flex-direction: column;
  gap: 8px;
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
  font-size: 12.5px;
  font-weight: 600;
  color: #0f172a;
}

.he6-sag-val {
  font-size: 11.5px;
  color: #64748b;
}

.he6-sag-summary {
  font-size: 12px;
  color: #15803d;
  background: #f0fdf4;
  border: 1px solid #bbf7d0;
  border-radius: 8px;
  padding: 7px 10px;
}

.he6-verify-row {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}

.he6-verify-res {
  font-size: 12px;
  color: #475569;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  border-radius: 8px;
  padding: 8px 10px;
  font-variant-numeric: tabular-nums;
}

@media (max-width: 980px) {
  .he6-grid {
    grid-template-columns: 1fr;
  }
}

@media (max-width: 600px) {
  .he6-topbar {
    padding: 10px 12px;
  }

  .he6-card {
    padding: 12px;
  }

  .he6-sag-grid {
    grid-template-columns: 1fr;
  }
}
</style>
