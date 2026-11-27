<template>
  <AppHeader
    :connected="robot.connected"
    :status-text="calib.calibrated ? '已完成手眼标定' : (robot.connected ? '串口已连接' : '未连接')"
  >
    <a-button size="small" danger :loading="busy === 'reset'" @click="resetAll">
      清空标定
    </a-button>
  </AppHeader>

  <main class="page calib-page">
    <a-card :bordered="false" size="small" class="step-card">
      <a-steps :current="currentStep" size="small">
        <a-step title="1. 扫描位与拍图" />
        <a-step title="2. 采点 (P1~P4 + P0)" />
        <a-step title="3. 解算矩阵" />
        <a-step title="4. 飞往验收 & 消除残差" />
      </a-steps>
    </a-card>

    <div class="calib-layout">
      <!-- 左侧：实时腕部画面 / 标定交互画布 -->
      <section class="canvas-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">{{ showLive ? '实时画面' : '标定画布' }}</span>
              <span v-if="!showLive && pickingPoint" class="pick-banner">
                点击图中 <strong>{{ pickingPoint }}</strong> 十字中心
                <a
                  v-if="calib.calibrated"
                  class="cancel-pick"
                  @click.prevent="pickingPoint = null"
                >完成选点</a>
              </span>
              <span v-else-if="!showLive && calib.calibrated" class="live-tcp">
                点击图中任意处预测并验收
              </span>
            </div>
          </template>
          <template #extra>
            <a-space :size="8">
              <a-radio-group
                :value="showLive ? 'live' : 'snapshot'"
                size="small"
                @change="(e: any) => { if (e.target.value === 'live' || hasSnapshot) showLive = e.target.value === 'live' }"
              >
                <a-radio-button value="live">实时</a-radio-button>
                <a-radio-button value="snapshot" :disabled="!hasSnapshot">标定图</a-radio-button>
              </a-radio-group>
              <a-button size="small" type="primary" :loading="busy === 'capture'" @click="captureSnapshot">
                拍摄标定图
              </a-button>
            </a-space>
          </template>

          <div v-if="showLive" class="stage-wrap">
            <img
              v-if="liveStreamUrl"
              :src="liveStreamUrl"
              alt="腕部相机实时画面"
              class="stage-img"
            >
            <div v-else class="stage-empty">
              未配置腕部相机，请先前往 <RouterLink to="/camera">相机</RouterLink> 页面选择设备
            </div>
          </div>

          <div v-else class="stage-wrap interactive" @click="onCanvasClick">
            <img
              ref="snapshotImgEl"
              :src="snapshotUrl"
              alt="手眼标定图"
              class="stage-img"
              draggable="false"
            >
            <svg
              class="overlay-svg"
              :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
              preserveAspectRatio="xMidYMid meet"
            >
              <!-- P1..P4 连线多边形 -->
              <polygon
                v-if="quadPolygonPoints"
                :points="quadPolygonPoints"
                fill="rgba(22, 119, 255, 0.08)"
                stroke="#1677ff"
                stroke-width="1.5"
                stroke-dasharray="5 4"
              />
              <!-- 已标定的 5 个靶点 -->
              <g v-for="pid in POINT_IDS" :key="pid">
                <template v-if="calib.points[pid]?.u != null && calib.points[pid]?.v != null">
                  <circle
                    :cx="calib.points[pid].u!"
                    :cy="calib.points[pid].v!"
                    :r="pid === pickingPoint ? 10 : 7"
                    fill="none"
                    :stroke="pointColor(pid)"
                    stroke-width="2"
                  />
                  <line
                    :x1="calib.points[pid].u! - 12"
                    :y1="calib.points[pid].v!"
                    :x2="calib.points[pid].u! + 12"
                    :y2="calib.points[pid].v!"
                    :stroke="pointColor(pid)"
                    stroke-width="1.5"
                  />
                  <line
                    :x1="calib.points[pid].u!"
                    :y1="calib.points[pid].v! - 12"
                    :x2="calib.points[pid].u!"
                    :y2="calib.points[pid].v! + 12"
                    :stroke="pointColor(pid)"
                    stroke-width="1.5"
                  />
                  <text
                    :x="calib.points[pid].u! + 10"
                    :y="calib.points[pid].v! - 8"
                    :fill="pointColor(pid)"
                    font-size="14"
                    font-weight="700"
                    stroke="#ffffff"
                    stroke-width="3"
                    paint-order="stroke"
                  >{{ pid }}</text>
                </template>
              </g>
              <!-- 验收模式点击预测点 -->
              <g v-if="verifyPin">
                <circle :cx="verifyPin.u" :cy="verifyPin.v" r="9" fill="none" stroke="#9333ea" stroke-width="2.2" />
                <circle :cx="verifyPin.u" :cy="verifyPin.v" r="2.5" fill="#9333ea" />
                <text
                  :x="verifyPin.u + 12"
                  :y="verifyPin.v - 8"
                  fill="#9333ea"
                  font-size="13"
                  font-weight="700"
                  stroke="#ffffff"
                  stroke-width="3"
                  paint-order="stroke"
                >({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</text>
              </g>
            </svg>
          </div>

          <!-- 验收与残差消除条 -->
          <div v-if="verifyPin && !showLive" class="verify-bar">
            <span class="verify-coord">
              预测坐标 <strong>({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</strong>
            </span>
            <a-space :size="8" wrap>
              <a-select v-model:value="hoverMm" size="small" style="width: 120px">
                <a-select-option :value="0">贴桌 +0mm</a-select-option>
                <a-select-option :value="5">悬停 +5mm</a-select-option>
                <a-select-option :value="10">悬停 +10mm</a-select-option>
                <a-select-option :value="15">悬停 +15mm</a-select-option>
              </a-select>
              <a-button
                size="small"
                type="primary"
                :disabled="!robot.connected || robot.teach_mode"
                :loading="busy === 'verify'"
                @click="verifyGoto(verifyPin.u, verifyPin.v)"
              >
                飞往验收
              </a-button>
              <a-button
                size="small"
                :disabled="!robot.connected"
                :loading="busy === 'refine'"
                @click="refineOffset(verifyPin.u, verifyPin.v)"
              >
                消除当前残差
              </a-button>
            </a-space>
          </div>
        </a-card>
      </section>

      <!-- 右侧：清晰 3 步流程面板 -->
      <aside class="control-col">
        <!-- 1. 扫描位与拍图 -->
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <span class="card-title">1. 扫描位与拍图</span>
          </template>
          <div class="btn-row">
            <a-button
              size="small"
              type="primary"
              ghost
              :disabled="!robot.connected"
              :loading="busy === 'save_scan'"
              @click="saveScanPose"
            >
              保存扫描位
            </a-button>
            <a-button
              size="small"
              :disabled="!robot.connected || !calib.scan_ticks || robot.teach_mode"
              :loading="busy === 'goto_scan'"
              @click="gotoScanPose"
            >
              回到扫描位
            </a-button>
            <a-button
              size="small"
              type="primary"
              :loading="busy === 'capture'"
              @click="captureSnapshot"
            >
              拍摄标定图
            </a-button>
          </div>
        </a-card>

        <!-- 2. 5 点采集表 -->
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">2. 采集靶点 (P1~P4 + P0)</span>
              <span v-if="robot.pose" class="live-tcp">
                ({{ robot.pose.x_mm }}, {{ robot.pose.y_mm }}, {{ robot.pose.z_mm }}) mm
              </span>
            </div>
          </template>

          <div class="point-list">
            <div v-for="pid in POINT_IDS" :key="pid" class="point-row">
              <div class="pt-id">
                <span class="pt-dot" :style="{ background: pointColor(pid) }" />
                <strong>{{ pid }}</strong>
                <span class="pt-hint">{{ POINT_HINTS[pid] }}</span>
              </div>
              <div class="pt-vals">
                <span class="pt-val" :class="{ ok: calib.points[pid]?.u != null }">
                  图: {{ calib.points[pid]?.u != null ? `${Math.round(calib.points[pid].u!)},${Math.round(calib.points[pid].v!)}` : '待点图' }}
                </span>
                <span class="pt-val" :class="{ ok: calib.points[pid]?.x_mm != null }">
                  臂: {{ calib.points[pid]?.x_mm != null ? `${calib.points[pid].x_mm},${calib.points[pid].y_mm}` : '待录爪尖' }}
                </span>
              </div>
              <a-space :size="4">
                <a-button
                  size="small"
                  :type="pickingPoint === pid && !showLive ? 'primary' : 'default'"
                  :disabled="!hasSnapshot"
                  @click="startPickPoint(pid)"
                >
                  点图
                </a-button>
                <a-button
                  size="small"
                  :disabled="!robot.connected"
                  :loading="busy === `robot_${pid}`"
                  @click="recordRobotPoint(pid)"
                >
                  录爪尖
                </a-button>
              </a-space>
            </div>
          </div>
        </a-card>

        <!-- 3. 解算、验收与残差清零 -->
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <span class="card-title">3. 解算与验收</span>
          </template>

          <div class="btn-row">
            <a-button
              type="primary"
              :disabled="!canSolve"
              :loading="busy === 'solve'"
              @click="solveCalibration"
            >
              解算并保存
            </a-button>
            <a-button
              :disabled="!calib.calibrated || !robot.connected || robot.teach_mode"
              :loading="busy === 'verify'"
              @click="verifyP0"
            >
              飞往 P0 验收
            </a-button>
          </div>

          <div v-if="calib.calibrated" class="result-grid">
            <div class="res-box">
              <span class="res-k">桌面高度 Z</span>
              <span class="res-v">{{ calib.surface_z_mm }} mm</span>
            </div>
            <div class="res-box">
              <span class="res-k">拟合误差</span>
              <span class="res-v">{{ calib.mean_error_mm }} mm</span>
            </div>
            <div class="res-box">
              <span class="res-k">P0 检验误差</span>
              <span class="res-v" :class="{ good: (calib.check_error_mm ?? 99) < 3.5 }">
                {{ calib.check_error_mm != null ? `${calib.check_error_mm} mm` : '未录 P0' }}
              </span>
            </div>
          </div>

          <div v-if="hasOffsetCorrection" class="offset-summary">
            已补偿残差：ΔX={{ calib.offset_dx_mm }} · ΔY={{ calib.offset_dy_mm }} · ΔZ={{ calib.offset_dz_mm }} mm
          </div>
        </a-card>
      </aside>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Card as ACard,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Select as ASelect,
  SelectOption as ASelectOption,
  Space as ASpace,
  Step as AStep,
  Steps as ASteps,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { useTeachMode } from '../composables/useTeachMode'
import { api, errorMessage } from '../api'
import type { CalibrationStateResponse, SettingsResponse } from '../types'

type PointId = 'P1' | 'P2' | 'P3' | 'P4' | 'P0'
const POINT_IDS: PointId[] = ['P1', 'P2', 'P3', 'P4', 'P0']
const POINT_HINTS: Record<PointId, string> = {
  P1: '近左',
  P2: '近右',
  P3: '远左',
  P4: '远右',
  P0: '验收',
}

const { message } = AntApp.useApp()
const { setTeachModeLocal } = useTeachMode()

const showLive = ref(true)
const pickingPoint = ref<PointId | null>('P1')
const hasSnapshot = ref(false)
const snapshotTs = ref(0)
const hoverMm = ref(10)
const busy = ref<string | null>(null)
const cameraDevice = ref('')
const cameraResolution = ref('640x480')
const cameraRotation = ref(0)
const snapshotImgEl = ref<HTMLImageElement | null>(null)
const verifyPin = ref<{ u: number; v: number; x_mm: number; y_mm: number } | null>(null)

let pollTimer: number | null = null

const calib = reactive<CalibrationStateResponse['calibration']>({
  calibrated: false,
  scan_ticks: null,
  image_width: 640,
  image_height: 480,
  surface_z_mm: null,
  table_plane: null,
  offset_dx_mm: 0,
  offset_dy_mm: 0,
  offset_dz_mm: 0,
  points: {
    P1: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P2: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P3: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P4: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P0: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
  },
  homography: null,
  mean_error_mm: null,
  check_error_mm: null,
  updated_at: null,
})

const robot = reactive<CalibrationStateResponse['robot']>({
  connected: false,
  teach_mode: false,
  ticks: {},
  pose: null,
})

const liveStreamUrl = computed(() => {
  if (!cameraDevice.value) return ''
  const [w, h] = cameraResolution.value.split('x').map(Number)
  return `/api/camera/stream?device=${encodeURIComponent(cameraDevice.value)}&width=${w || 640}&height=${h || 480}&fps=30&rotate=${cameraRotation.value}`
})

const snapshotUrl = computed(() => `/api/calibration/snapshot?t=${snapshotTs.value}`)

const canSolve = computed(() =>
  (['P1', 'P2', 'P3', 'P4'] as const).every((pid) => {
    const pt = calib.points[pid]
    return pt && pt.u != null && pt.v != null && pt.x_mm != null && pt.y_mm != null && pt.z_mm != null
  }),
)

const hasOffsetCorrection = computed(() =>
  Boolean(
    calib.calibrated
    && ((calib.offset_dx_mm ?? 0) !== 0 || (calib.offset_dy_mm ?? 0) !== 0 || (calib.offset_dz_mm ?? 0) !== 0),
  ),
)

const currentStep = computed(() => {
  if (calib.calibrated) return 3
  if (canSolve.value) return 2
  if (hasSnapshot.value) return 1
  return 0
})

const quadPolygonPoints = computed(() => {
  const order: PointId[] = ['P1', 'P2', 'P4', 'P3']
  const pts = order.map((pid) => calib.points[pid])
  if (pts.some((p) => !p || p.u == null || p.v == null)) return ''
  return pts.map((p) => `${p!.u},${p!.v}`).join(' ')
})

function pointColor(pid: PointId): string {
  if (pid === pickingPoint.value && !showLive.value) return '#ef4444'
  return pid === 'P0' ? '#16a34a' : '#1677ff'
}

function startPickPoint(pid: PointId): void {
  if (!hasSnapshot.value) {
    message.warning('请先拍摄标定图')
    return
  }
  showLive.value = false
  pickingPoint.value = pid
}

async function fetchState(): Promise<void> {
  try {
    const res = await api<CalibrationStateResponse>('/api/calibration/state')
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    setTeachModeLocal(res.robot.teach_mode, res.robot.connected)
    hasSnapshot.value = res.has_snapshot
    if (res.snapshot_ts) snapshotTs.value = res.snapshot_ts
  } catch {
    // 轮询静默忽略瞬时网络抖动
  }
}

async function loadCameraSettings(): Promise<void> {
  try {
    const s = await api<SettingsResponse>('/api/settings')
    cameraDevice.value = s.camera_device || ''
    cameraResolution.value = s.camera_resolution || '640x480'
    cameraRotation.value = s.camera_rotation || 0
  } catch {
    // ignore
  }
}

async function saveScanPose(): Promise<void> {
  busy.value = 'save_scan'
  try {
    await api('/api/calibration/scan-pose/save', 'POST')
    await fetchState()
    message.success('已保存扫描位')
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
    await fetchState()
    message.success('已回到扫描位')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function captureSnapshot(): Promise<void> {
  busy.value = 'capture'
  try {
    const res = await api<{ snapshot_ts: number; width: number; height: number }>('/api/calibration/capture', 'POST')
    snapshotTs.value = res.snapshot_ts
    hasSnapshot.value = true
    showLive.value = false
    const firstMissing = POINT_IDS.find((pid) => calib.points[pid]?.u == null)
    pickingPoint.value = firstMissing ?? (calib.calibrated ? null : 'P1')
    await fetchState()
    message.success(`标定图拍摄成功 (${res.width}×${res.height})`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function onCanvasClick(ev: MouseEvent): Promise<void> {
  const img = snapshotImgEl.value
  if (!img) return
  const rect = img.getBoundingClientRect()
  const natW = calib.image_width || img.naturalWidth || 640
  const natH = calib.image_height || img.naturalHeight || 480
  const scale = Math.min(rect.width / natW, rect.height / natH)
  const dispW = natW * scale
  const dispH = natH * scale
  const offsetX = (rect.width - dispW) / 2
  const offsetY = (rect.height - dispH) / 2
  const u = (ev.clientX - rect.left - offsetX) / scale
  const v = (ev.clientY - rect.top - offsetY) / scale
  if (u < 0 || u > natW || v < 0 || v > natH) return

  if (pickingPoint.value) {
    const pid = pickingPoint.value
    try {
      const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/pixel', 'POST', {
        point_id: pid,
        u,
        v,
      })
      Object.assign(calib, res.calibration)
      const nextMissing = POINT_IDS.find((id) => id !== pid && calib.points[id]?.u == null)
      if (nextMissing) {
        pickingPoint.value = nextMissing
      } else {
        pickingPoint.value = calib.calibrated ? null : 'P0'
      }
      message.success(`已记录 ${pid} 像素 (${Math.round(u)}, ${Math.round(v)})`)
    } catch (err) {
      message.error(errorMessage(err))
    }
    return
  }

  if (calib.calibrated) {
    try {
      const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', { u, v })
      verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
    } catch (err) {
      message.error(errorMessage(err))
    }
  }
}

async function recordRobotPoint(pid: PointId): Promise<void> {
  busy.value = `robot_${pid}`
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/robot', 'POST', {
      point_id: pid,
    })
    Object.assign(calib, res.calibration)
    message.success(`已记录 ${pid} 爪尖坐标`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function solveCalibration(): Promise<void> {
  busy.value = 'solve'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/solve', 'POST')
    Object.assign(calib, res.calibration)
    pickingPoint.value = calib.points.P0?.u == null ? 'P0' : null
    message.success(
      calib.points.P0?.u != null
        ? '已联合 P1~P4 + P0 解算完成，可点击「飞往 P0 验收」或点击画布任意处验收'
        : '标定解算完成！如需飞往 P0 验收，请先在图中点击 P0 十字中心',
    )
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function verifyGoto(u: number, v: number): Promise<void> {
  busy.value = 'verify'
  try {
    const res = await api<{ predicted: { x_mm: number; y_mm: number; z_mm: number } }>('/api/calibration/verify-goto', 'POST', {
      u,
      v,
      hover_mm: hoverMm.value,
    })
    verifyPin.value = { u, v, x_mm: res.predicted.x_mm, y_mm: res.predicted.y_mm }
    message.success(`已飞往 (${res.predicted.x_mm}, ${res.predicted.y_mm}, ${res.predicted.z_mm}) mm`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function verifyP0(): Promise<void> {
  const p0 = calib.points.P0
  if (!p0 || p0.u == null || p0.v == null) {
    if (!hasSnapshot.value) {
      message.warning('请先拍摄标定图并点选 P0 十字中心')
      return
    }
    showLive.value = false
    pickingPoint.value = 'P0'
    message.info('P0 尚未点图，请先在左侧标定图中点击 P0 十字中心')
    return
  }
  showLive.value = false
  pickingPoint.value = null
  await verifyGoto(p0.u, p0.v)
}

async function refineOffset(u: number, v: number): Promise<void> {
  busy.value = 'refine'
  try {
    const res = await api<{
      delta: { dx_mm: number; dy_mm: number; dz_mm: number }
      calibration: CalibrationStateResponse['calibration']
    }>('/api/calibration/refine-offset', 'POST', { u, v })
    Object.assign(calib, res.calibration)
    const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', { u, v })
    verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
    message.success(
      `已消除残差 ΔX=${res.delta.dx_mm}mm, ΔY=${res.delta.dy_mm}mm, ΔZ=${res.delta.dz_mm}mm`,
    )
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function resetAll(): Promise<void> {
  busy.value = 'reset'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/reset', 'POST')
    Object.assign(calib, res.calibration)
    hasSnapshot.value = false
    showLive.value = true
    verifyPin.value = null
    pickingPoint.value = 'P1'
    message.success('已清空标定数据')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

onMounted(async () => {
  await Promise.all([loadCameraSettings(), fetchState()])
  if (hasSnapshot.value) {
    showLive.value = false
    const firstMissing = POINT_IDS.find((pid) => calib.points[pid]?.u == null)
    pickingPoint.value = firstMissing ?? (calib.calibrated ? null : 'P1')
  }
  pollTimer = window.setInterval(fetchState, 600)
})

onBeforeUnmount(() => {
  if (pollTimer !== null) window.clearInterval(pollTimer)
})
</script>

<style scoped>
.calib-page {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.step-card :deep(.ant-card-body) {
  padding: 12px 16px;
}

.calib-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 410px;
  gap: 16px;
  align-items: start;
}

.control-col {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.head-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 14px;
  font-weight: 600;
  color: var(--text);
}

.live-tcp {
  font-size: 11px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.pick-banner {
  font-size: 12px;
  color: #dc2626;
  background: #fef2f2;
  padding: 2px 8px;
  border-radius: 6px;
}

.cancel-pick {
  margin-left: 8px;
  color: var(--primary);
  font-weight: 500;
}

.stage-wrap {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
  border-radius: 8px;
  overflow: hidden;
  display: flex;
  align-items: center;
  justify-content: center;
}

.stage-wrap.interactive {
  cursor: crosshair;
}

.stage-img {
  width: 100%;
  height: 100%;
  object-fit: contain;
  display: block;
  user-select: none;
}

.overlay-svg {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  pointer-events: none;
}

.stage-empty {
  color: #94a3b8;
  font-size: 13px;
}

.verify-bar {
  margin-top: 10px;
  padding: 8px 12px;
  border-radius: 8px;
  background: #f5f3ff;
  border: 1px solid #ddd6fe;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  font-size: 12px;
}

.verify-coord {
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.btn-row {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
}

.point-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.point-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 7px 10px;
  border: 1px solid var(--border);
  border-radius: 8px;
}

.pt-id {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 70px;
}

.pt-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
}

.pt-hint {
  font-size: 11px;
  color: var(--text-tertiary);
}

.pt-vals {
  display: flex;
  flex-direction: column;
  gap: 2px;
  flex: 1;
  font-size: 11px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.pt-val.ok {
  color: var(--text);
  font-weight: 500;
}

.result-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 8px;
  margin-top: 12px;
}

.res-box {
  padding: 8px;
  border-radius: 8px;
  background: var(--surface-muted);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.res-k {
  font-size: 11px;
  color: var(--text-tertiary);
}

.res-v {
  font-size: 13px;
  font-weight: 700;
  font-variant-numeric: tabular-nums;
}

.res-v.good {
  color: #16a34a;
}

.offset-summary {
  margin-top: 8px;
  font-size: 11px;
  color: var(--text-secondary);
  font-variant-numeric: tabular-nums;
}

@media (max-width: 1080px) {
  .calib-layout {
    grid-template-columns: 1fr;
  }
}
</style>
