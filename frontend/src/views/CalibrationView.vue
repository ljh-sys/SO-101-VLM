<template>
  <AppHeader
    :connected="robot.connected"
    :status-text="calib.calibrated ? '已完成手眼标定' : (robot.connected ? '串口已连接' : '未连接')"
  >
    <a-space :size="8">
      <a-button size="small" :disabled="!robot.connected" :loading="busy === 'teach'" @click="toggleTeachMode">
        {{ robot.teach_mode ? '关闭卸力示教' : '开启卸力示教' }}
      </a-button>
      <a-button size="small" danger :loading="busy === 'reset'" @click="resetAll">
        清空标定
      </a-button>
    </a-space>
  </AppHeader>

  <main class="page calib-page">
    <a-card :bordered="false" size="small" class="step-card">
      <a-steps :current="currentStep" size="small">
        <a-step title="1. 扫描位与拍图" description="高位看到全部靶点" />
        <a-step title="2. 图上点选 P1~P4" description="依次点击十字中心" />
        <a-step title="3. 爪尖实测坐标" description="卸力轻触各靶点" />
        <a-step title="4. 解算并验收" description="飞往 P0 或任意点验证" />
      </a-steps>
    </a-card>

    <div class="calib-layout">
      <!-- 左侧：实时腕部画面 / 静态标定交互画布 -->
      <section class="canvas-col">
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">
                {{ showLive ? '腕部相机实时画面（调整扫描位）' : '标定交互画布（点击十字中心）' }}
              </span>
              <a-tag v-if="!showLive && interactionMode === 'pick'" color="blue" class="mini-tag">
                当前选点：{{ activePoint }}
              </a-tag>
              <a-tag v-else-if="!showLive && interactionMode === 'verify'" color="purple" class="mini-tag">
                点击任意处预测并验收
              </a-tag>
            </div>
          </template>
          <template #extra>
            <a-space :size="6">
              <a-radio-group
                v-if="!showLive && calib.calibrated"
                v-model:value="interactionMode"
                size="small"
              >
                <a-radio-button value="pick">标定选点</a-radio-button>
                <a-radio-button value="verify">点击验收</a-radio-button>
              </a-radio-group>
              <a-button size="small" @click="showLive = !showLive" :disabled="!hasSnapshot && !showLive">
                {{ showLive ? '查看标定图' : '切回实时画面' }}
              </a-button>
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
              未配置真实腕部相机，请先前往 <RouterLink to="/camera">相机</RouterLink> 页面选择设备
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
                    :r="pid === activePoint && interactionMode === 'pick' ? 10 : 7"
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

          <div v-if="verifyPin && !showLive" class="verify-bar">
            <span>
              点击像素 ({{ verifyPin.u.toFixed(0) }}, {{ verifyPin.v.toFixed(0) }})
              → 预测桌面坐标 <strong>({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</strong>
            </span>
            <a-space :size="8">
              <a-select v-model:value="hoverMm" size="small" style="width: 105px">
                <a-select-option :value="10">悬停 +10mm</a-select-option>
                <a-select-option :value="15">悬停 +15mm</a-select-option>
                <a-select-option :value="25">悬停 +25mm</a-select-option>
              </a-select>
              <a-button
                size="small"
                type="primary"
                :disabled="!robot.connected || robot.teach_mode"
                :loading="busy === 'verify'"
                @click="verifyGoto(verifyPin.u, verifyPin.v)"
              >
                飞往该点验收
              </a-button>
            </a-space>
          </div>
        </a-card>
      </section>

      <!-- 右侧：4 步自动化控制面板 -->
      <aside class="control-col">
        <!-- Step 1: 扫描位管理 -->
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">1. 固定高位扫描位</span>
              <a-tag :color="calib.scan_ticks ? 'success' : 'default'" class="mini-tag">
                {{ calib.scan_ticks ? '已保存' : '未保存' }}
              </a-tag>
            </div>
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
              保存当前姿态为扫描位
            </a-button>
            <a-button
              size="small"
              :disabled="!robot.connected || !calib.scan_ticks || robot.teach_mode"
              :loading="busy === 'goto_scan'"
              @click="gotoScanPose"
            >
              回到扫描位
            </a-button>
          </div>
          <p class="tip-text">
            先把机械臂移到能同时看到 P1~P4 和 P0 的高位，保存扫描位后点击左上角「拍摄标定图」。
          </p>
        </a-card>

        <!-- Step 2 & 3: 5 点采集表 -->
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">2 & 3. 靶点像素与爪尖坐标</span>
              <span v-if="robot.pose" class="live-tcp">
                当前 ({{ robot.pose.x_mm }}, {{ robot.pose.y_mm }}, {{ robot.pose.z_mm }}) mm
              </span>
            </div>
          </template>
          <template #extra>
            <a-button size="small" type="link" :disabled="!robot.connected" @click="toggleTeachMode">
              {{ robot.teach_mode ? '关闭卸力' : '开启卸力' }}
            </a-button>
          </template>

          <div class="point-list">
            <div
              v-for="pid in POINT_IDS"
              :key="pid"
              class="point-row"
              :class="{ active: activePoint === pid && interactionMode === 'pick' }"
              @click="selectPoint(pid)"
            >
              <div class="pt-id">
                <span class="pt-dot" :style="{ background: pointColor(pid) }" />
                <strong>{{ pid }}</strong>
                <span class="pt-hint">{{ POINT_HINTS[pid] }}</span>
              </div>
              <div class="pt-vals">
                <span class="pt-val" :class="{ ok: calib.points[pid]?.u != null }">
                  图: {{ calib.points[pid]?.u != null ? `${Math.round(calib.points[pid].u!)},${Math.round(calib.points[pid].v!)}` : '待点击' }}
                </span>
                <span class="pt-val" :class="{ ok: calib.points[pid]?.x_mm != null }">
                  臂: {{ calib.points[pid]?.x_mm != null ? `${calib.points[pid].x_mm},${calib.points[pid].y_mm}` : '待触碰' }}
                </span>
              </div>
              <a-button
                size="small"
                :disabled="!robot.connected"
                :loading="busy === `robot_${pid}`"
                @click.stop="recordRobotPoint(pid)"
              >
                录爪尖
              </a-button>
            </div>
          </div>
        </a-card>

        <!-- Step 4: 解算与验收 -->
        <a-card :bordered="false" size="small" class="panel-card">
          <template #title>
            <div class="head-row">
              <span class="card-title">4. 解算矩阵与精度验收</span>
              <a-tag v-if="calib.calibrated" color="success" class="mini-tag">已标定</a-tag>
            </div>
          </template>

          <div class="btn-row">
            <a-button
              type="primary"
              :disabled="!canSolve"
              :loading="busy === 'solve'"
              @click="solveCalibration"
            >
              解算并保存标定
            </a-button>
            <a-button
              :disabled="!calib.calibrated || !robot.connected || robot.teach_mode || calib.points.P0?.u == null"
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
              <span class="res-k">4 点拟合误差</span>
              <span class="res-v">{{ calib.mean_error_mm }} mm</span>
            </div>
            <div class="res-box">
              <span class="res-k">P0 验收误差</span>
              <span class="res-v" :class="{ good: (calib.check_error_mm ?? 99) < 3.5 }">
                {{ calib.check_error_mm != null ? `${calib.check_error_mm} mm` : '未录 P0' }}
              </span>
            </div>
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
  Tag as ATag,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'
import type { CalibrationStateResponse, SettingsResponse } from '../types'

const { message } = AntApp.useApp()

const POINT_IDS = ['P1', 'P2', 'P3', 'P4', 'P0'] as const
type PointId = (typeof POINT_IDS)[number]

const POINT_HINTS: Record<PointId, string> = {
  P1: '近左',
  P2: '近右',
  P3: '远左',
  P4: '远右',
  P0: '验收',
}

const activePoint = ref<PointId>('P1')
const interactionMode = ref<'pick' | 'verify'>('pick')
const showLive = ref(true)
const hasSnapshot = ref(false)
const snapshotTs = ref(0)
const hoverMm = ref(15)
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

const currentStep = computed(() => {
  if (calib.calibrated) return 3
  const pixelsDone = (['P1', 'P2', 'P3', 'P4'] as const).every((pid) => calib.points[pid]?.u != null)
  const robotsDone = (['P1', 'P2', 'P3', 'P4'] as const).every((pid) => calib.points[pid]?.x_mm != null)
  if (pixelsDone && robotsDone) return 3
  if (pixelsDone) return 2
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
  if (pid === 'P0') return '#16a34a'
  return pid === activePoint.value ? '#ef4444' : '#1677ff'
}

function selectPoint(pid: PointId): void {
  activePoint.value = pid
  interactionMode.value = 'pick'
}

async function fetchState(): Promise<void> {
  try {
    const res = await api<CalibrationStateResponse>('/api/calibration/state')
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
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
    message.success('已保存当前姿态为高位扫描位')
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
    message.success('已回到高位扫描位')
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
    interactionMode.value = 'pick'
    await fetchState()
    message.success(`标定图拍摄成功 (${res.width}×${res.height})，请依次点击 P1~P4 十字中心`)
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
  // 考虑 object-fit: contain 的实际显示区域
  const scale = Math.min(rect.width / natW, rect.height / natH)
  const dispW = natW * scale
  const dispH = natH * scale
  const offsetX = (rect.width - dispW) / 2
  const offsetY = (rect.height - dispH) / 2
  const u = (ev.clientX - rect.left - offsetX) / scale
  const v = (ev.clientY - rect.top - offsetY) / scale
  if (u < 0 || u > natW || v < 0 || v > natH) return

  if (interactionMode.value === 'verify' && calib.calibrated) {
    try {
      const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', { u, v })
      verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
    } catch (err) {
      message.error(errorMessage(err))
    }
    return
  }

  const pid = activePoint.value
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/pixel', 'POST', {
      point_id: pid,
      u,
      v,
    })
    Object.assign(calib, res.calibration)
    const nextIdx = POINT_IDS.indexOf(pid) + 1
    if (nextIdx < POINT_IDS.length) {
      activePoint.value = POINT_IDS[nextIdx]
    }
    message.success(`已记录 ${pid} 图像坐标 (${Math.round(u)}, ${Math.round(v)})`)
  } catch (err) {
    message.error(errorMessage(err))
  }
}

async function recordRobotPoint(pid: PointId): Promise<void> {
  busy.value = `robot_${pid}`
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/robot', 'POST', {
      point_id: pid,
    })
    Object.assign(calib, res.calibration)
    message.success(`已记录 ${pid} 爪尖真实坐标`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function toggleTeachMode(): Promise<void> {
  busy.value = 'teach'
  try {
    await api('/api/teach_mode', 'POST', { enabled: !robot.teach_mode })
    await fetchState()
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
    interactionMode.value = 'verify'
    message.success(`标定完成！桌面高度 ${calib.surface_z_mm}mm，已切换为点击验收模式`)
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
    message.success(`已飞往 (${res.predicted.x_mm}, ${res.predicted.y_mm}, ${res.predicted.z_mm}) mm`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function verifyP0(): Promise<void> {
  const p0 = calib.points.P0
  if (!p0 || p0.u == null || p0.v == null) return
  await verifyGoto(p0.u, p0.v)
}

async function resetAll(): Promise<void> {
  busy.value = 'reset'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/reset', 'POST')
    Object.assign(calib, res.calibration)
    hasSnapshot.value = false
    showLive.value = true
    verifyPin.value = null
    activePoint.value = 'P1'
    interactionMode.value = 'pick'
    message.success('已清空标定数据')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

onMounted(async () => {
  await Promise.all([loadCameraSettings(), fetchState()])
  if (hasSnapshot.value) showLive.value = false
  pollTimer = window.setInterval(fetchState, 600)
})

onBeforeUnmount(() => {
  if (pollTimer !== null) window.clearInterval(pollTimer)
})
</script>

<style scoped>
.step-card {
  margin-bottom: 14px;
}

.calib-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 400px;
  gap: 16px;
  align-items: start;
}

.canvas-col,
.control-col {
  display: flex;
  flex-direction: column;
  gap: 14px;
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
}

.mini-tag {
  margin: 0;
  font-size: 11px;
}

.stage-wrap {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
  border-radius: 8px;
  overflow: hidden;
  border: 1px solid #1e293b;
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
  height: 100%;
  display: flex;
  align-items: center;
  justify-content: center;
  color: #cbd5e1;
  font-size: 14px;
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
  gap: 10px;
  font-size: 13px;
}

.btn-row {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
}

.tip-text {
  margin: 8px 0 0;
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 1.5;
}

.live-tcp {
  font-size: 11px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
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
  cursor: pointer;
  transition: background-color 0.15s, border-color 0.15s;
}

.point-row:hover,
.point-row.active {
  background: #eff6ff;
  border-color: #93c5fd;
}

.pt-id {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 72px;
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

@media (max-width: 1080px) {
  .calib-layout {
    grid-template-columns: 1fr;
  }
}
</style>
