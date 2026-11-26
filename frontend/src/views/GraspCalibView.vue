<template>
  <AppHeader :connected="connected" :status-text="headerStatus">
    <a-button size="small" :type="teachMode ? 'primary' : 'default'" @click="toggleTeachMode">
      {{ teachMode ? '关闭卸力示教' : '开启卸力示教' }}
    </a-button>
  </AppHeader>

  <main class="page grasp-calib-page">
    <div class="calib-grid">
      <!-- 左侧：图 A / 图 B 交互画布与上传 -->
      <section class="panel preview-panel">
        <div class="panel-header">
          <a-radio-group v-model:value="activeSlot" button-style="solid" size="small">
            <a-radio-button value="hover">图 A：悬停靶心图</a-radio-button>
            <a-radio-button value="scan">图 B：扫描位原图</a-radio-button>
          </a-radio-group>

          <div class="header-actions">
            <input
              ref="fileInputRef"
              type="file"
              accept="image/*"
              style="display: none"
              @change="onFileSelected"
            />
            <a-button size="small" :loading="uploading" @click="triggerUpload">
              上传本地图片
            </a-button>
            <a-button
              v-if="activeSlot === 'hover'"
              size="small"
              type="primary"
              ghost
              :loading="capturingHover"
              @click="captureHoverOnly"
            >
              相机拍图 A
            </a-button>
            <a-button
              v-else
              size="small"
              type="primary"
              ghost
              :loading="capturingScan"
              @click="scanAndCapture(false)"
            >
              相机拍图 B
            </a-button>
          </div>
        </div>

        <div class="canvas-wrap" @click="onCanvasClick">
          <img
            v-if="currentImage"
            ref="imgRef"
            :src="currentImage"
            class="calib-img"
            alt="抓球精校图像"
            draggable="false"
          />
          <div v-else class="empty-canvas">
            <p v-if="activeSlot === 'hover'">
              暂无「图 A：悬停靶心图」<br />
              请点击右侧「自动抬升并拍图 A」或上方「上传本地图片」
            </p>
            <p v-else>
              暂无「图 B：扫描位原图」<br />
              请点击右侧「回到扫描位并拍图 B」或上方「上传本地图片」
            </p>
          </div>

          <!-- 十字准星叠加层 -->
          <svg
            v-if="currentImage && activeUv"
            class="overlay-svg"
            :viewBox="`0 0 ${currentImgW} ${currentImgH}`"
            preserveAspectRatio="none"
          >
            <line :x1="activeUv[0] - 26" :y1="activeUv[1]" :x2="activeUv[0] + 26" :y2="activeUv[1]" stroke="#00e676" stroke-width="2.5" />
            <line :x1="activeUv[0]" :y1="activeUv[1] - 26" :x2="activeUv[0]" :y2="activeUv[1] + 26" stroke="#00e676" stroke-width="2.5" />
            <circle :cx="activeUv[0]" :cy="activeUv[1]" r="14" fill="none" stroke="#00e676" stroke-width="2.5" />
            <text :x="activeUv[0] + 18" :y="activeUv[1] - 10" fill="#00e676" font-size="14" font-weight="bold">
              {{ activeSlot === 'hover' ? '靶心' : '球心' }} ({{ Math.round(activeUv[0]) }}, {{ Math.round(activeUv[1]) }})
            </text>
          </svg>
        </div>

        <div class="canvas-hint">
          <span>提示：系统会自动识别荧光黄网球中心；若光照导致偏差，直接<strong>点击图片中网球正中心</strong>即可微调靶点。</span>
        </div>
      </section>

      <!-- 右侧：3 步引导表单与验收 -->
      <section class="side-panels">
        <!-- 步骤 1 -->
        <div class="panel step-card">
          <div class="step-title">
            <span>1. 记录手动套稳网球姿态</span>
            <a-tag :color="graspPose ? 'green' : 'default'">{{ graspPose ? '已记录' : '待记录' }}</a-tag>
          </div>
          <p class="step-desc">
            放好网球 → 点右上角「开启卸力示教」→ 用手把夹爪<strong>正中套住网球并夹稳</strong>（球不要动）→ 点击记录。
          </p>
          <div class="live-readout" v-if="livePose">
            当前实时：X={{ livePose.x_mm }} · Y={{ livePose.y_mm }} · Z={{ livePose.z_mm }} mm · Roll={{ livePose.roll_deg }}°
          </div>
          <div class="btn-row">
            <a-button type="primary" :loading="recordingGrasp" @click="recordGraspPose">
              记录当前抓球位
            </a-button>
            <a-button size="small" @click="refreshState">刷新状态</a-button>
          </div>

          <div v-if="graspPose" class="recorded-box">
            <div><strong>已记录抓球坐标</strong>：X={{ graspPose.x_mm }} / Y={{ graspPose.y_mm }} / Z={{ graspPose.z_mm }} mm</div>
            <div class="ticks-line" v-if="graspPose.ticks">
              舵机 tick：1:{{ graspPose.ticks['1'] }} · 2:{{ graspPose.ticks['2'] }} · 3:{{ graspPose.ticks['3'] }} · 4:{{ graspPose.ticks['4'] }} · 5:{{ graspPose.ticks['5'] }} · 6:{{ graspPose.ticks['6'] }}
            </div>
          </div>

          <div class="mini-form">
            <div class="mini-field">
              <label>抓球 Roll (°)</label>
              <a-input-number v-model:value="graspRollDeg" :min="-120" :max="120" :step="5" size="small" style="width: 100%" />
            </div>
            <div class="mini-field">
              <label>悬停高度 Z (mm)</label>
              <a-input-number v-model:value="hoverZMm" :min="50" :max="200" :step="5" size="small" style="width: 100%" />
            </div>
            <div class="mini-field">
              <label>桌面材质</label>
              <a-select v-model:value="tableSurface" size="small" style="width: 100%">
                <a-select-option value="smooth">光滑桌面（易滚）</a-select-option>
                <a-select-option value="mat">防滑垫/纸面</a-select-option>
              </a-select>
            </div>
            <div class="mini-field checkbox-field">
              <a-checkbox v-model:checked="roll0FitsBall">Roll=0° 也能跨过网球</a-checkbox>
            </div>
          </div>
        </div>

        <!-- 步骤 2 -->
        <div class="panel step-card">
          <div class="step-title">
            <span>2. 悬停靶心图（图 A）</span>
            <a-tag :color="hoverTargetUv ? 'blue' : 'default'">
              {{ hoverTargetUv ? `(${Math.round(hoverTargetUv[0])}, ${Math.round(hoverTargetUv[1])})` : '待采集' }}
            </a-tag>
          </div>
          <p class="step-desc">
            保持网球原地不动，垂直抬升至悬停高度拍图 A，锁定腕部相机「一降即中」的精准像素靶心。
          </p>
          <div class="btn-row">
            <a-button type="primary" :disabled="!graspPose" :loading="liftingHover" @click="liftAndCaptureHover">
              自动抬升至悬停位并拍图 A
            </a-button>
            <a-button @click="selectSlotAndUpload('hover')">上传图 A</a-button>
          </div>
        </div>

        <!-- 步骤 3 -->
        <div class="panel step-card">
          <div class="step-title">
            <span>3. 扫描位原图与视差补偿（图 B）</span>
            <a-tag :color="scanBallUv ? 'blue' : 'default'">
              {{ scanBallUv ? `(${Math.round(scanBallUv[0])}, ${Math.round(scanBallUv[1])})` : '待采集' }}
            </a-tag>
          </div>
          <p class="step-desc">
            网球仍在原地不动，回到标定扫描位拍图 B，自动计算 63mm 网球球心高度带来的透视补偿 `(dx, dy)`。
          </p>
          <div class="btn-row">
            <a-button type="primary" :loading="capturingScan" @click="scanAndCapture(true)">
              回到扫描位并拍图 B
            </a-button>
            <a-button @click="selectSlotAndUpload('scan')">上传图 B</a-button>
          </div>
        </div>

        <!-- 汇总保存与真机试抓 -->
        <div class="panel step-card summary-card">
          <div class="step-title">
            <span>4. 精校结果与真机验证</span>
            <a-tag :color="savedCalib ? 'green' : 'orange'">{{ savedCalib ? '已生效' : '未保存' }}</a-tag>
          </div>

          <div class="metrics-grid">
            <div class="metric-item">
              <span class="m-label">抓球高度 Z</span>
              <strong class="m-val">{{ graspPose ? `${graspPose.z_mm} mm` : '--' }}</strong>
            </div>
            <div class="metric-item">
              <span class="m-label">视差补偿 (dx, dy)</span>
              <strong class="m-val">{{ previewOffsetText }}</strong>
            </div>
            <div class="metric-item">
              <span class="m-label">悬停靶心 (u, v)</span>
              <strong class="m-val">{{ hoverTargetUv ? `${Math.round(hoverTargetUv[0])}, ${Math.round(hoverTargetUv[1])}` : '--' }}</strong>
            </div>
          </div>

          <div class="btn-row" style="margin-top: 12px">
            <a-button type="primary" :disabled="!graspPose" :loading="saving" @click="saveCalibration">
              保存精校参数
            </a-button>
            <a-button :disabled="!savedCalib" :loading="testingPick" @click="runTestPick">
              一键真机试抓验证
            </a-button>
            <a-button danger ghost size="small" @click="resetCalibration">重置</a-button>
          </div>

          <div v-if="testResultText" class="test-result">
            {{ testResultText }}
          </div>
        </div>
      </section>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Checkbox as ACheckbox,
  InputNumber as AInputNumber,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Select as ASelect,
  SelectOption as ASelectOption,
  Tag as ATag,
} from 'ant-design-vue'
import AppHeader from '../components/AppHeader.vue'
import { api, errorMessage } from '../api'

interface PoseInfo {
  x_mm: number
  y_mm: number
  z_mm: number
  pitch_deg?: number
  roll_deg?: number
  ticks?: Record<string, number>
}

interface ImageEntry {
  slot: string
  image_base64: string
  image_width: number
  image_height: number
  ball?: { found?: boolean; u?: number; v?: number; x_mm?: number | null; y_mm?: number | null }
}

const { message } = AntApp.useApp()

const connected = ref(false)
const handeyeCalibrated = ref(false)
const teachMode = ref(false)
const livePose = ref<PoseInfo | null>(null)
const savedCalib = ref<Record<string, any> | null>(null)

const activeSlot = ref<'hover' | 'scan'>('hover')
const hoverImg = ref<ImageEntry | null>(null)
const scanImg = ref<ImageEntry | null>(null)

const graspPose = ref<PoseInfo | null>(null)
const hoverZMm = ref<number>(100)
const graspRollDeg = ref<number>(-90)
const roll0FitsBall = ref<boolean>(false)
const tableSurface = ref<string>('smooth')

const hoverTargetUv = ref<[number, number] | null>(null)
const scanBallUv = ref<[number, number] | null>(null)
const scanDetectedXy = ref<[number, number] | null>(null)

const recordingGrasp = ref(false)
const liftingHover = ref(false)
const capturingHover = ref(false)
const capturingScan = ref(false)
const uploading = ref(false)
const saving = ref(false)
const testingPick = ref(false)
const testResultText = ref('')

const fileInputRef = ref<HTMLInputElement | null>(null)
const imgRef = ref<HTMLImageElement | null>(null)

const headerStatus = computed(() => {
  if (!connected.value) return '未连接串口'
  return savedCalib.value ? '已精校抓球参数' : handeyeCalibrated.value ? '已手眼标定 · 待精校' : '待手眼标定'
})

const currentEntry = computed(() => (activeSlot.value === 'hover' ? hoverImg.value : scanImg.value))
const currentImage = computed(() => currentEntry.value?.image_base64 || '')
const currentImgW = computed(() => currentEntry.value?.image_width || 640)
const currentImgH = computed(() => currentEntry.value?.image_height || 480)
const activeUv = computed(() => (activeSlot.value === 'hover' ? hoverTargetUv.value : scanBallUv.value))

const previewOffsetText = computed(() => {
  if (savedCalib.value && savedCalib.value.ball_offset_x_mm !== undefined) {
    return `${savedCalib.value.ball_offset_x_mm}, ${savedCalib.value.ball_offset_y_mm} mm`
  }
  if (graspPose.value && scanDetectedXy.value) {
    const dx = (graspPose.value.x_mm - scanDetectedXy.value[0]).toFixed(1)
    const dy = (graspPose.value.y_mm - scanDetectedXy.value[1]).toFixed(1)
    return `${dx}, ${dy} mm`
  }
  return '--'
})

async function refreshState(): Promise<void> {
  try {
    const res = await api<any>('/api/grasp-calib/state')
    connected.value = Boolean(res.connected)
    handeyeCalibrated.value = Boolean(res.handeye_calibrated)
    livePose.value = res.live_pose || null
    if (res.hover_cache) hoverImg.value = res.hover_cache
    if (res.scan_cache) scanImg.value = res.scan_cache
    if (res.calibration) {
      savedCalib.value = res.calibration
      if (!graspPose.value && res.calibration.grasp_pose) graspPose.value = res.calibration.grasp_pose
      if (typeof res.calibration.hover_z_mm === 'number') hoverZMm.value = res.calibration.hover_z_mm
      if (typeof res.calibration.grasp_roll_deg === 'number') graspRollDeg.value = res.calibration.grasp_roll_deg
      roll0FitsBall.value = Boolean(res.calibration.roll0_fits_ball)
      if (res.calibration.table_surface) tableSurface.value = res.calibration.table_surface
      if (!hoverTargetUv.value && Array.isArray(res.calibration.hover_target_uv)) {
        hoverTargetUv.value = [res.calibration.hover_target_uv[0], res.calibration.hover_target_uv[1]]
      }
      if (!scanBallUv.value && Array.isArray(res.calibration.scan_ball_uv)) {
        scanBallUv.value = [res.calibration.scan_ball_uv[0], res.calibration.scan_ball_uv[1]]
      }
      if (!scanDetectedXy.value && Array.isArray(res.calibration.scan_detected_xy_mm)) {
        scanDetectedXy.value = [res.calibration.scan_detected_xy_mm[0], res.calibration.scan_detected_xy_mm[1]]
      }
    }
  } catch (err) {
    console.warn('读取抓球精校状态失败', err)
  }
}

async function toggleTeachMode(): Promise<void> {
  try {
    const next = !teachMode.value
    await api('/api/teach_mode', 'POST', { enabled: next })
    teachMode.value = next
    message.info(next ? '已开启卸力示教，请用手将夹爪套稳网球' : '已恢复舵机上力')
  } catch (err) {
    message.error(`切换卸力失败: ${errorMessage(err)}`)
  }
}

async function recordGraspPose(): Promise<void> {
  recordingGrasp.value = true
  try {
    const res = await api<any>('/api/grasp-calib/record-grasp', 'POST', {})
    graspPose.value = res.grasp_pose
    if (typeof res.grasp_pose?.roll_deg === 'number') {
      graspRollDeg.value = res.grasp_pose.roll_deg
    }
    message.success(`已记录抓球位 (${res.grasp_pose.x_mm}, ${res.grasp_pose.y_mm}, ${res.grasp_pose.z_mm}) mm`)
  } catch (err) {
    message.error(`记录失败: ${errorMessage(err)}`)
  } finally {
    recordingGrasp.value = false
  }
}

function applyImageEntry(slot: 'hover' | 'scan', data: ImageEntry): void {
  activeSlot.value = slot
  if (slot === 'hover') {
    hoverImg.value = data
    if (data.ball?.found && typeof data.ball.u === 'number' && typeof data.ball.v === 'number') {
      hoverTargetUv.value = [data.ball.u, data.ball.v]
    }
  } else {
    scanImg.value = data
    if (data.ball?.found && typeof data.ball.u === 'number' && typeof data.ball.v === 'number') {
      scanBallUv.value = [data.ball.u, data.ball.v]
    }
    if (typeof data.ball?.x_mm === 'number' && typeof data.ball?.y_mm === 'number') {
      scanDetectedXy.value = [data.ball.x_mm, data.ball.y_mm]
    }
  }
}

async function liftAndCaptureHover(): Promise<void> {
  if (!graspPose.value) return
  liftingHover.value = true
  try {
    if (teachMode.value) {
      await api('/api/teach_mode', 'POST', { enabled: false })
      teachMode.value = false
    }
    const res = await api<any>('/api/grasp-calib/lift-hover', 'POST', {
      grasp_x_mm: graspPose.value.x_mm,
      grasp_y_mm: graspPose.value.y_mm,
      hover_z_mm: hoverZMm.value,
      roll_deg: graspRollDeg.value,
    })
    applyImageEntry('hover', res)
    message.success(res.ball?.found ? '已抬升并自动识别悬停靶心' : '已拍图 A，请直接点击图中网球中心')
  } catch (err) {
    message.error(`悬停采图失败: ${errorMessage(err)}`)
  } finally {
    liftingHover.value = false
  }
}

async function captureHoverOnly(): Promise<void> {
  capturingHover.value = true
  try {
    const res = await api<any>('/api/grasp-calib/capture-hover', 'POST', {})
    applyImageEntry('hover', res)
    message.success('已拍摄图 A')
  } catch (err) {
    message.error(`拍图失败: ${errorMessage(err)}`)
  } finally {
    capturingHover.value = false
  }
}

async function scanAndCapture(moveToScan: boolean): Promise<void> {
  capturingScan.value = true
  try {
    if (moveToScan && teachMode.value) {
      await api('/api/teach_mode', 'POST', { enabled: false })
      teachMode.value = false
    }
    const res = await api<any>('/api/grasp-calib/scan-capture', 'POST', { move_to_scan: moveToScan })
    applyImageEntry('scan', res)
    message.success(res.ball?.found ? '已拍摄图 B 并自动识别扫描位球心' : '已拍图 B，请点击图中网球中心')
  } catch (err) {
    message.error(`扫描采图失败: ${errorMessage(err)}`)
  } finally {
    capturingScan.value = false
  }
}

function triggerUpload(): void {
  fileInputRef.value?.click()
}

function selectSlotAndUpload(slot: 'hover' | 'scan'): void {
  activeSlot.value = slot
  triggerUpload()
}

function onFileSelected(ev: Event): void {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  if (!file) return
  const reader = new FileReader()
  reader.onload = async () => {
    uploading.value = true
    try {
      const dataUrl = String(reader.result || '')
      const res = await api<any>('/api/grasp-calib/upload-image', 'POST', {
        slot: activeSlot.value,
        image_base64: dataUrl,
      })
      applyImageEntry(activeSlot.value, res)
      message.success(`已上传并分析${activeSlot.value === 'hover' ? '图 A' : '图 B'}`)
    } catch (err) {
      message.error(`上传失败: ${errorMessage(err)}`)
    } finally {
      uploading.value = false
      input.value = ''
    }
  }
  reader.readAsDataURL(file)
}

function onCanvasClick(ev: MouseEvent): void {
  if (!imgRef.value || !currentEntry.value) return
  const rect = imgRef.value.getBoundingClientRect()
  if (rect.width <= 0 || rect.height <= 0) return
  const u = ((ev.clientX - rect.left) / rect.width) * currentImgW.value
  const v = ((ev.clientY - rect.top) / rect.height) * currentImgH.value
  if (activeSlot.value === 'hover') {
    hoverTargetUv.value = [Number(u.toFixed(1)), Number(v.toFixed(1))]
  } else {
    scanBallUv.value = [Number(u.toFixed(1)), Number(v.toFixed(1))]
  }
}

async function saveCalibration(): Promise<void> {
  if (!graspPose.value) {
    message.warning('请先完成步骤 1：记录抓球位')
    return
  }
  saving.value = true
  try {
    const res = await api<any>('/api/grasp-calib/save', 'POST', {
      grasp_pose: graspPose.value,
      hover_z_mm: hoverZMm.value,
      hover_target_uv: hoverTargetUv.value,
      hover_image_size: [currentImgW.value, currentImgH.value],
      scan_ball_uv: scanBallUv.value,
      scan_detected_xy_mm: scanDetectedXy.value,
      grasp_roll_deg: graspRollDeg.value,
      roll0_fits_ball: roll0FitsBall.value,
      table_surface: tableSurface.value,
    })
    savedCalib.value = res.calibration
    message.success('抓球精校参数已保存并立即生效！')
  } catch (err) {
    message.error(`保存失败: ${errorMessage(err)}`)
  } finally {
    saving.value = false
  }
}

async function runTestPick(): Promise<void> {
  testingPick.value = true
  testResultText.value = ''
  try {
    const res = await api<any>('/api/grasp-calib/test-pick', 'POST', {})
    const ok = Boolean(res.ok)
    testResultText.value = `${ok ? '✅ 试抓成功' : '⚠️ 未夹住'}：${res.result?.reason || ''}（使用坐标 ${JSON.stringify(res.result?.pick_xy_used_mm)}，Z=${res.result?.grasp_z_mm}mm）`
    if (ok) message.success('真机试抓成功！')
    else message.warning('闭爪未检测到夹持，请微调靶心或抓取高度 Z')
  } catch (err) {
    message.error(`试抓失败: ${errorMessage(err)}`)
  } finally {
    testingPick.value = false
  }
}

async function resetCalibration(): Promise<void> {
  try {
    await api('/api/grasp-calib/reset', 'DELETE')
    savedCalib.value = null
    graspPose.value = null
    hoverImg.value = null
    scanImg.value = null
    hoverTargetUv.value = null
    scanBallUv.value = null
    scanDetectedXy.value = null
    testResultText.value = ''
    message.info('已重置抓球精校数据')
  } catch (err) {
    message.error(`重置失败: ${errorMessage(err)}`)
  }
}

let timer: ReturnType<typeof setInterval> | null = null
onMounted(() => {
  void refreshState()
  timer = setInterval(() => {
    void refreshState()
  }, 2000)
})
onBeforeUnmount(() => {
  if (timer) clearInterval(timer)
})
</script>

<style scoped>
.grasp-calib-page {
  max-width: 1320px;
}

.calib-grid {
  display: grid;
  grid-template-columns: minmax(0, 1.35fr) minmax(360px, 1fr);
  gap: 16px;
  align-items: start;
}

.panel {
  background: var(--surface, #fff);
  border: 1px solid var(--border, #e5e7eb);
  border-radius: 12px;
  padding: 14px 16px;
}

.panel-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  margin-bottom: 12px;
  flex-wrap: wrap;
}

.header-actions {
  display: flex;
  gap: 8px;
}

.canvas-wrap {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
  border-radius: 10px;
  overflow: hidden;
  cursor: crosshair;
  display: flex;
  align-items: center;
  justify-content: center;
}

.calib-img {
  width: 100%;
  height: 100%;
  object-fit: fill;
  display: block;
}

.overlay-svg {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  pointer-events: none;
}

.empty-canvas {
  color: #94a3b8;
  text-align: center;
  padding: 24px;
  font-size: 14px;
  line-height: 1.7;
}

.canvas-hint {
  margin-top: 10px;
  font-size: 12px;
  color: var(--text-secondary, #64748b);
}

.side-panels {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.step-title {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-weight: 600;
  font-size: 14px;
  margin-bottom: 6px;
}

.step-desc {
  font-size: 12.5px;
  color: var(--text-secondary, #64748b);
  margin: 0 0 10px;
  line-height: 1.5;
}

.live-readout {
  font-size: 12px;
  font-family: ui-monospace, monospace;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  border-radius: 6px;
  padding: 6px 8px;
  margin-bottom: 10px;
}

.recorded-box {
  margin-top: 10px;
  font-size: 12px;
  background: #f0fdf4;
  border: 1px solid #bbf7d0;
  border-radius: 8px;
  padding: 8px 10px;
  line-height: 1.6;
}

.ticks-line {
  font-family: ui-monospace, monospace;
  color: #475569;
}

.btn-row {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  align-items: center;
}

.mini-form {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px 12px;
  margin-top: 10px;
}

.mini-field label {
  display: block;
  font-size: 12px;
  color: var(--text-secondary, #64748b);
  margin-bottom: 3px;
}

.checkbox-field {
  display: flex;
  align-items: flex-end;
  padding-bottom: 4px;
}

.metrics-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 8px;
}

.metric-item {
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  border-radius: 8px;
  padding: 8px;
}

.m-label {
  display: block;
  font-size: 11px;
  color: #64748b;
}

.m-val {
  font-size: 13px;
  font-family: ui-monospace, monospace;
}

.test-result {
  margin-top: 10px;
  font-size: 12.5px;
  padding: 8px 10px;
  border-radius: 8px;
  background: #eff6ff;
  border: 1px solid #bfdbfe;
}

@media (max-width: 960px) {
  .calib-grid {
    grid-template-columns: 1fr;
  }
}
</style>
