<template>
  <div ref="container" class="robot-viewer">
    <div v-if="loadError" class="viewer-error">{{ loadError }}</div>
    <div v-else-if="!ready || loadingProgressText" class="viewer-loading">
      <span class="loading-dot">●</span> {{ loadingProgressText || '加载 3D 模型…' }}
    </div>
    <canvas ref="canvas" class="viewer-canvas" />
    <button
      v-if="depthCloudAvailable"
      type="button"
      class="viewer-pc-btn"
      :class="{ active: showPointCloud }"
      title="叠加 D405 深度相机实时 3D 桌面点云"
      @click="togglePointCloud"
    >
      {{ showPointCloud ? `3D点云 (${pointCloudCount})` : '3D点云' }}
    </button>
    <div class="viewer-hint">拖拽旋转 · 滚轮缩放</div>
  </div>
</template>

<script setup lang="ts">
import { onActivated, onBeforeUnmount, onDeactivated, onMounted, ref, watch } from 'vue'
import * as THREE from 'three'
import URDFLoader from 'urdf-loader'
import type { URDFRobot } from 'urdf-loader'
import { api } from '../api'
import {
  GRIPPER_OPEN_TICK,
  calibratedJointValues,
  defaultArmViewCalibration,
} from '../utils/armCalibration'
import type { ArmViewCalibration } from '../utils/armCalibration'
import {
  getCachedStlGeometry,
  hasAllCachedGeometries,
  isSharedCachedGeometry,
  loadCachedStlGeometry,
  loadCachedUrdfText,
  preloadRobotMeshBundle,
} from '../utils/robotAssetCache'

// 属性
const props = withDefaults(defineProps<{
  ticks?: Record<string, number>
  calibration?: ArmViewCalibration
  showGrid?: boolean
  showAxes?: boolean
  targetMarker?: [number, number, number] | null
}>(), {
  ticks: () => ({}),
  calibration: undefined,
  showGrid: true,
  showAxes: false,
  targetMarker: null,
})

// 模板引用
const container = ref<HTMLDivElement | null>(null)
const canvas = ref<HTMLCanvasElement | null>(null)
const ready = ref(false)
const loadError = ref('')
const loadingProgressText = ref('')
const depthCloudAvailable = ref(false)
const showPointCloud = ref(false)
const pointCloudCount = ref(0)
let pointCloudObj: THREE.Points | null = null
let pointCloudTimer: ReturnType<typeof setTimeout> | null = null

// 未连接时的可视化基准位（与后端 SAFE_HOME_TICKS 一致），避免零位水平伸展的怪异姿态
const DEFAULT_TICKS: Record<string, number> = {
  1: 2048,
  2: 1852,
  3: 2261,
  4: 3054,
  5: 2048,
  6: GRIPPER_OPEN_TICK,
}

function buildJointValues(ticks: Record<string, number>): Record<string, number> {
  const source = Object.keys(ticks).length ? ticks : DEFAULT_TICKS
  return calibratedJointValues(source, props.calibration ?? defaultArmViewCalibration())
}

// Three.js 状态
let renderer: THREE.WebGLRenderer | null = null
let scene: THREE.Scene | null = null
let camera: THREE.PerspectiveCamera | null = null
let robot: URDFRobot | null = null
let robotGroup: THREE.Group | null = null
let markerGroup: THREE.Group | null = null
let grid: THREE.GridHelper | null = null
let axes: THREE.AxesHelper | null = null
let rafId = 0
let disposed = false
let meshesReady = false
let autoFitPending = true
let isVisible = true
let isActiveView = true
let needsRender = true
const cleanupFns: Array<() => void> = []

// 共享材质池（每场景仅 3 个标准材质，复用着色器并保持原有饱和工业配色）
interface MaterialPool {
  body: THREE.MeshStandardMaterial
  motor: THREE.MeshStandardMaterial
  metal: THREE.MeshStandardMaterial
}
let materialPool: MaterialPool | null = null

// 关节 60fps 平滑插值状态（后端 WS 为 25Hz，前端插值后丝滑无阶梯感，到位后自动休眠）
const curJoints: Record<string, number> = {}
const tgtJoints: Record<string, number> = {}
let jointsInitialized = false
let jointsDirty = false

// 轨道控制状态（含平滑中心点过渡）
let isDragging = false
let prevMouse = { x: 0, y: 0 }
const DEFAULT_TARGET = { x: 0.08, y: 0.22, z: 0 }
const curTarget = { ...DEFAULT_TARGET }
const dstTarget = { ...DEFAULT_TARGET }
const sph = { r: 0.95, phi: 0.9, theta: 0.52 }
const tgt = { r: 0.95, phi: 0.9, theta: 0.52 }

type ViewName = 'iso' | 'front' | 'side' | 'top'

const VIEW_PRESETS: Record<ViewName, { r: number; phi: number; theta: number }> = {
  iso: { r: 0.95, phi: 0.9, theta: 0.52 },
  front: { r: 1.0, phi: 1.22, theta: 0 },
  side: { r: 1.02, phi: 1.22, theta: Math.PI / 2 },
  top: { r: 1.05, phi: 0.2, theta: 0.52 },
}

function canRenderNow(): boolean {
  return !disposed && isVisible && isActiveView && document.visibilityState !== 'hidden'
}

function scheduleRender(): void {
  needsRender = true
  if (!canRenderNow() || rafId !== 0 || !renderer || !scene || !camera) return
  rafId = requestAnimationFrame(renderLoop)
}

function stopRenderLoop(): void {
  if (rafId !== 0) {
    cancelAnimationFrame(rafId)
    rafId = 0
  }
}

function applyJointTargets(next: Record<string, number>, immediate = false): void {
  let changed = false
  for (const [name, rad] of Object.entries(next)) {
    if (immediate || !jointsInitialized || curJoints[name] === undefined) {
      curJoints[name] = rad
      tgtJoints[name] = rad
      changed = true
    } else if (Math.abs((tgtJoints[name] ?? rad) - rad) > 1e-4) {
      tgtJoints[name] = rad
      changed = true
    }
  }
  jointsInitialized = true
  if (immediate && robot) {
    robot.setJointValues(curJoints)
    jointsDirty = false
    scheduleRender()
    return
  }
  if (changed) {
    jointsDirty = true
    scheduleRender()
  }
}

function setView(name: ViewName): void {
  const preset = VIEW_PRESETS[name] || VIEW_PRESETS.iso
  tgt.r = preset.r
  tgt.phi = preset.phi
  tgt.theta = preset.theta
  scheduleRender()
}

function resetView(): void {
  dstTarget.x = DEFAULT_TARGET.x
  dstTarget.y = DEFAULT_TARGET.y
  dstTarget.z = DEFAULT_TARGET.z
  setView('iso')
}

function fitView(immediate = false): void {
  if (!robotGroup || !camera) return
  robotGroup.updateMatrixWorld(true)
  const sphere = new THREE.Box3()
    .setFromObject(robotGroup)
    .getBoundingSphere(new THREE.Sphere())
  if (!Number.isFinite(sphere.radius) || sphere.radius <= 0) return
  const fovV = THREE.MathUtils.degToRad(camera.fov)
  const fovH = 2 * Math.atan(Math.tan(fovV / 2) * camera.aspect)
  const halfFov = Math.min(fovV, fovH) / 2
  dstTarget.x = sphere.center.x
  dstTarget.y = Math.max(0.08, sphere.center.y)
  dstTarget.z = sphere.center.z
  tgt.r = Math.max(0.35, Math.min(1.8, (sphere.radius / Math.sin(halfFov)) * 1.15))
  if (immediate) {
    curTarget.x = dstTarget.x
    curTarget.y = dstTarget.y
    curTarget.z = dstTarget.z
    sph.r = tgt.r
  }
  scheduleRender()
}

function maybeAutoFit(): void {
  if (!autoFitPending || !meshesReady || !robotGroup) return
  if (Object.keys(props.ticks).length < 6) return
  autoFitPending = false
  fitView(true)
}

defineExpose({ setView, resetView, fitView })

interface PointCloudResponse {
  ok: boolean
  count: number
  positions: number[]
  colors: number[]
}

function stopPointCloudPolling(): void {
  if (pointCloudTimer !== null) {
    clearTimeout(pointCloudTimer)
    pointCloudTimer = null
  }
}

function clearPointCloudMesh(): void {
  if (pointCloudObj && robotGroup) {
    robotGroup.remove(pointCloudObj)
  }
  if (pointCloudObj) {
    pointCloudObj.geometry.dispose()
    if (Array.isArray(pointCloudObj.material)) {
      pointCloudObj.material.forEach((m) => m.dispose())
    } else {
      pointCloudObj.material.dispose()
    }
    pointCloudObj = null
  }
  pointCloudCount.value = 0
  scheduleRender()
}

async function pollPointCloudOnce(): Promise<void> {
  if (disposed || !showPointCloud.value || !isActiveView || !isVisible || document.hidden) {
    return
  }
  try {
    const res = await api<PointCloudResponse>('/api/camera/depth/pointcloud?max_points=2200')
    if (disposed || !showPointCloud.value) return
    if (res.ok && res.count > 0 && robotGroup) {
      const posArr = new Float32Array(res.positions)
      const colArr = new Float32Array(res.colors)
      if (!pointCloudObj) {
        const geom = new THREE.BufferGeometry()
        geom.setAttribute('position', new THREE.BufferAttribute(posArr, 3))
        geom.setAttribute('color', new THREE.BufferAttribute(colArr, 3))
        const mat = new THREE.PointsMaterial({
          size: 0.0055,
          vertexColors: true,
          sizeAttenuation: true,
          transparent: true,
          opacity: 0.88,
        })
        pointCloudObj = new THREE.Points(geom, mat)
        robotGroup.add(pointCloudObj)
      } else {
        const geom = pointCloudObj.geometry
        geom.setAttribute('position', new THREE.BufferAttribute(posArr, 3))
        geom.setAttribute('color', new THREE.BufferAttribute(colArr, 3))
        geom.computeBoundingSphere()
      }
      pointCloudCount.value = res.count
      scheduleRender()
    }
  } catch {
    // 忽略偶发帧失败
  } finally {
    if (!disposed && showPointCloud.value && isActiveView && isVisible && !document.hidden) {
      pointCloudTimer = setTimeout(() => {
        void pollPointCloudOnce()
      }, 650)
    }
  }
}

function togglePointCloud(): void {
  showPointCloud.value = !showPointCloud.value
  if (showPointCloud.value) {
    void pollPointCloudOnce()
  } else {
    stopPointCloudPolling()
    clearPointCloudMesh()
  }
}

async function checkDepthCloudSupport(): Promise<void> {
  try {
    const res = await api<{ available?: boolean }>('/api/camera/depth/status')
    depthCloudAvailable.value = Boolean(res?.available)
  } catch {
    depthCloudAvailable.value = false
  }
}

function syncTargetMarker(): void {
  if (!markerGroup) return
  if (!props.targetMarker) {
    if (markerGroup.visible) {
      markerGroup.visible = false
      scheduleRender()
    }
    return
  }
  markerGroup.visible = true
  markerGroup.position.set(props.targetMarker[0], props.targetMarker[1], props.targetMarker[2])
  scheduleRender()
}

function createMaterialPool(): MaterialPool {
  return {
    body: new THREE.MeshStandardMaterial({ color: 0xfcd34d, roughness: 0.6, metalness: 0.05 }),
    motor: new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.5, metalness: 0.3 }),
    metal: new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.4, metalness: 0.6 }),
  }
}

function materialFor(filename: string): THREE.MeshStandardMaterial {
  const pool = materialPool ?? createMaterialPool()
  if (filename.includes('sts3215') || filename.includes('motor')) return pool.motor
  if (filename.includes('waveshare') || filename.includes('plate')) return pool.metal
  return pool.body
}

// 按需渲染循环：静止时自动休眠至 0% GPU，交互或遥测变动时瞬时唤醒
function renderLoop(): void {
  rafId = 0
  if (!canRenderNow() || !renderer || !scene || !camera) return

  let moving = false

  // 1. 轨道相机平滑阻尼
  const dPhi = tgt.phi - sph.phi
  const dTheta = tgt.theta - sph.theta
  const dR = tgt.r - sph.r
  if (Math.abs(dPhi) > 2e-4 || Math.abs(dTheta) > 2e-4 || Math.abs(dR) > 2e-4) {
    sph.phi += dPhi * 0.16
    sph.theta += dTheta * 0.16
    sph.r += dR * 0.16
    moving = true
  } else {
    sph.phi = tgt.phi
    sph.theta = tgt.theta
    sph.r = tgt.r
  }

  // 2. 视点中心平滑阻尼
  const dTx = dstTarget.x - curTarget.x
  const dTy = dstTarget.y - curTarget.y
  const dTz = dstTarget.z - curTarget.z
  if (Math.abs(dTx) > 2e-4 || Math.abs(dTy) > 2e-4 || Math.abs(dTz) > 2e-4) {
    curTarget.x += dTx * 0.18
    curTarget.y += dTy * 0.18
    curTarget.z += dTz * 0.18
    moving = true
  } else {
    curTarget.x = dstTarget.x
    curTarget.y = dstTarget.y
    curTarget.z = dstTarget.z
  }

  // 3. 关节角度 60fps 平滑追赶（消除 25Hz WebSocket 推送的阶梯跳动感）
  if (jointsDirty && robot) {
    let stillInterp = false
    for (const name of Object.keys(tgtJoints)) {
      const cur = curJoints[name] ?? tgtJoints[name]
      const diff = tgtJoints[name] - cur
      if (Math.abs(diff) > 5e-4) {
        curJoints[name] = cur + diff * 0.36
        stillInterp = true
      } else {
        curJoints[name] = tgtJoints[name]
      }
    }
    robot.setJointValues(curJoints)
    jointsDirty = stillInterp
    if (stillInterp) moving = true
  }

  camera.position.set(
    curTarget.x + sph.r * Math.sin(sph.phi) * Math.sin(sph.theta),
    curTarget.y + sph.r * Math.cos(sph.phi),
    curTarget.z + sph.r * Math.sin(sph.phi) * Math.cos(sph.theta),
  )
  camera.lookAt(curTarget.x, curTarget.y, curTarget.z)

  renderer.render(scene, camera)
  needsRender = false

  if (moving || isDragging || needsRender) {
    rafId = requestAnimationFrame(renderLoop)
  }
}

// 初始化三维棚拍场景
async function initScene(): Promise<void> {
  if (!canvas.value || !container.value) return
  const w = container.value.clientWidth || 300
  const h = container.value.clientHeight || 220

  try {
    renderer = new THREE.WebGLRenderer({
      canvas: canvas.value,
      antialias: true,
      alpha: false,
      powerPreference: 'high-performance',
    })
  } catch {
    loadError.value = '当前浏览器无法创建 WebGL 上下文，请检查硬件加速设置'
    return
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
  renderer.setSize(w, h, false)
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFSoftShadowMap
  renderer.outputColorSpace = THREE.SRGBColorSpace

  scene = new THREE.Scene()
  scene.background = new THREE.Color(0xd8dde4)

  materialPool = createMaterialPool()

  // 提升近裁剪面至 0.02m，大幅改善深度缓冲精度，消除斜视 Z-fighting 闪烁
  camera = new THREE.PerspectiveCamera(42, w / h, 0.02, 12)

  // 低眩光柔和工业棚拍布光（保留原有配色与明暗对比 + 紧凑高精软阴影视锥）
  scene.add(new THREE.AmbientLight(0xf8fafc, 0.72))

  const sun = new THREE.DirectionalLight(0xfffaf0, 1.08)
  sun.position.set(0.6, 1.5, 0.9)
  sun.castShadow = true
  sun.shadow.mapSize.set(1024, 1024)
  // 将阴影正交视锥紧贴机械臂工作区（0.9m × 0.9m），阴影纹素精度提升百倍
  sun.shadow.camera.left = -0.46
  sun.shadow.camera.right = 0.46
  sun.shadow.camera.top = 0.52
  sun.shadow.camera.bottom = -0.38
  sun.shadow.camera.near = 0.25
  sun.shadow.camera.far = 3.2
  sun.shadow.bias = -0.0003
  sun.shadow.normalBias = 0.003
  sun.shadow.radius = 2.4
  scene.add(sun)

  const fill = new THREE.DirectionalLight(0xcbd5e1, 0.42)
  fill.position.set(-1, 0.5, -0.5)
  scene.add(fill)

  // 哑光深灰地面（承接机械臂柔和投影）+ 工程网格与坐标轴
  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(0.9, 0.9),
    new THREE.MeshStandardMaterial({ color: 0xc2c9d4, roughness: 0.92, metalness: 0.04 }),
  )
  floor.rotation.x = -Math.PI / 2
  floor.position.y = -0.001
  floor.receiveShadow = true
  scene.add(floor)

  grid = new THREE.GridHelper(0.9, 18, 0x8a95a6, 0xa8b2c0)
  grid.visible = props.showGrid
  scene.add(grid)

  axes = new THREE.AxesHelper(0.07)
  axes.visible = props.showAxes
  scene.add(axes)

  // 尺寸变化监听
  const ro = new ResizeObserver(() => {
    if (!container.value || !renderer || !camera) return
    const nw = container.value.clientWidth
    const nh = container.value.clientHeight
    if (!nw || !nh) return
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
    renderer.setSize(nw, nh, false)
    camera.aspect = nw / nh
    camera.updateProjectionMatrix()
    scheduleRender()
  })
  ro.observe(container.value)
  cleanupFns.push(() => ro.disconnect())

  // 视口可见性监听：组件滚出屏外或被切走时立即停止 WebGL 渲染
  if (typeof IntersectionObserver !== 'undefined') {
    const io = new IntersectionObserver(
      (entries) => {
        const nextVis = entries.some((entry) => entry.isIntersecting)
        if (nextVis !== isVisible) {
          isVisible = nextVis
          if (isVisible) scheduleRender()
          else stopRenderLoop()
        }
      },
      { threshold: 0.01 },
    )
    io.observe(container.value)
    cleanupFns.push(() => io.disconnect())
  }

  const onVisibility = () => {
    if (document.visibilityState === 'hidden') {
      stopRenderLoop()
    } else {
      scheduleRender()
    }
  }
  document.addEventListener('visibilitychange', onVisibility)
  cleanupFns.push(() => document.removeEventListener('visibilitychange', onVisibility))

  // 先绘一帧基础舞台，避免等待模型期间黑屏
  scheduleRender()

  // 使用轻量合并包 + IndexedDB 持久化缓存加载 URDF 与 3D 网格（远程首次 1 次请求 ~560KB，二次访问 <20ms 秒开）
  try {
    if (!hasAllCachedGeometries()) {
      loadingProgressText.value = '加载 3D 模型…'
    }
    const [urdfText] = await Promise.all([
      loadCachedUrdfText('/robot/so101.urdf'),
      preloadRobotMeshBundle((loaded, total) => {
        if (!disposed && total > 0) {
          const pct = Math.min(99, Math.round((loaded / total) * 100))
          loadingProgressText.value = `加载 3D 模型 ${pct}%`
        }
      }),
    ])
    if (disposed || !scene) return

    let totalMeshes = 0
    let loadedMeshes = 0
    let pendingMeshes = 0
    const finishIfReady = () => {
      if (disposed) return
      if (pendingMeshes === 0 && robot) {
        loadingProgressText.value = ''
        meshesReady = true
        maybeAutoFit()
        scheduleRender()
      } else if (totalMeshes > 0 && pendingMeshes > 0) {
        loadingProgressText.value = `加载 3D 模型 ${loadedMeshes}/${totalMeshes}…`
      }
    }

    const loader = new URDFLoader()
    loader.loadMeshCb = (
      path: string,
      _manager: THREE.LoadingManager,
      _material: THREE.Material,
      done: (mesh: THREE.Object3D, err?: Error) => void,
    ) => {
      const filename = path.split('/').pop()!
      const url = `/robot/assets/${filename}`
      const mat = materialFor(filename)
      totalMeshes += 1
      const cached = getCachedStlGeometry(url)
      if (cached) {
        loadedMeshes += 1
        const mesh = new THREE.Mesh(cached, mat)
        mesh.castShadow = true
        mesh.receiveShadow = true
        done(mesh)
        return
      }
      pendingMeshes += 1
      loadingProgressText.value = `加载 3D 模型 ${loadedMeshes}/${totalMeshes}…`
      loadCachedStlGeometry(url)
        .then((geo) => {
          if (disposed) {
            done(new THREE.Object3D())
            return
          }
          const mesh = new THREE.Mesh(geo, mat)
          mesh.castShadow = true
          mesh.receiveShadow = true
          done(mesh)
          scheduleRender()
        })
        .catch((err: unknown) => {
          done(new THREE.Object3D(), err instanceof Error ? err : new Error(String(err)))
        })
        .finally(() => {
          loadedMeshes += 1
          pendingMeshes = Math.max(0, pendingMeshes - 1)
          finishIfReady()
        })
    }

    const urdfRobot = loader.parse(urdfText)
    if (disposed || !scene) return

    robot = urdfRobot
    // 遥测刻度是物理真值，URDF 的 CAD 行程限制会把真实可达姿态截断，故关闭视觉限位
    for (const joint of Object.values(urdfRobot.joints)) {
      joint.ignoreLimits = true
    }

    // ROS 坐标系（Z 上 X 前）转 Three.js（Y 上 Z 前）
    const wrapper = new THREE.Group()
    wrapper.rotation.x = -Math.PI / 2
    wrapper.add(robot as unknown as THREE.Object3D)

    // 可选定点靶标（与 URDF 同处 ROS 坐标系，便于展示多姿态定点标定）
    const mGroup = new THREE.Group()
    const dotMesh = new THREE.Mesh(
      new THREE.SphereGeometry(0.0075, 20, 20),
      new THREE.MeshStandardMaterial({
        color: 0xef4444,
        emissive: 0xdc2626,
        emissiveIntensity: 0.7,
        roughness: 0.3,
      }),
    )
    const ringMesh = new THREE.Mesh(
      new THREE.RingGeometry(0.013, 0.018, 32),
      new THREE.MeshBasicMaterial({
        color: 0xf87171,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85,
      }),
    )
    mGroup.add(dotMesh)
    mGroup.add(ringMesh)
    wrapper.add(mGroup)
    markerGroup = mGroup
    syncTargetMarker()

    scene.add(wrapper)
    robotGroup = wrapper
    applyJointTargets(buildJointValues(props.ticks), true)
    ready.value = true
    finishIfReady()
    void checkDepthCloudSupport()
  } catch (err: unknown) {
    if (!disposed) {
      loadError.value = `URDF 加载失败: ${String(err)}`
    }
  }
}

// 轨道交互
function onMouseDown(e: MouseEvent) {
  isDragging = true
  prevMouse = { x: e.clientX, y: e.clientY }
  scheduleRender()
}
function onMouseMove(e: MouseEvent) {
  if (!isDragging) return
  const dx = e.clientX - prevMouse.x
  const dy = e.clientY - prevMouse.y
  tgt.theta -= dx * 0.009
  tgt.phi = Math.max(0.12, Math.min(1.5, tgt.phi - dy * 0.007))
  prevMouse = { x: e.clientX, y: e.clientY }
  scheduleRender()
}
function onMouseUp() {
  isDragging = false
}
function onWheel(e: WheelEvent) {
  if (e.cancelable) e.preventDefault()
  tgt.r = Math.max(0.35, Math.min(1.8, tgt.r + e.deltaY * 0.0005))
  scheduleRender()
}

let lastTouchDist = 0
function onTouchStart(e: TouchEvent) {
  if (e.cancelable) e.preventDefault()
  if (e.touches.length === 1) {
    isDragging = true
    prevMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY }
    scheduleRender()
  } else if (e.touches.length === 2) {
    isDragging = false
    lastTouchDist = Math.hypot(
      e.touches[0].clientX - e.touches[1].clientX,
      e.touches[0].clientY - e.touches[1].clientY,
    )
    scheduleRender()
  }
}
function onTouchMove(e: TouchEvent) {
  if (e.cancelable) e.preventDefault()
  if (e.touches.length === 1 && isDragging) {
    const dx = e.touches[0].clientX - prevMouse.x
    const dy = e.touches[0].clientY - prevMouse.y
    tgt.theta -= dx * 0.009
    tgt.phi = Math.max(0.12, Math.min(1.5, tgt.phi - dy * 0.007))
    prevMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY }
    scheduleRender()
  } else if (e.touches.length === 2) {
    const d = Math.hypot(
      e.touches[0].clientX - e.touches[1].clientX,
      e.touches[0].clientY - e.touches[1].clientY,
    )
    tgt.r = Math.max(0.35, Math.min(1.8, tgt.r - (d - lastTouchDist) * 0.001))
    lastTouchDist = d
    scheduleRender()
  }
}
function onTouchEnd(e: TouchEvent) {
  if (e.touches.length === 1) {
    isDragging = true
    prevMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY }
  } else {
    isDragging = false
  }
}

onMounted(() => {
  disposed = false
  isActiveView = true
  void initScene().catch((err) => {
    loadError.value = `三维视图初始化失败: ${err instanceof Error ? err.message : String(err)}`
  })
  const c = canvas.value
  if (!c) return
  c.addEventListener('mousedown', onMouseDown)
  window.addEventListener('mousemove', onMouseMove)
  window.addEventListener('mouseup', onMouseUp)
  c.addEventListener('wheel', onWheel, { passive: false })
  c.addEventListener('touchstart', onTouchStart, { passive: false })
  c.addEventListener('touchmove', onTouchMove, { passive: false })
  c.addEventListener('touchend', onTouchEnd)
  c.addEventListener('touchcancel', onTouchEnd)
  cleanupFns.push(() => {
    c.removeEventListener('mousedown', onMouseDown)
    window.removeEventListener('mousemove', onMouseMove)
    window.removeEventListener('mouseup', onMouseUp)
    c.removeEventListener('wheel', onWheel)
    c.removeEventListener('touchstart', onTouchStart)
    c.removeEventListener('touchmove', onTouchMove)
    c.removeEventListener('touchend', onTouchEnd)
    c.removeEventListener('touchcancel', onTouchEnd)
  })
})

onActivated(() => {
  isActiveView = true
  scheduleRender()
  if (showPointCloud.value) {
    void pollPointCloudOnce()
  }
})

onDeactivated(() => {
  isActiveView = false
  stopPointCloudPolling()
  stopRenderLoop()
})

onBeforeUnmount(() => {
  disposed = true
  stopRenderLoop()
  cleanupFns.forEach(fn => fn())
  cleanupFns.length = 0
  const disposedMats = new Set<THREE.Material>()
  scene?.traverse((obj) => {
    const renderable = obj as THREE.Mesh
    if (renderable.geometry && !isSharedCachedGeometry(renderable.geometry)) {
      renderable.geometry.dispose()
    }
    const material = renderable.material
    if (Array.isArray(material)) {
      material.forEach((m) => {
        if (!disposedMats.has(m)) {
          disposedMats.add(m)
          m.dispose()
        }
      })
    } else if (material && !disposedMats.has(material)) {
      disposedMats.add(material)
      material.dispose()
    }
  })
  if (materialPool) {
    Object.values(materialPool).forEach((m) => {
      if (!disposedMats.has(m)) {
        disposedMats.add(m)
        m.dispose()
      }
    })
    materialPool = null
  }
  stopPointCloudPolling()
  clearPointCloudMesh()
  renderer?.dispose()
  renderer = null
  scene = null
  camera = null
  robot = null
  robotGroup = null
})

watch(() => props.ticks, (val) => {
  if (!robot || !val || !Object.keys(val).length) return
  applyJointTargets(buildJointValues(val), false)
  maybeAutoFit()
}, { deep: true })

watch(() => props.calibration, () => {
  if (!robot) return
  applyJointTargets(buildJointValues(props.ticks), true)
}, { deep: true })

watch(() => props.showGrid, (visible) => {
  if (grid) {
    grid.visible = visible
    scheduleRender()
  }
})

watch(() => props.showAxes, (visible) => {
  if (axes) {
    axes.visible = visible
    scheduleRender()
  }
})

watch(() => props.targetMarker, () => {
  syncTargetMarker()
}, { deep: true })
</script>

<style scoped>
.robot-viewer {
  position: relative;
  width: 100%;
  height: 100%;
  min-height: 220px;
  border-radius: 8px;
  overflow: hidden;
  background: #d8dde4;
  cursor: grab;
  user-select: none;
  -webkit-user-select: none;
  touch-action: none;
  overscroll-behavior: contain;
  contain: layout style size;
}

.robot-viewer:active { cursor: grabbing; }

.viewer-canvas {
  display: block;
  width: 100% !important;
  height: 100% !important;
  touch-action: none;
}

.viewer-loading,
.viewer-error {
  position: absolute;
  inset: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 0 16px;
  text-align: center;
  font-size: 12px;
  color: #64748b;
  pointer-events: none;
  z-index: 2;
}

.loading-dot {
  margin-right: 6px;
  color: #3b82f6;
  animation: pulse 1.2s ease-in-out infinite;
}

@keyframes pulse {
  0%, 100% { opacity: 0.3; }
  50% { opacity: 1; }
}

.viewer-hint {
  position: absolute;
  right: 10px;
  bottom: 8px;
  padding: 2px 8px;
  border-radius: 999px;
  background: rgba(255, 255, 255, 0.72);
  backdrop-filter: blur(8px);
  font-size: 11px;
  color: #475569;
  pointer-events: none;
}

@media (max-width: 820px), (hover: none) and (pointer: coarse) {
  .viewer-hint {
    display: none;
  }
}

.viewer-pc-btn {
  position: absolute;
  top: 10px;
  right: 10px;
  z-index: 6;
  touch-action: manipulation;
  height: 28px;
  padding: 0 11px;
  border-radius: 999px;
  border: 1px solid rgba(148, 163, 184, 0.45);
  background: rgba(255, 255, 255, 0.88);
  color: #334155;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  backdrop-filter: blur(6px);
  transition: all 0.15s ease;
}

.viewer-pc-btn:hover {
  border-color: #2563eb;
  color: #1d4ed8;
}

.viewer-pc-btn.active {
  background: #2563eb;
  border-color: #2563eb;
  color: #ffffff;
}

</style>
