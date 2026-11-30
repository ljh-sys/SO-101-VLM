<template>
  <div ref="container" class="robot-viewer">
    <div v-if="loadError" class="viewer-error">{{ loadError }}</div>
    <div v-else-if="!ready" class="viewer-loading">
      <span class="loading-dot">●</span> 加载模型…
    </div>
    <canvas ref="canvas" class="viewer-canvas" />
    <div class="viewer-hint">拖拽旋转 · 滚轮缩放</div>
  </div>
</template>

<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'
import * as THREE from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'
import URDFLoader from 'urdf-loader'
import type { URDFRobot } from 'urdf-loader'
import {
  GRIPPER_OPEN_TICK,
  calibratedJointValues,
  defaultArmViewCalibration,
} from '../armCalibration'
import type { ArmViewCalibration } from '../armCalibration'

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
  showAxes: true,
  targetMarker: null,
})

// 模板引用
const container = ref<HTMLDivElement | null>(null)
const canvas = ref<HTMLCanvasElement | null>(null)
const ready = ref(false)
const loadError = ref('')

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
let meshesReady = false
let autoFitPending = true
const cleanupFns: Array<() => void> = []

// 轨道控制状态
let isDragging = false
let prevMouse = { x: 0, y: 0 }
const DEFAULT_TARGET = { x: 0.08, y: 0.22, z: 0 }
const TARGET = { ...DEFAULT_TARGET }
const sph = { r: 0.95, phi: 0.9, theta: 0.52 }
const tgt = { r: 0.95, phi: 0.9, theta: 0.52 }

type ViewName = 'iso' | 'front' | 'side' | 'top'

const VIEW_PRESETS: Record<ViewName, { r: number; phi: number; theta: number }> = {
  iso: { r: 0.95, phi: 0.9, theta: 0.52 },
  front: { r: 1.0, phi: 1.22, theta: 0 },
  side: { r: 1.02, phi: 1.22, theta: Math.PI / 2 },
  top: { r: 1.05, phi: 0.2, theta: 0.52 },
}

function setView(name: ViewName): void {
  const preset = VIEW_PRESETS[name] || VIEW_PRESETS.iso
  tgt.r = preset.r
  tgt.phi = preset.phi
  tgt.theta = preset.theta
}

function resetView(): void {
  TARGET.x = DEFAULT_TARGET.x
  TARGET.y = DEFAULT_TARGET.y
  TARGET.z = DEFAULT_TARGET.z
  setView('iso')
}

function fitView(): void {
  if (!robotGroup || !camera) return
  robotGroup.updateMatrixWorld(true)
  const sphere = new THREE.Box3()
    .setFromObject(robotGroup)
    .getBoundingSphere(new THREE.Sphere())
  if (!Number.isFinite(sphere.radius) || sphere.radius <= 0) return
  const fovV = THREE.MathUtils.degToRad(camera.fov)
  const fovH = 2 * Math.atan(Math.tan(fovV / 2) * camera.aspect)
  const halfFov = Math.min(fovV, fovH) / 2
  TARGET.x = sphere.center.x
  TARGET.y = Math.max(0.08, sphere.center.y)
  TARGET.z = sphere.center.z
  tgt.r = Math.max(0.35, Math.min(1.8, (sphere.radius / Math.sin(halfFov)) * 1.15))
}

function maybeAutoFit(): void {
  if (!autoFitPending || !meshesReady || !robotGroup) return
  if (Object.keys(props.ticks).length < 6) return
  autoFitPending = false
  fitView()
}

defineExpose({ setView, resetView, fitView })

function syncTargetMarker(): void {
  if (!markerGroup) return
  if (!props.targetMarker) {
    markerGroup.visible = false
    return
  }
  markerGroup.visible = true
  markerGroup.position.set(props.targetMarker[0], props.targetMarker[1], props.targetMarker[2])
}

// 材质工厂
function materialFor(filename: string): THREE.MeshStandardMaterial {
  if (filename.includes('sts3215') || filename.includes('motor'))
    return new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.5, metalness: 0.3 })
  if (filename.includes('waveshare') || filename.includes('plate'))
    return new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.4, metalness: 0.6 })
  return new THREE.MeshStandardMaterial({ color: 0xfcd34d, roughness: 0.6, metalness: 0.05 })
}

// 初始化
function initScene() {
  if (!canvas.value || !container.value) return
  const w = container.value.clientWidth || 300
  const h = container.value.clientHeight || 220

  try {
    renderer = new THREE.WebGLRenderer({ canvas: canvas.value, antialias: true, alpha: true })
  } catch (err) {
    loadError.value = '当前浏览器无法创建 WebGL 上下文，请检查硬件加速设置'
    return
  }
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
  renderer.setSize(w, h)
  renderer.shadowMap.enabled = true
  renderer.shadowMap.type = THREE.PCFShadowMap
  renderer.outputColorSpace = THREE.SRGBColorSpace

  scene = new THREE.Scene()
  scene.background = new THREE.Color(0xd8dde4)

  camera = new THREE.PerspectiveCamera(42, w / h, 0.001, 10)

  // 低眩光柔和工业棚拍布光（暖主光 + 冷轮廓补光）
  scene.add(new THREE.AmbientLight(0xf8fafc, 0.72))
  const sun = new THREE.DirectionalLight(0xfffaf0, 1.08)
  sun.position.set(0.6, 1.5, 0.9)
  sun.castShadow = true
  sun.shadow.mapSize.set(1024, 1024)
  scene.add(sun)
  const fill = new THREE.DirectionalLight(0xcbd5e1, 0.42)
  fill.position.set(-1, 0.5, -0.5)
  scene.add(fill)

  // 哑光深灰地面（承接机械臂柔和投影）+ 工程网格与坐标轴
  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(0.9, 0.9),
    new THREE.MeshStandardMaterial({ color: 0xc2c9d4, roughness: 0.92, metalness: 0.04 })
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

  // 加载 URDF
  const manager = new THREE.LoadingManager()
  manager.onLoad = () => {
    meshesReady = true
    maybeAutoFit()
  }
  const loader = new URDFLoader(manager)
  loader.loadMeshCb = (
    path: string,
    _manager: THREE.LoadingManager,
    _material: THREE.Material,
    done: (mesh: THREE.Object3D, err?: Error) => void
  ) => {
    const filename = path.split('/').pop()!
    const url = `/robot/assets/${filename}`
    const stlLoader = new STLLoader(manager)
    stlLoader.load(
      url,
      (geo: THREE.BufferGeometry) => {
        geo.computeVertexNormals()
        const mesh = new THREE.Mesh(geo, materialFor(filename))
        mesh.castShadow = true
        mesh.receiveShadow = true
        done(mesh)
      },
      undefined,
      (err: unknown) => {
        const mesh = new THREE.Object3D()
        done(mesh, err instanceof Error ? err : new Error(String(err)))
      }
    )
  }

  loader.load(
    '/robot/so101.urdf',
    (urdfRobot: URDFRobot) => {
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

      scene!.add(wrapper)
      robotGroup = wrapper
      robot.setJointValues(buildJointValues(props.ticks))
      ready.value = true
      maybeAutoFit()
    },
    undefined,
    (err: unknown) => {
      loadError.value = `URDF 加载失败: ${String(err)}`
    }
  )

  // 渲染循环
  function animate() {
    rafId = requestAnimationFrame(animate)
    sph.phi += (tgt.phi - sph.phi) * 0.14
    sph.theta += (tgt.theta - sph.theta) * 0.14
    sph.r += (tgt.r - sph.r) * 0.14
    if (camera) {
      camera.position.set(
        TARGET.x + sph.r * Math.sin(sph.phi) * Math.sin(sph.theta),
        TARGET.y + sph.r * Math.cos(sph.phi),
        TARGET.z + sph.r * Math.sin(sph.phi) * Math.cos(sph.theta),
      )
      camera.lookAt(TARGET.x, TARGET.y, TARGET.z)
    }
    renderer!.render(scene!, camera!)
  }
  animate()

  // 尺寸变化
  const ro = new ResizeObserver(() => {
    if (!container.value || !renderer || !camera) return
    const w = container.value.clientWidth
    const h = container.value.clientHeight
    if (!w || !h) return
    renderer.setSize(w, h)
    camera.aspect = w / h
    camera.updateProjectionMatrix()
  })
  ro.observe(container.value)
  cleanupFns.push(() => ro.disconnect())
}

// 轨道交互
function onMouseDown(e: MouseEvent) { isDragging = true; prevMouse = { x: e.clientX, y: e.clientY } }
function onMouseMove(e: MouseEvent) {
  if (!isDragging) return
  const dx = e.clientX - prevMouse.x
  const dy = e.clientY - prevMouse.y
  tgt.theta -= dx * 0.009
  tgt.phi = Math.max(0.12, Math.min(1.5, tgt.phi - dy * 0.007))
  prevMouse = { x: e.clientX, y: e.clientY }
}
function onMouseUp() { isDragging = false }
function onWheel(e: WheelEvent) {
  tgt.r = Math.max(0.35, Math.min(1.8, tgt.r + e.deltaY * 0.0005))
}

let lastTouchDist = 0
function onTouchStart(e: TouchEvent) {
  if (e.touches.length === 1) { isDragging = true; prevMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY } }
  if (e.touches.length === 2) { lastTouchDist = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY) }
}
function onTouchMove(e: TouchEvent) {
  if (e.touches.length === 1 && isDragging) {
    const dx = e.touches[0].clientX - prevMouse.x
    const dy = e.touches[0].clientY - prevMouse.y
    tgt.theta -= dx * 0.009; tgt.phi = Math.max(0.12, Math.min(1.5, tgt.phi - dy * 0.007))
    prevMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY }
  }
  if (e.touches.length === 2) {
    const d = Math.hypot(e.touches[0].clientX - e.touches[1].clientX, e.touches[0].clientY - e.touches[1].clientY)
    tgt.r = Math.max(0.35, Math.min(1.8, tgt.r - (d - lastTouchDist) * 0.001))
    lastTouchDist = d
  }
}
function onTouchEnd() { isDragging = false }

onMounted(() => {
  try {
    initScene()
  } catch (err) {
    loadError.value = `三维视图初始化失败: ${err instanceof Error ? err.message : String(err)}`
  }
  const c = canvas.value
  if (!c) return
  c.addEventListener('mousedown', onMouseDown)
  window.addEventListener('mousemove', onMouseMove)
  window.addEventListener('mouseup', onMouseUp)
  c.addEventListener('wheel', onWheel, { passive: true })
  c.addEventListener('touchstart', onTouchStart, { passive: true })
  c.addEventListener('touchmove', onTouchMove, { passive: true })
  c.addEventListener('touchend', onTouchEnd)
  cleanupFns.push(() => {
    c.removeEventListener('mousedown', onMouseDown)
    window.removeEventListener('mousemove', onMouseMove)
    window.removeEventListener('mouseup', onMouseUp)
    c.removeEventListener('wheel', onWheel)
    c.removeEventListener('touchstart', onTouchStart)
    c.removeEventListener('touchmove', onTouchMove)
    c.removeEventListener('touchend', onTouchEnd)
  })
})

onBeforeUnmount(() => {
  cancelAnimationFrame(rafId)
  cleanupFns.forEach(fn => fn())
  scene?.traverse((obj) => {
    const renderable = obj as THREE.Mesh
    if (!renderable.geometry) return
    renderable.geometry.dispose()
    const material = renderable.material
    if (Array.isArray(material)) material.forEach(m => m.dispose())
    else material?.dispose()
  })
  renderer?.dispose()
})

watch(() => props.ticks, (val) => {
  if (!robot || !val || !Object.keys(val).length) return
  robot.setJointValues(buildJointValues(val))
  maybeAutoFit()
}, { deep: true })

watch(() => props.calibration, () => {
  if (!robot) return
  robot.setJointValues(buildJointValues(props.ticks))
}, { deep: true })

watch(() => props.showGrid, (visible) => {
  if (grid) grid.visible = visible
})

watch(() => props.showAxes, (visible) => {
  if (axes) axes.visible = visible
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
  background: #0d1117;
  cursor: grab;
  user-select: none;
}

.robot-viewer:active { cursor: grabbing; }

.viewer-canvas {
  display: block;
  width: 100% !important;
  height: 100% !important;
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

.viewer-error { color: #ef4444; }

.loading-dot {
  margin-right: 6px;
  color: #3b82f6;
  animation: blink 1.2s infinite;
}

@keyframes blink {
  0%, 100% { opacity: 1; }
  50% { opacity: 0.2; }
}

.viewer-hint {
  position: absolute;
  bottom: 6px;
  right: 8px;
  font-size: 10px;
  color: #334155;
  pointer-events: none;
  user-select: none;
}
</style>
