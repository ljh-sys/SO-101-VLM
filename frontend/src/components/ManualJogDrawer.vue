<template>
  <div class="jog-drawer">
    <div class="jog-bar">
      <div class="step-seg">
        <button
          v-for="s in [5, 15, 30]"
          :key="s"
          type="button"
          class="seg-pill"
          :class="{ active: stepDistance === s }"
          @click="stepDistance = s"
        >
          {{ s }}<small>mm</small>
        </button>
      </div>
      <a-tooltip title="键盘微调：WASD/方向键 XY · R/F 升降 · O/C 开合爪 · 1/2/3 步长">
        <label class="kb-toggle">
          <span class="kb-icon" aria-hidden="true">⌨</span>
          <a-switch v-model:checked="keyboardEnabled" size="small" />
        </label>
      </a-tooltip>
    </div>

    <div class="jog-pads">
      <!-- 左侧 3x2 水平方向键 -->
      <div class="pad-group">
        <div class="pad-row">
          <span class="pad-spacer" />
          <a-tooltip title="向前 +X (W / ↑ · 长按连续)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || (busy && activeAction !== '向前')"
              :loading="activeAction === '向前'"
              @pointerdown.prevent="startHold('向前')"
              @pointerup="stopHold"
              @pointerleave="stopHold"
              @pointercancel="stopHold"
            >
              <template #icon><ArrowUpOutlined /></template>
            </a-button>
          </a-tooltip>
          <span class="pad-spacer" />
        </div>
        <div class="pad-row">
          <a-tooltip title="向左 +Y (A / ← · 长按连续)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || (busy && activeAction !== '向左')"
              :loading="activeAction === '向左'"
              @pointerdown.prevent="startHold('向左')"
              @pointerup="stopHold"
              @pointerleave="stopHold"
              @pointercancel="stopHold"
            >
              <template #icon><ArrowLeftOutlined /></template>
            </a-button>
          </a-tooltip>
          <a-tooltip title="向后 -X (S / ↓ · 长按连续)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || (busy && activeAction !== '向后')"
              :loading="activeAction === '向后'"
              @pointerdown.prevent="startHold('向后')"
              @pointerup="stopHold"
              @pointerleave="stopHold"
              @pointercancel="stopHold"
            >
              <template #icon><ArrowDownOutlined /></template>
            </a-button>
          </a-tooltip>
          <a-tooltip title="向右 -Y (D / → · 长按连续)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || (busy && activeAction !== '向右')"
              :loading="activeAction === '向右'"
              @pointerdown.prevent="startHold('向右')"
              @pointerup="stopHold"
              @pointerleave="stopHold"
              @pointercancel="stopHold"
            >
              <template #icon><ArrowRightOutlined /></template>
            </a-button>
          </a-tooltip>
        </div>
      </div>

      <span class="pad-divider" />

      <!-- 右侧 3x2 升降与夹爪键（与左侧完全对称齐高） -->
      <div class="pad-group">
        <div class="pad-row">
          <a-tooltip title="上升 +Z (R / PgUp · 长按连续)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || (busy && activeAction !== '向上')"
              :loading="activeAction === '向上'"
              @pointerdown.prevent="startHold('向上')"
              @pointerup="stopHold"
              @pointerleave="stopHold"
              @pointercancel="stopHold"
            >
              <template #icon><UpOutlined /></template>
            </a-button>
          </a-tooltip>
          <a-tooltip title="抬起至安全高度">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || busy"
              :loading="activeAction === '抬起'"
              @click="triggerSingle('抬起')"
            >
              <template #icon><VerticalAlignTopOutlined /></template>
            </a-button>
          </a-tooltip>
          <a-tooltip title="张开夹爪 (O)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || busy"
              :loading="activeAction === '张爪'"
              @click="triggerSingle('张爪')"
            >
              <template #icon><ArrowsAltOutlined /></template>
            </a-button>
          </a-tooltip>
        </div>
        <div class="pad-row">
          <a-tooltip title="下降 -Z (F / PgDn · 长按连续)">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || (busy && activeAction !== '向下')"
              :loading="activeAction === '向下'"
              @pointerdown.prevent="startHold('向下')"
              @pointerup="stopHold"
              @pointerleave="stopHold"
              @pointercancel="stopHold"
            >
              <template #icon><DownOutlined /></template>
            </a-button>
          </a-tooltip>
          <a-tooltip title="下探至抓取深度">
            <a-button
              size="small"
              class="key-btn"
              :disabled="disabled || busy"
              :loading="activeAction === '下探'"
              @click="triggerSingle('下探')"
            >
              <template #icon><VerticalAlignBottomOutlined /></template>
            </a-button>
          </a-tooltip>
          <a-tooltip title="闭合夹爪 (C)">
            <a-button
              size="small"
              type="primary"
              class="key-btn"
              :disabled="disabled || busy"
              :loading="activeAction === '闭爪'"
              @click="triggerSingle('闭爪')"
            >
              <template #icon><ShrinkOutlined /></template>
            </a-button>
          </a-tooltip>
        </div>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'
import {
  Button as AButton,
  Switch as ASwitch,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  ArrowDownOutlined,
  ArrowLeftOutlined,
  ArrowRightOutlined,
  ArrowsAltOutlined,
  ArrowUpOutlined,
  DownOutlined,
  ShrinkOutlined,
  UpOutlined,
  VerticalAlignBottomOutlined,
  VerticalAlignTopOutlined,
} from '@ant-design/icons-vue'

const props = withDefaults(
  defineProps<{
    disabled?: boolean
    busy?: boolean
    activeAction?: string | null
    executeAction: (action: string, stepMm: number, silent?: boolean) => Promise<boolean>
    defaultKeyboard?: boolean
  }>(),
  {
    disabled: false,
    busy: false,
    activeAction: null,
    defaultKeyboard: true,
  },
)

const stepDistance = ref(15)
const keyboardEnabled = ref(props.defaultKeyboard)

let holdingAction: string | null = null
let holdLoopRunning = false
let heldKey: string | null = null

async function runHoldLoop(action: string): Promise<void> {
  if (holdLoopRunning) return
  holdLoopRunning = true
  let stepIndex = 0
  try {
    while (holdingAction === action && !props.disabled) {
      const ok = await props.executeAction(action, stepDistance.value, stepIndex > 0)
      stepIndex += 1
      if (!ok || holdingAction !== action) break
      await new Promise((resolve) => setTimeout(resolve, 90))
    }
  } finally {
    holdLoopRunning = false
  }
}

function startHold(action: string): void {
  if (props.disabled) return
  holdingAction = action
  void runHoldLoop(action)
}

function stopHold(): void {
  holdingAction = null
  heldKey = null
}

function triggerSingle(action: string): void {
  if (props.disabled || props.busy) return
  void props.executeAction(action, stepDistance.value, false)
}

function isEditableTarget(el: EventTarget | null): boolean {
  if (!(el instanceof HTMLElement)) return false
  const tag = el.tagName.toLowerCase()
  return tag === 'input' || tag === 'textarea' || tag === 'select' || el.isContentEditable
}

function keyToAction(e: KeyboardEvent): { action?: string; step?: number; continuous?: boolean } | null {
  if (e.ctrlKey || e.metaKey || e.altKey) return null
  const key = e.key.toLowerCase()
  if (key === '1') return { step: 5 }
  if (key === '2') return { step: 15 }
  if (key === '3') return { step: 30 }
  if (key === 'w' || key === 'arrowup') return { action: '向前', continuous: true }
  if (key === 's' || key === 'arrowdown') return { action: '向后', continuous: true }
  if (key === 'a' || key === 'arrowleft') return { action: '向左', continuous: true }
  if (key === 'd' || key === 'arrowright') return { action: '向右', continuous: true }
  if (key === 'r' || key === 'pageup') return { action: '向上', continuous: true }
  if (key === 'f' || key === 'pagedown') return { action: '向下', continuous: true }
  if (key === 'o') return { action: '张爪', continuous: false }
  if (key === 'c') return { action: '闭爪', continuous: false }
  return null
}

function onKeyDown(e: KeyboardEvent): void {
  if (!keyboardEnabled.value || props.disabled || isEditableTarget(e.target)) return
  const mapped = keyToAction(e)
  if (!mapped) return
  e.preventDefault()
  if (mapped.step !== undefined) {
    stepDistance.value = mapped.step
    return
  }
  if (!mapped.action) return
  if (mapped.continuous) {
    if (e.repeat) return
    heldKey = e.key.toLowerCase()
    startHold(mapped.action)
  } else if (!e.repeat) {
    triggerSingle(mapped.action)
  }
}

function onKeyUp(e: KeyboardEvent): void {
  if (heldKey && e.key.toLowerCase() === heldKey) {
    stopHold()
  }
}

onMounted(() => {
  window.addEventListener('keydown', onKeyDown)
  window.addEventListener('keyup', onKeyUp)
  window.addEventListener('blur', stopHold)
})

onBeforeUnmount(() => {
  stopHold()
  window.removeEventListener('keydown', onKeyDown)
  window.removeEventListener('keyup', onKeyUp)
  window.removeEventListener('blur', stopHold)
})
</script>

<style scoped>
.jog-drawer {
  margin-top: 14px;
  padding-top: 14px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
}

.jog-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 12px;
}

.step-seg {
  display: inline-flex;
  padding: 2px;
  border-radius: 8px;
  background: #f1f5f9;
  gap: 2px;
}

.seg-pill {
  border: none;
  background: transparent;
  padding: 3px 9px;
  border-radius: 6px;
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
  cursor: pointer;
  transition: background-color 0.15s, color 0.15s, box-shadow 0.15s;
}

.seg-pill small {
  font-size: 10px;
  margin-left: 1px;
  opacity: 0.75;
}

.seg-pill.active {
  background: #ffffff;
  color: #0f172a;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.08);
}

.kb-toggle {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  cursor: pointer;
  user-select: none;
}

.kb-icon {
  font-size: 14px;
  line-height: 1;
  color: #64748b;
}

.jog-pads {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
}

.pad-group {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.pad-row {
  display: grid;
  grid-template-columns: repeat(3, 36px);
  gap: 6px;
}

.pad-spacer {
  width: 36px;
  height: 32px;
}

.pad-divider {
  width: 1px;
  height: 56px;
  background: rgba(15, 23, 42, 0.07);
  flex-shrink: 0;
}

.key-btn {
  width: 36px;
  height: 32px;
  padding: 0;
  border-radius: 8px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
</style>
