<template>
  <header class="app-header">
    <div class="brand-wrap">
      <button
        v-if="props.hasSidebar"
        type="button"
        class="rail-toggle-btn"
        :aria-expanded="mobileSidebarOpen ? 'true' : 'false'"
        aria-label="展开或收起侧边栏"
        title="展开/收起侧边栏"
        @click="toggleMobileSidebar"
      >
        <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">
          <rect x="3" y="4" width="18" height="16" rx="2.5" />
          <line x1="9" y1="4" x2="9" y2="20" />
        </svg>
      </button>
      <RouterLink to="/" class="brand" title="SO-101-VLM 具身视觉控制台" aria-label="SO-101-VLM 具身视觉控制台">
        <RobotLogo :size="34" />
      </RouterLink>
    </div>

    <nav ref="tabsNavRef" class="app-tabs" aria-label="主导航">
      <span ref="tabIndicatorRef" class="tab-indicator" aria-hidden="true" />
      <RouterLink
        v-for="tab in NAV_TABS"
        :key="tab.to"
        :to="tab.to"
        :data-to="tab.to"
        class="app-tab"
        :class="{ active: isTabActive(tab.to) }"
        :aria-current="isTabActive(tab.to) ? 'page' : undefined"
        @mouseenter="prefetchRoute(tab.to)"
        @focus="prefetchRoute(tab.to)"
      >
        <svg class="tab-icon" viewBox="0 0 16 16" fill="none" aria-hidden="true">
          <path
            :d="tab.icon"
            stroke="currentColor"
            :stroke-width="isTabActive(tab.to) ? '1.65' : '1.45'"
            stroke-linecap="round"
            stroke-linejoin="round"
          />
        </svg>
        <span class="tab-label" :data-label="tab.label">{{ tab.label }}</span>
      </RouterLink>
    </nav>

    <div class="header-right">
      <div class="ctrl-dock">
        <a-tooltip :title="statusTooltip">
          <span class="status-pill" :class="statusPillClass">
            <span class="status-dot" />
            <span class="status-pill-text">{{ statusPillText }}</span>
          </span>
        </a-tooltip>

        <a-tooltip v-if="healthAlertText && !busOffline" :title="healthAlertText">
          <span class="health-pill" :class="healthLevel">
            {{ healthLevel === 'critical' ? '硬件告警' : '预警' }}
          </span>
        </a-tooltip>

        <span class="dock-sep" aria-hidden="true" />

        <button
          type="button"
          class="dock-btn teach-btn"
          :class="{ active: teachMode }"
          :disabled="!effectiveConnected || togglingTeachMode"
          :title="teachMode ? '退出示教模式并锁定舵机力矩' : '进入示教模式（释放力矩，可手扶机械臂记录位姿）'"
          @click="onToggleTeachMode"
        >
          <svg class="btn-icon" viewBox="0 0 16 16" fill="none" aria-hidden="true">
            <path
              v-if="teachMode"
              d="M4.8 7.5V5.4a3.2 3.2 0 0 1 6.4 0v2.1M4 7.5h8a1 1 0 0 1 1 1v4a1.3 1.3 0 0 1-1.3 1.3H4.3A1.3 1.3 0 0 1 3 12.5v-4a1 1 0 0 1 1-1Z"
              stroke="currentColor"
              stroke-width="1.5"
              stroke-linecap="round"
              stroke-linejoin="round"
            />
            <path
              v-else
              d="M5.2 7.5V5.5a2.8 2.8 0 0 1 5.4-1M4 7.5h8a1 1 0 0 1 1 1v4a1.3 1.3 0 0 1-1.3 1.3H4.3A1.3 1.3 0 0 1 3 12.5v-4a1 1 0 0 1 1-1Z"
              stroke="currentColor"
              stroke-width="1.45"
              stroke-linecap="round"
              stroke-linejoin="round"
            />
          </svg>
          <span>{{ teachMode ? '退出示教' : '示教模式' }}</span>
        </button>

        <button
          type="button"
          class="dock-btn estop-btn"
          :disabled="stopping"
          title="紧急停止所有运动并释放力矩"
          @click="onEmergencyStop"
        >
          <svg class="btn-icon estop-icon" viewBox="0 0 16 16" fill="none" aria-hidden="true">
            <circle cx="8" cy="8" r="6.2" stroke="currentColor" stroke-width="1.5" opacity="0.88" />
            <rect x="5.6" y="5.6" width="4.8" height="4.8" rx="1.1" fill="currentColor" />
          </svg>
          <span>{{ stopping ? '急停中' : '急停' }}</span>
        </button>
      </div>

      <a-dropdown
        v-if="authUser"
        v-model:open="accountMenuOpen"
        placement="bottomRight"
        :trigger="['click']"
      >
        <button
          type="button"
          class="account-btn"
          :class="{ open: accountMenuOpen }"
          :title="authUser.device_label || authUser.username"
        >
          <svg class="account-icon" viewBox="0 0 16 16" fill="none" aria-hidden="true">
            <circle cx="8" cy="5.4" r="2.5" stroke="currentColor" stroke-width="1.45" />
            <path d="M3.4 13.2c.6-2.2 2.3-3.4 4.6-3.4s4 1.2 4.6 3.4" stroke="currentColor" stroke-width="1.45" stroke-linecap="round" />
          </svg>
          <span class="account-name">{{ authUser.username }}</span>
          <svg class="account-chevron" viewBox="0 0 12 12" fill="none" aria-hidden="true">
            <path d="M3 4.6 6 7.6 9 4.6" stroke="currentColor" stroke-width="1.45" stroke-linecap="round" stroke-linejoin="round" />
          </svg>
        </button>
        <template #overlay>
          <div class="so101-account-popover" role="menu">
            <div class="so101-popover-head">
              <div class="so101-popover-title-row">
                <strong>{{ authUser.username }}</strong>
                <span class="so101-popover-online" title="当前在线" />
              </div>
              <span class="so101-popover-sub">{{ authUser.device_label || '独立设备账号' }}</span>
            </div>
            <button type="button" class="so101-popover-item" role="menuitem" @click="openPasswordModal">
              <svg viewBox="0 0 16 16" fill="none" aria-hidden="true">
                <circle cx="6.2" cy="7.5" r="2.7" stroke="currentColor" stroke-width="1.45" />
                <path d="M8.5 9.1 13 13.6M11 11.6l1.3-1.3M12.4 13l1.1-1.1" stroke="currentColor" stroke-width="1.45" stroke-linecap="round" stroke-linejoin="round" />
              </svg>
              <span>修改密码</span>
            </button>
            <div class="so101-popover-divider" />
            <button type="button" class="so101-popover-item is-danger" role="menuitem" @click="onLogout">
              <svg viewBox="0 0 16 16" fill="none" aria-hidden="true">
                <path d="M6.2 3.2H4.3A1.3 1.3 0 0 0 3 4.5v7a1.3 1.3 0 0 0 1.3 1.3h1.9M10.2 10.8 13 8l-2.8-2.8M12.8 8H6.2" stroke="currentColor" stroke-width="1.45" stroke-linecap="round" stroke-linejoin="round" />
              </svg>
              <span>退出登录</span>
            </button>
          </div>
        </template>
      </a-dropdown>
    </div>

    <a-modal
      v-model:open="pwdModalOpen"
      title="修改账号密码"
      :confirm-loading="savingPwd"
      ok-text="确认修改"
      cancel-text="取消"
      @ok="submitChangePassword"
    >
      <div class="pwd-form">
        <div class="pwd-field">
          <label>原密码</label>
          <a-input-password v-model:value="oldPassword" placeholder="请输入原密码" autocomplete="current-password" />
        </div>
        <div class="pwd-field">
          <label>新密码</label>
          <a-input-password v-model:value="newPassword" placeholder="至少 6 位字符" autocomplete="new-password" />
        </div>
        <div class="pwd-field">
          <label>确认新密码</label>
          <a-input-password v-model:value="confirmNewPassword" placeholder="再次输入新密码" autocomplete="new-password" />
        </div>
      </div>
    </a-modal>
  </header>
</template>

<script setup lang="ts">
import { computed, nextTick, onMounted, onUnmounted, ref, watch } from 'vue'
import {
  App as AntApp,
  Dropdown as ADropdown,
  InputPassword as AInputPassword,
  Modal as AModal,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import { useRoute } from 'vue-router'
import { api, errorMessage } from '../api'
import { prefetchRoute } from '../router'
import { useAuth } from '../composables/useAuth'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useTeachMode } from '../composables/useTeachMode'
import { useMobileSidebar } from '../composables/useMobileSidebar'
import RobotLogo from './RobotLogo.vue'
import { animate, prefersReducedMotion } from '../utils/motionKit'

interface NavTab {
  to: string
  label: string
  icon: string
}

const NAV_TABS: NavTab[] = [
  { to: '/', label: '主页', icon: 'M2.5 7.5 8 3l5.5 4.5M4 6.8V13h3.2V9.8h1.6V13H12V6.8' },
  { to: '/agent', label: '智能体', icon: 'M8 2.2v1.6M4.2 6h7.6a1.4 1.4 0 0 1 1.4 1.4v3.4a1.4 1.4 0 0 1-1.4 1.4H4.2a1.4 1.4 0 0 1-1.4-1.4V7.4A1.4 1.4 0 0 1 4.2 6Zm2.2 3h.01M9.6 9h.01' },
  { to: '/dataset', label: '数采', icon: 'M3 4.5c0-1 2.2-1.8 5-1.8s5 .8 5 1.8m-10 0c0 1 2.2 1.8 5 1.8s5-.8 5-1.8m-10 0V11.5c0 1 2.2 1.8 5 1.8s5-.8 5-1.8V4.5M3 8c0 1 2.2 1.8 5 1.8s5-.8 5-1.8' },
  { to: '/policy', label: '策略', icon: 'M3 11.5 6.2 7.2l3 2.5L13 4.5M10.5 4.5H13V7' },
  { to: '/calibration', label: '标定', icon: 'M8 2.2v2.1M8 11.7v2.1M2.2 8h2.1M11.7 8h2.1M8 10.6a2.6 2.6 0 1 0 0-5.2 2.6 2.6 0 0 0 0 5.2Z' },
  { to: '/settings', label: '设置', icon: 'M8 10.2a2.2 2.2 0 1 0 0-4.4 2.2 2.2 0 0 0 0 4.4Zm5.2-2.2-1.1-.6a4.4 4.4 0 0 0-.4-1l.4-1.2-1.2-1.2-1.2.4a4.4 4.4 0 0 0-1-.4L8 2.8 7.4 3.9a4.4 4.4 0 0 0-1 .4l-1.2-.4L4 5.1l.4 1.2a4.4 4.4 0 0 0-.4 1L2.8 8l1.1.6c.1.35.24.68.4 1l-.4 1.2L5.1 12l1.2-.4c.32.16.65.3 1 .4L8 13.2l.6-1.1c.35-.1.68-.24 1-.4l1.2.4 1.2-1.2-.4-1.2c.16-.32.3-.65.4-1l1.2-.7Z' },
]

const route = useRoute()
const { message } = AntApp.useApp()
const { user: authUser, logoutAccount } = useAuth()
const { mobileSidebarOpen, toggleMobileSidebar, closeMobileSidebar } = useMobileSidebar()
const { teachMode, armConnected, togglingTeachMode, syncTeachModeState, toggleTeachMode } = useTeachMode()
const {
  statusLoaded,
  liveConnected,
  busOffline,
  agentRunning,
  agentDryRun,
  healthLevel,
  healthAlertText,
  healthTelemetry,
  retainRobotStatusPolling,
  releaseRobotStatusPolling,
} = useRobotStatus()

const accountMenuOpen = ref(false)
const pwdModalOpen = ref(false)
const savingPwd = ref(false)
const oldPassword = ref('')
const newPassword = ref('')
const confirmNewPassword = ref('')

function openPasswordModal(): void {
  accountMenuOpen.value = false
  oldPassword.value = ''
  newPassword.value = ''
  confirmNewPassword.value = ''
  pwdModalOpen.value = true
}

async function submitChangePassword(): Promise<void> {
  if (!oldPassword.value || !newPassword.value) {
    message.warning('请填写原密码与新密码')
    return
  }
  if (newPassword.value.length < 6) {
    message.warning('新密码长度不能少于 6 位')
    return
  }
  if (newPassword.value !== confirmNewPassword.value) {
    message.warning('两次输入的新密码不一致')
    return
  }
  savingPwd.value = true
  try {
    await api('/api/auth/password', 'POST', {
      old_password: oldPassword.value,
      new_password: newPassword.value,
    })
    message.success('密码已更新')
    pwdModalOpen.value = false
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    savingPwd.value = false
  }
}

async function onLogout(): Promise<void> {
  accountMenuOpen.value = false
  await logoutAccount()
  window.location.href = '/login'
}

const props = withDefaults(defineProps<{
  connected?: boolean
  statusText?: string
  hasSidebar?: boolean
}>(), {
  connected: false,
  statusText: '',
  hasSidebar: false,
})

watch(() => route.fullPath, () => {
  closeMobileSidebar()
})

const stopping = ref(false)

const effectiveConnected = computed(() => !busOffline.value && (props.connected || armConnected.value || liveConnected.value))

const statusPillText = computed(() => {
  if (busOffline.value) return '连接中断'
  if (agentRunning.value) {
    return agentDryRun.value ? '干跑运行中' : '真机运行中'
  }
  if (!statusLoaded.value && !effectiveConnected.value) return '检测连接'
  return effectiveConnected.value ? '真机已连接' : '未连机'
})

const statusPillClass = computed(() => {
  if (busOffline.value) return 'is-offline'
  if (agentRunning.value) return agentDryRun.value ? 'is-dry' : 'is-running'
  return effectiveConnected.value ? 'is-online' : 'is-offline'
})

const statusTooltip = computed(() => {
  if (busOffline.value) return '串口通信中断，请检查 USB 线或供电'
  const parts: string[] = []
  if (props.statusText) parts.push(props.statusText)
  if (healthTelemetry.value) parts.push(healthTelemetry.value)
  if (healthAlertText.value) parts.push(`告警：${healthAlertText.value}`)
  return parts.join(' · ') || statusPillText.value
})

function isTabActive(to: string): boolean {
  return route.path === to
}

async function onEmergencyStop(): Promise<void> {
  stopping.value = true
  try {
    const res = await api<{ ok: boolean; message?: string }>('/api/emergency-stop', 'POST')
    message.warning(res.message || '已触发全局急停')
  } catch (err) {
    message.error(`急停下发失败: ${errorMessage(err)}`)
  } finally {
    stopping.value = false
  }
}

async function onToggleTeachMode(): Promise<void> {
  try {
    const active = await toggleTeachMode()
    message.success(active ? '已进入示教模式，力矩已释放' : '已退出示教模式，力矩已恢复')
  } catch (err) {
    message.error(`切换失败: ${errorMessage(err)}`)
  }
}

const tabsNavRef = ref<HTMLElement | null>(null)
const tabIndicatorRef = ref<HTMLElement | null>(null)
let indicatorAnim: { stop?: () => void } | null = null
let tabsResizeObs: ResizeObserver | null = null
let indicatorInitialized = false
let lastNavWidth = 0

function stopIndicatorAnim(): void {
  if (indicatorAnim && typeof indicatorAnim.stop === 'function') {
    try {
      indicatorAnim.stop()
    } catch {
      // ignore
    }
    indicatorAnim = null
  }
}

function syncTabIndicator(instant = false): void {
  const nav = tabsNavRef.value
  const ind = tabIndicatorRef.value
  if (!nav || !ind || !nav.isConnected) return
  const active =
    nav.querySelector<HTMLElement>(`.app-tab[data-to="${route.path}"]`)
    || nav.querySelector<HTMLElement>('.app-tab.active')
  if (!active) return
  const x = active.offsetLeft
  const w = active.offsetWidth
  if (w <= 0) return

  lastNavWidth = nav.clientWidth
  const doSpring = !instant && indicatorInitialized && !prefersReducedMotion()
  ind.style.opacity = '1'

  if (doSpring) {
    indicatorAnim = animate(
      ind,
      { x, width: w },
      { type: 'spring', stiffness: 460, damping: 34, mass: 0.78 },
    )
  } else {
    stopIndicatorAnim()
    ind.style.transform = `translateX(${x}px)`
    ind.style.width = `${w}px`
  }
  indicatorInitialized = true
}

watch(
  () => route.path,
  () => {
    syncTabIndicator(false)
  },
)

onMounted(() => {
  void syncTeachModeState()
  retainRobotStatusPolling()
  void nextTick(() => syncTabIndicator(true))
  const nav = tabsNavRef.value
  if (typeof ResizeObserver !== 'undefined' && nav) {
    lastNavWidth = nav.clientWidth
    tabsResizeObs = new ResizeObserver(() => {
      if (!tabsNavRef.value) return
      const nw = tabsNavRef.value.clientWidth
      if (nw > 0 && nw !== lastNavWidth) {
        lastNavWidth = nw
        syncTabIndicator(true)
      }
    })
    tabsResizeObs.observe(nav)
  }
  if (typeof document !== 'undefined' && document.fonts && document.fonts.status !== 'loaded') {
    void document.fonts.ready.then(() => syncTabIndicator(true))
  }
})

onUnmounted(() => {
  if (tabsResizeObs) {
    tabsResizeObs.disconnect()
    tabsResizeObs = null
  }
  stopIndicatorAnim()
  releaseRobotStatusPolling()
})
</script>

<style scoped>
.app-header {
  position: sticky;
  top: 0;
  z-index: 30;
  display: grid;
  grid-template-columns: 1fr auto 1fr;
  align-items: center;
  gap: 16px;
  height: 58px;
  padding: 0 22px;
  background: rgba(255, 255, 255, 0.92);
  backdrop-filter: blur(16px) saturate(1.5);
  -webkit-backdrop-filter: blur(16px) saturate(1.5);
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.brand-wrap {
  justify-self: start;
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
}

.rail-toggle-btn {
  display: none;
  width: 32px;
  height: 32px;
  padding: 0;
  border: 1px solid rgba(15, 23, 42, 0.08);
  border-radius: 9px;
  background: rgba(15, 23, 42, 0.04);
  color: #334155;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  flex-shrink: 0;
  transition: background-color 0.15s ease, color 0.15s ease, border-color 0.15s ease;
}

.rail-toggle-btn:hover {
  background: #ffffff;
  color: #0f172a;
  border-color: rgba(15, 23, 42, 0.16);
}

.rail-toggle-btn svg {
  width: 16px;
  height: 16px;
}

.brand {
  justify-self: start;
  display: flex;
  align-items: center;
  gap: 10px;
  color: inherit;
  text-decoration: none;
  flex-shrink: 0;
  transition: opacity 0.18s ease, transform 0.14s ease;
}

.brand:hover {
  opacity: 0.88;
}

.brand:active {
  transform: scale(0.97);
}

.brand-text {
  display: flex;
  flex-direction: column;
  line-height: 1.2;
}

.brand-text strong {
  font-family: var(--font-display);
  font-size: 15.5px;
  font-weight: 700;
  color: #0f172a;
  letter-spacing: -0.015em;
  white-space: nowrap;
}

.brand-subtitle {
  color: var(--text-tertiary);
  font-size: 11px;
  font-weight: 500;
  letter-spacing: 0.03em;
}

/* 顶部悬浮分段胶囊导航（选中白卡浮起 + 零宽度抖动，与右侧胶囊操作区视觉统一） */
.app-tabs {
  position: relative;
  justify-self: center;
  display: inline-flex;
  align-items: center;
  gap: 3px;
  height: 40px;
  padding: 3px;
  border-radius: 12px;
  background: rgba(15, 23, 42, 0.045);
  border: 1px solid rgba(15, 23, 42, 0.055);
  box-shadow: inset 0 1px 1.5px rgba(15, 23, 42, 0.03);
  min-width: 0;
  max-width: 100%;
  overflow-x: auto;
  scrollbar-width: none;
}

.app-tabs::-webkit-scrollbar {
  display: none;
}

.tab-indicator {
  position: absolute;
  top: 3px;
  left: 0;
  height: 32px;
  border-radius: 9px;
  background: #ffffff;
  box-shadow:
    0 1px 3px rgba(15, 23, 42, 0.09),
    0 0.5px 1px rgba(15, 23, 42, 0.05),
    0 0 0 0.5px rgba(15, 23, 42, 0.05);
  pointer-events: none;
  z-index: 0;
  opacity: 0;
  will-change: transform, width;
}

.app-tab {
  position: relative;
  z-index: 1;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6.5px;
  height: 32px;
  padding: 0 14px;
  border-radius: 9px;
  color: #64748b;
  font-family: var(--font-sans);
  font-size: 14px;
  font-weight: 500;
  letter-spacing: 0.015em;
  text-decoration: none;
  white-space: nowrap;
  flex-shrink: 0;
  user-select: none;
  transition:
    background-color 0.18s cubic-bezier(0.22, 1, 0.36, 1),
    color 0.16s ease,
    box-shadow 0.18s cubic-bezier(0.22, 1, 0.36, 1),
    transform 0.12s cubic-bezier(0.22, 1, 0.36, 1);
}

.app-tab:hover {
  color: #0f172a;
  background: rgba(255, 255, 255, 0.62);
}

.app-tab:active {
  transform: scale(0.97);
}

.app-tab:focus-visible {
  outline: 2px solid #0f172a;
  outline-offset: -1px;
}

.app-tab.active,
.app-tab.active:hover {
  color: #0f172a;
  font-weight: 600;
  background: transparent;
  box-shadow: none;
}

.tab-label {
  display: inline-flex;
  flex-direction: column;
  align-items: center;
  line-height: 1.15;
}

/* 隐藏加粗占位文本，彻底杜绝切换标签时的水平微抖 */
.tab-label::after {
  content: attr(data-label);
  font-weight: 600;
  height: 0;
  visibility: hidden;
  overflow: hidden;
  user-select: none;
  pointer-events: none;
}

.tab-icon {
  width: 15px;
  height: 15px;
  flex-shrink: 0;
  opacity: 0.68;
  transition: opacity 0.16s ease, transform 0.18s cubic-bezier(0.22, 1, 0.36, 1);
}

.app-tab:hover .tab-icon,
.app-tab.active .tab-icon {
  opacity: 1;
}

/* 右侧精致控制台工具组（与主导航胶囊同设计语言） */
.header-right {
  justify-self: end;
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.ctrl-dock {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 40px;
  padding: 3px;
  border-radius: 12px;
  background: rgba(15, 23, 42, 0.042);
  border: 1px solid rgba(15, 23, 42, 0.055);
  box-shadow: inset 0 1px 1.5px rgba(15, 23, 42, 0.03);
}

.dock-sep {
  width: 1px;
  height: 16px;
  margin: 0 2px;
  background: rgba(15, 23, 42, 0.1);
  flex-shrink: 0;
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 7px;
  height: 32px;
  padding: 0 10px 0 11px;
  border-radius: 9px;
  font-size: 12.5px;
  font-weight: 500;
  letter-spacing: 0.01em;
  white-space: nowrap;
  cursor: default;
  transition: background-color 0.2s ease, color 0.2s ease;
}

.status-dot {
  position: relative;
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
}

.status-pill.is-online {
  color: #067647;
}
.status-pill.is-online .status-dot {
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.18);
}

.status-pill.is-running {
  background: rgba(37, 99, 235, 0.08);
  color: #1d4ed8;
}
.status-pill.is-running .status-dot {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.22);
  animation: dot-pulse 1.6s ease-in-out infinite;
}

.status-pill.is-dry {
  color: #b45309;
}
.status-pill.is-dry .status-dot {
  background: #f59e0b;
  box-shadow: 0 0 0 3px rgba(245, 158, 11, 0.18);
}

.status-pill.is-sim {
  color: #6d28d9;
}
.status-pill.is-sim .status-dot {
  background: #7c3aed;
  box-shadow: 0 0 0 3px rgba(124, 58, 237, 0.18);
}

.status-pill.is-offline {
  color: #64748b;
}
.status-pill.is-offline .status-dot {
  background: #94a3b8;
}

@keyframes dot-pulse {
  0%, 100% { box-shadow: 0 0 0 2px rgba(37, 99, 235, 0.28); }
  50% { box-shadow: 0 0 0 5px rgba(37, 99, 235, 0.06); }
}

.health-pill {
  display: inline-flex;
  align-items: center;
  height: 24px;
  padding: 0 8px;
  border-radius: 7px;
  font-size: 11.5px;
  font-weight: 600;
  white-space: nowrap;
}

.health-pill.warn {
  background: #fef3c7;
  color: #b45309;
  border: 1px solid #fcd34d;
}

.health-pill.critical {
  background: #fee2e2;
  color: #b91c1c;
  border: 1px solid #fca5a5;
}

.dock-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 5.5px;
  height: 32px;
  padding: 0 11px;
  border-radius: 9px;
  border: 1px solid transparent;
  font-family: var(--font-sans);
  font-size: 12.5px;
  font-weight: 500;
  letter-spacing: 0.015em;
  cursor: pointer;
  white-space: nowrap;
  user-select: none;
  transition:
    background-color 0.16s ease,
    border-color 0.16s ease,
    color 0.16s ease,
    box-shadow 0.16s ease,
    transform 0.12s cubic-bezier(0.22, 1, 0.36, 1);
}

.dock-btn:active:not(:disabled) {
  transform: scale(0.96);
}

.dock-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
}

.btn-icon {
  width: 14px;
  height: 14px;
  flex-shrink: 0;
}

.teach-btn {
  background: #ffffff;
  color: #334155;
  border-color: rgba(15, 23, 42, 0.07);
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.06);
}

.teach-btn .btn-icon {
  opacity: 0.72;
}

.teach-btn:hover:not(:disabled) {
  background: #ffffff;
  color: #0f172a;
  border-color: rgba(15, 23, 42, 0.14);
  box-shadow: 0 2px 5px rgba(15, 23, 42, 0.09);
}

.teach-btn:hover:not(:disabled) .btn-icon {
  opacity: 1;
}

.teach-btn.active {
  background: #eff6ff;
  border-color: #93c5fd;
  color: #1d4ed8;
  font-weight: 600;
  box-shadow: 0 1px 3px rgba(37, 99, 235, 0.14);
}

.teach-btn.active .btn-icon {
  opacity: 1;
  color: #2563eb;
}

.estop-btn {
  padding: 0 12px;
  border-color: #dc2626;
  background: linear-gradient(180deg, #ef4444 0%, #dc2626 100%);
  color: #ffffff;
  font-weight: 600;
  box-shadow:
    inset 0 1px 0 rgba(255, 255, 255, 0.22),
    0 1px 2.5px rgba(220, 38, 38, 0.28);
}

.estop-btn:hover:not(:disabled) {
  background: linear-gradient(180deg, #f04438 0%, #b91c1c 100%);
  border-color: #b91c1c;
  box-shadow:
    inset 0 1px 0 rgba(255, 255, 255, 0.2),
    0 3px 10px rgba(220, 38, 38, 0.34);
}

.estop-icon {
  width: 14px;
  height: 14px;
}

.account-btn {
  display: inline-flex;
  align-items: center;
  gap: 6.5px;
  height: 40px;
  padding: 0 11px 0 12px;
  border-radius: 12px;
  border: 1px solid rgba(15, 23, 42, 0.08);
  background: #ffffff;
  color: #334155;
  font-family: var(--font-sans);
  font-size: 13px;
  font-weight: 500;
  letter-spacing: 0.01em;
  cursor: pointer;
  white-space: nowrap;
  user-select: none;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.04);
  transition:
    background-color 0.16s ease,
    border-color 0.16s ease,
    color 0.16s ease,
    box-shadow 0.16s ease,
    transform 0.12s cubic-bezier(0.22, 1, 0.36, 1);
}

.account-btn:hover {
  background: #f8fafc;
  border-color: rgba(15, 23, 42, 0.15);
  color: #0f172a;
  box-shadow: 0 2px 6px rgba(15, 23, 42, 0.06);
}

.account-btn:active {
  transform: scale(0.97);
}

.account-icon {
  width: 14.5px;
  height: 14.5px;
  color: #64748b;
  flex-shrink: 0;
  transition: color 0.16s ease;
}

.account-btn:hover .account-icon {
  color: #0f172a;
}

.account-name {
  max-width: 92px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-weight: 600;
  color: #1e293b;
}

.account-chevron {
  width: 11px;
  height: 11px;
  color: #94a3b8;
  flex-shrink: 0;
  transition: color 0.15s ease, transform 0.15s ease;
}

.account-btn:hover .account-chevron,
.account-btn.open .account-chevron {
  color: #475569;
}

.account-btn.open {
  background: #f8fafc;
  border-color: rgba(15, 23, 42, 0.16);
}

.account-btn.open .account-chevron {
  transform: rotate(180deg);
}

.pwd-form {
  display: flex;
  flex-direction: column;
  gap: 12px;
  padding-top: 4px;
}

.pwd-field {
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.pwd-field label {
  font-size: 12.5px;
  font-weight: 500;
  color: #475569;
}

@media (max-width: 1260px) {
  .app-header {
    grid-template-columns: auto 1fr auto;
    gap: 12px;
    padding: 0 16px;
  }
  .app-tab {
    padding: 0 11px;
    font-size: 13.5px;
  }
}

@media (max-width: 1024px) {
  .brand :deep(.robot-logo) { height: 28px !important; }
  .brand-subtitle { display: none; }
  .app-tabs, .ctrl-dock { height: 36px; padding: 2.5px; border-radius: 10px; }
  .app-tab, .status-pill, .dock-btn { height: 29px; border-radius: 7.5px; }
  .tab-indicator { top: 2.5px; height: 29px; border-radius: 7.5px; }
  .app-tab { padding: 0 9px; font-size: 13px; gap: 5px; }
  .tab-icon { width: 14px; height: 14px; }
  .account-btn { height: 36px; border-radius: 10px; padding: 0 9px 0 10px; }
}

@media (max-width: 900px) {
  .rail-toggle-btn {
    display: inline-flex;
  }
}

@media (max-width: 768px) {
  .app-header {
    width: 100%;
    max-width: 100%;
    height: auto;
    min-height: 92px;
    grid-template-columns: minmax(0, auto) minmax(0, 1fr);
    grid-template-rows: 44px 40px;
    row-gap: 4px;
    column-gap: 6px;
    padding: 4px 10px 6px;
  }
  .brand-wrap {
    grid-column: 1;
    grid-row: 1;
    gap: 6px;
  }
  .rail-toggle-btn {
    width: 30px;
    height: 30px;
    border-radius: 8px;
  }
  .brand :deep(.robot-logo) { height: 21px !important; }
  .header-right {
    grid-column: 2;
    grid-row: 1;
    justify-content: flex-end;
    gap: 5px;
    min-width: 0;
  }
  .app-tabs {
    grid-column: 1 / -1;
    grid-row: 2;
    width: 100%;
    height: 34px;
    padding: 2px;
    gap: 2px;
    justify-content: space-between;
    overflow-x: auto;
    overflow-y: hidden;
    -webkit-overflow-scrolling: touch;
    scrollbar-width: none;
  }
  .app-tabs::-webkit-scrollbar { display: none; }
  .tab-indicator {
    top: 2px;
    height: 28px;
    border-radius: 7.5px;
  }
  .app-tab {
    flex: 1 1 0;
    min-width: 0;
    height: 28px;
    justify-content: center;
    padding: 0 6px;
    font-size: 12.5px;
  }
  .tab-icon, .btn-icon, .account-chevron { display: none; }
  .status-pill-text { display: none; }
  .status-pill { padding: 0 6px; height: 26px; }
  .ctrl-dock { height: 32px; gap: 2px; padding: 2px; border-radius: 9px; }
  .dock-btn { height: 26px; padding: 0 7px; font-size: 11.5px; border-radius: 7px; }
  .account-name { display: none; }
  .account-btn { height: 32px; padding: 0 7px; border-radius: 9px; }
}

@media (max-width: 400px) {
  .brand :deep(.robot-logo) { height: 18px !important; }
  .app-tab { padding: 0 4px; font-size: 12px; }
  .dock-btn { padding: 0 6px; font-size: 11px; }
}
</style>

<style>
.so101-account-popover {
  width: 192px;
  padding: 6px;
  border-radius: 14px;
  background: rgba(255, 255, 255, 0.96);
  backdrop-filter: blur(14px);
  -webkit-backdrop-filter: blur(14px);
  border: 1px solid rgba(15, 23, 42, 0.08);
  box-shadow:
    0 12px 32px -4px rgba(15, 23, 42, 0.12),
    0 4px 10px -2px rgba(15, 23, 42, 0.05);
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-family: var(--font-sans, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif);
}

.so101-popover-head {
  padding: 9px 11px;
  margin-bottom: 4px;
  border-radius: 9px;
  background: #f8fafc;
  border: 1px solid #f1f5f9;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.so101-popover-title-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.so101-popover-title-row strong {
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.so101-popover-online {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #10b981;
  box-shadow: 0 0 0 3px rgba(16, 185, 129, 0.16);
  flex-shrink: 0;
}

.so101-popover-sub {
  font-size: 12px;
  color: #64748b;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.so101-popover-item {
  width: 100%;
  height: 34px;
  padding: 0 10px;
  border: none;
  border-radius: 8px;
  background: transparent;
  color: #334155;
  font-size: 13px;
  font-weight: 500;
  display: flex;
  align-items: center;
  gap: 9px;
  cursor: pointer;
  text-align: left;
  transition: background-color 0.14s ease, color 0.14s ease;
}

.so101-popover-item svg {
  width: 14.5px;
  height: 14.5px;
  color: #64748b;
  flex-shrink: 0;
  transition: color 0.14s ease;
}

.so101-popover-item:hover {
  background: #f1f5f9;
  color: #0f172a;
}

.so101-popover-item:hover svg {
  color: #0f172a;
}

.so101-popover-divider {
  height: 1px;
  margin: 4px 6px;
  background: #f1f5f9;
}

.so101-popover-item.is-danger {
  color: #dc2626;
}

.so101-popover-item.is-danger svg {
  color: #ef4444;
}

.so101-popover-item.is-danger:hover {
  background: #fef2f2;
  color: #b91c1c;
}

.so101-popover-item.is-danger:hover svg {
  color: #b91c1c;
}
</style>
