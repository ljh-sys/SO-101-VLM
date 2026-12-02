<template>
  <header class="app-header">
    <RouterLink to="/" class="brand" title="SO-101-VLM 具身视觉控制台" aria-label="SO-101-VLM 具身视觉控制台">
      <RobotLogo :size="34" />
    </RouterLink>

    <nav class="app-tabs" aria-label="主导航">
      <RouterLink
        v-for="tab in NAV_TABS"
        :key="tab.to"
        :to="tab.to"
        class="app-tab"
        :class="{ active: isTabActive(tab.to) }"
        :aria-current="isTabActive(tab.to) ? 'page' : undefined"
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

      <button
        type="button"
        class="hdr-btn teach-btn"
        :class="{ active: teachMode }"
        :disabled="!effectiveConnected || togglingTeachMode"
        @click="onToggleTeachMode"
      >
        {{ teachMode ? '退出示教' : '示教模式' }}
      </button>

      <button
        type="button"
        class="hdr-btn estop-btn"
        :disabled="stopping"
        @click="onEmergencyStop"
      >
        <span class="estop-dot" />
        <span>{{ stopping ? '急停中' : '急停' }}</span>
      </button>

      <a-dropdown v-if="authUser" placement="bottomRight" :trigger="['click']">
        <button type="button" class="hdr-btn account-btn" :title="authUser.device_label || authUser.username">
          <UserOutlined />
          <span class="account-name">{{ authUser.username }}</span>
        </button>
        <template #overlay>
          <a-menu class="account-menu">
            <div class="account-menu-head">
              <strong>{{ authUser.display_name || authUser.username }}</strong>
              <span>{{ authUser.device_label || '独立设备账号' }}</span>
            </div>
            <a-menu-divider />
            <a-menu-item key="password" @click="openPasswordModal">
              修改密码
            </a-menu-item>
            <a-menu-item key="logout-all" @click="onLogoutAll">
              下线全部设备
            </a-menu-item>
            <a-menu-item key="logout" danger @click="onLogout">
              退出 / 切换账号
            </a-menu-item>
          </a-menu>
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
import { computed, onMounted, onUnmounted, ref } from 'vue'
import {
  App as AntApp,
  Dropdown as ADropdown,
  InputPassword as AInputPassword,
  Menu as AMenu,
  MenuDivider as AMenuDivider,
  MenuItem as AMenuItem,
  Modal as AModal,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import { UserOutlined } from '@ant-design/icons-vue'
import { useRoute } from 'vue-router'
import { api, errorMessage } from '../api'
import { useAuth } from '../composables/useAuth'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useTeachMode } from '../composables/useTeachMode'
import RobotLogo from './RobotLogo.vue'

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
const { message, modal } = AntApp.useApp()
const { user: authUser, logoutAccount, logoutAllDevices } = useAuth()
const { teachMode, armConnected, togglingTeachMode, syncTeachModeState, toggleTeachMode } = useTeachMode()
const {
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

const pwdModalOpen = ref(false)
const savingPwd = ref(false)
const oldPassword = ref('')
const newPassword = ref('')
const confirmNewPassword = ref('')

function openPasswordModal(): void {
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
  await logoutAccount()
  window.location.href = '/login'
}

function onLogoutAll(): void {
  modal.confirm({
    title: '强制下线全部设备',
    content: '将立即吊销该账号在所有浏览器和设备上的登录凭证，需要重新登录。确定继续吗？',
    okText: '确认下线',
    okType: 'danger',
    cancelText: '取消',
    async onOk() {
      try {
        await logoutAllDevices()
        window.location.href = '/login'
      } catch (err) {
        message.error(errorMessage(err))
      }
    },
  })
}

const props = withDefaults(defineProps<{
  connected?: boolean
  statusText?: string
}>(), {
  connected: false,
  statusText: '',
})

const stopping = ref(false)

const effectiveConnected = computed(() => !busOffline.value && (props.connected || armConnected.value || liveConnected.value))

const statusPillText = computed(() => {
  if (busOffline.value) return '连接中断'
  if (agentRunning.value) {
    return agentDryRun.value ? '干跑运行中' : '真机运行中'
  }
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

onMounted(() => {
  void syncTeachModeState()
  retainRobotStatusPolling()
})

onUnmounted(() => {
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

.app-tab {
  position: relative;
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

.app-tab.active {
  color: #0f172a;
  font-weight: 600;
  background: #ffffff;
  box-shadow:
    0 1px 3px rgba(15, 23, 42, 0.09),
    0 0.5px 1px rgba(15, 23, 42, 0.05),
    0 0 0 0.5px rgba(15, 23, 42, 0.05);
}

.app-tab.active:hover {
  background: #ffffff;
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

/* 右侧精简操作区 */
.header-right {
  justify-self: end;
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 30px;
  padding: 0 11px;
  border-radius: 999px;
  font-size: 12.5px;
  font-weight: 500;
  letter-spacing: 0.015em;
  white-space: nowrap;
  border: 1px solid transparent;
  transition: background-color 0.2s ease, border-color 0.2s ease;
}

.status-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
}

.status-pill.is-online {
  background: #ecfdf3;
  border-color: #c8f0d8;
  color: #067647;
}
.status-pill.is-online .status-dot { background: #17b26a; }

.status-pill.is-running {
  background: #eff6ff;
  border-color: #bfdbfe;
  color: #1d4ed8;
}
.status-pill.is-running .status-dot {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.2);
}

.status-pill.is-dry {
  background: #fffbeb;
  border-color: #fde68a;
  color: #b45309;
}
.status-pill.is-dry .status-dot { background: #f59e0b; }

.status-pill.is-sim {
  background: #f5f3ff;
  border-color: #ddd6fe;
  color: #6d28d9;
}
.status-pill.is-sim .status-dot { background: #7c3aed; }

.status-pill.is-offline {
  background: #f3f5f8;
  border-color: #e4e7ec;
  color: #667085;
}
.status-pill.is-offline .status-dot { background: #98a2b3; }

.health-pill {
  display: inline-flex;
  align-items: center;
  height: 28px;
  padding: 0 9px;
  border-radius: 999px;
  font-size: 12px;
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

.slot-actions {
  display: inline-flex;
  align-items: center;
  gap: 6px;
}

.slot-actions :deep(.ant-btn) {
  height: 30px;
  border-radius: 8px;
  font-size: 12.5px;
  font-weight: 500;
  padding: 0 11px;
  transition: all 0.16s cubic-bezier(0.22, 1, 0.36, 1);
}

.slot-actions :deep(.ant-btn.ant-btn-icon-only),
.slot-actions :deep(.ant-btn.ant-btn-circle) {
  width: 30px;
  min-width: 30px;
  height: 30px;
  padding: 0;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.slot-actions :deep(.ant-btn.ant-btn-circle) {
  border-radius: 50%;
}

.slot-actions :deep(.ant-btn:active) {
  transform: scale(0.95);
}

.hdr-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 5px;
  height: 30px;
  padding: 0 12px;
  border-radius: 8px;
  font-family: var(--font-sans);
  font-size: 12.5px;
  font-weight: 500;
  letter-spacing: 0.02em;
  cursor: pointer;
  white-space: nowrap;
  border: 1px solid #dce2ec;
  background: #ffffff;
  color: #344054;
  transition: background-color 0.16s ease,
    border-color 0.16s ease,
    color 0.16s ease,
    box-shadow 0.16s ease,
    transform 0.12s cubic-bezier(0.22, 1, 0.36, 1);
}

.hdr-btn:hover:not(:disabled) {
  background: #f8fafc;
  border-color: #c4cfde;
  color: #0f172a;
}

.hdr-btn:active:not(:disabled) {
  transform: scale(0.95);
}

.hdr-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.teach-btn.active {
  background: #eef5ff;
  border-color: #93c5fd;
  color: #1668dc;
  font-weight: 600;
}

.estop-btn {
  border-color: #e53935;
  background: linear-gradient(180deg, #f04438 0%, #dc2626 100%);
  color: #ffffff;
  font-weight: 600;
  box-shadow: 0 1px 2px rgba(220, 38, 38, 0.25);
}

.estop-btn:hover:not(:disabled) {
  background: linear-gradient(180deg, #ef4444 0%, #b91c1c 100%);
  border-color: #b91c1c;
  color: #ffffff;
  box-shadow: 0 2px 8px rgba(220, 38, 38, 0.32);
}

.estop-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: rgba(255, 255, 255, 0.92);
}

.account-btn {
  padding: 0 10px;
  color: #334155;
  background: #f8fafc;
}

.account-name {
  max-width: 84px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.account-menu-head {
  padding: 8px 12px;
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 168px;
}

.account-menu-head strong {
  font-size: 13px;
  color: #0f172a;
}

.account-menu-head span {
  font-size: 11.5px;
  color: #64748b;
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
  .app-tabs { height: 36px; padding: 2.5px; border-radius: 10px; }
  .app-tab { height: 29px; padding: 0 9px; font-size: 13px; border-radius: 7.5px; gap: 5px; }
  .tab-icon { width: 14px; height: 14px; }
}

@media (max-width: 768px) {
  .app-header { gap: 8px; padding: 0 12px; }
  .brand :deep(.robot-logo) { height: 24px !important; }
  .tab-icon { display: none; }
  .status-pill-text { display: none; }
  .status-pill { padding: 0 8px; }
  .account-name { display: none; }
}
</style>
