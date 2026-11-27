<template>
  <header class="app-header">
    <RouterLink to="/" class="brand">
      <RobotLogo :size="34" />
      <span class="brand-text">
        <strong>SO-101</strong>
        <span class="brand-subtitle">具身视觉控制台</span>
      </span>
    </RouterLink>

    <nav class="app-tabs">
      <RouterLink to="/" class="app-tab" :class="{ active: route.path === '/' }">主页</RouterLink>
      <RouterLink
        to="/agent"
        class="app-tab"
        :class="{ active: route.path === '/agent' }"
      >智能体</RouterLink>
      <RouterLink
        to="/sim"
        class="app-tab"
        :class="{ active: route.path === '/sim' }"
      >物理仿真</RouterLink>
      <RouterLink
        to="/camera"
        class="app-tab"
        :class="{ active: route.path === '/camera' }"
      >相机</RouterLink>
      <RouterLink
        to="/calibration"
        class="app-tab"
        :class="{ active: route.path === '/calibration' }"
      >标定</RouterLink>
      <RouterLink
        to="/grasp-calib"
        class="app-tab"
        :class="{ active: route.path === '/grasp-calib' }"
      >抓球精校</RouterLink>
      <RouterLink
        to="/settings"
        class="app-tab"
        :class="{ active: route.path === '/settings' }"
      >设置</RouterLink>
    </nav>

    <div class="header-right">
      <a-badge
        :status="connected ? 'success' : 'default'"
        :text="statusText || (connected ? '已连接' : '未连接')"
      />
      <a-button
        :type="teachMode ? 'primary' : 'default'"
        :disabled="!armConnected"
        :loading="togglingTeachMode"
        @click="onToggleTeachMode"
      >
        {{ teachMode ? '退出示教模式' : '进入示教模式' }}
      </a-button>
      <slot />
    </div>
  </header>
</template>

<script setup lang="ts">
import { onMounted } from 'vue'
import { App as AntApp, Badge as ABadge, Button as AButton } from 'ant-design-vue'
import { useRoute } from 'vue-router'
import { errorMessage } from '../api'
import { useTeachMode } from '../composables/useTeachMode'
import RobotLogo from './RobotLogo.vue'

const route = useRoute()
const { message } = AntApp.useApp()
const { teachMode, armConnected, togglingTeachMode, syncTeachModeState, toggleTeachMode } = useTeachMode()

withDefaults(defineProps<{
  connected?: boolean
  statusText?: string
}>(), {
  connected: false,
  statusText: '',
})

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
})
</script>

<style scoped>
.app-header {
  position: sticky;
  top: 0;
  z-index: 20;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 24px;
  height: 56px;
  padding: 0 24px;
  background: rgba(255, 255, 255, 0.94);
  backdrop-filter: blur(8px);
  border-bottom: 1px solid var(--border);
}

.brand {
  display: flex;
  align-items: center;
  gap: 12px;
  color: inherit;
  text-decoration: none;
  flex-shrink: 0;
}

.brand-text {
  display: flex;
  flex-direction: column;
  line-height: 1.25;
}

.brand-text strong {
  font-size: 16px;
  font-weight: 700;
  color: #1f2329;
  letter-spacing: 0.2px;
  white-space: nowrap;
}

.brand-subtitle {
  color: var(--text-tertiary);
  font-size: 11px;
  font-weight: 500;
}

.app-tabs {
  display: flex;
  align-items: center;
  gap: 6px;
  flex: 1;
  min-width: 0;
  overflow-x: auto;
  scrollbar-width: none;
}

.app-tabs::-webkit-scrollbar {
  display: none;
}

.app-tab {
  padding: 6px 14px;
  border-radius: 8px;
  color: var(--text-secondary);
  font-size: 14px;
  font-weight: 500;
  text-decoration: none;
  transition: background-color 0.2s, color 0.2s;
  white-space: nowrap;
  flex-shrink: 0;
}

.app-tab:hover {
  background: #f2f4f7;
  color: var(--text);
}

.app-tab.active {
  background: #eef4ff;
  color: var(--primary);
}

.header-right {
  display: flex;
  align-items: center;
  gap: 12px;
  flex-shrink: 0;
}

@media (max-width: 720px) {
  .app-header { gap: 10px; padding: 0 12px; }
  .brand { gap: 8px; }
  .brand-subtitle { display: none; }
  .app-tab { padding: 6px 9px; font-size: 13px; }
  .header-right { gap: 8px; }
}

@media (max-width: 480px) {
  .header-right :deep(.ant-badge-status-text) { display: none; }
  .app-tab { padding: 6px 7px; }
}
</style>
