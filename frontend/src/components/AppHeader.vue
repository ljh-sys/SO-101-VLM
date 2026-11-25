<template>
  <header class="app-header">
    <RouterLink to="/" class="brand">
      <RobotLogo :size="34" />
      <span class="brand-text">
        <strong>SO-101</strong>
        <span class="brand-subtitle">LLM驱动机械臂数据采集系统</span>
      </span>
    </RouterLink>

    <nav class="app-tabs">
      <RouterLink to="/" class="app-tab" :class="{ active: route.path === '/' }">示教</RouterLink>
      <RouterLink
        to="/agent"
        class="app-tab"
        :class="{ active: route.path === '/agent' }"
      >智能体</RouterLink>

      <RouterLink
        to="/camera"
        class="app-tab"
        :class="{ active: route.path === '/camera' }"
      >相机</RouterLink>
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
      <slot />
    </div>
  </header>
</template>

<script setup lang="ts">
import { Badge as ABadge } from 'ant-design-vue'
import { useRoute } from 'vue-router'
import RobotLogo from './RobotLogo.vue'

const route = useRoute()

withDefaults(defineProps<{
  connected?: boolean
  statusText?: string
}>(), {
  connected: false,
  statusText: '',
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
  gap: 28px;
  height: 64px;
  padding: 0 28px;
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
}

.app-tab {
  padding: 6px 14px;
  border-radius: 8px;
  color: var(--text-secondary);
  font-size: 14px;
  font-weight: 500;
  text-decoration: none;
  transition: background-color 0.2s, color 0.2s;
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
}

@media (max-width: 720px) {
  .app-header { gap: 14px; padding: 0 16px; }
  .brand-subtitle { display: none; }
  .app-tab { padding: 6px 10px; font-size: 13px; }
}
</style>
