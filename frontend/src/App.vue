<template>
  <a-config-provider :locale="zhCN" :theme="theme">
    <a-app :message="messageConfig">
      <AppHeader v-if="showHeader" :has-sidebar="true" />
      <router-view v-slot="{ Component, route }">
        <keep-alive v-if="!route.meta.public">
          <component :is="Component" />
        </keep-alive>
        <component :is="Component" v-else />
      </router-view>
    </a-app>
  </a-config-provider>
</template>

<script setup lang="ts">
import { computed } from 'vue'
import { useRoute } from 'vue-router'
import { App as AApp, ConfigProvider as AConfigProvider } from 'ant-design-vue'
import zhCN from 'ant-design-vue/es/locale/zh_CN'
import AppHeader from './components/AppHeader.vue'

const currentRoute = useRoute()
const showHeader = computed(() => Boolean(currentRoute.matched.length) && !currentRoute.meta.public)

const messageConfig = { top: '68px', duration: 1, maxCount: 2 }

const theme = {
  token: {
    colorPrimary: '#0f172a',
    colorPrimaryHover: '#1e293b',
    colorPrimaryActive: '#020617',
    colorLink: '#0f172a',
    colorLinkHover: '#334155',
    colorBgLayout: '#f6f7f9',
    colorText: '#0f172a',
    colorTextSecondary: '#475569',
    colorBorder: 'rgba(15, 23, 42, 0.12)',
    borderRadius: 8,
    borderRadiusSM: 7,
    fontFamily: '"HarmonyOS Sans SC", "MiSans", "PingFang SC", "Segoe UI Variable Text", "Segoe UI", "Noto Sans CJK SC", "Microsoft YaHei UI", "Microsoft YaHei", sans-serif',
  },
  components: {
    Button: {
      fontWeight: 500,
      primaryShadow: '0 1px 2px rgba(15, 23, 42, 0.14)',
      defaultShadow: 'none',
      defaultBorderColor: 'rgba(15, 23, 42, 0.12)',
      defaultHoverBorderColor: 'rgba(15, 23, 42, 0.24)',
      defaultHoverColor: '#0f172a',
      defaultHoverBg: '#f8fafc',
    },
    Switch: {
      colorPrimary: '#0f172a',
      colorPrimaryHover: '#1e293b',
    },
  },
}
</script>
