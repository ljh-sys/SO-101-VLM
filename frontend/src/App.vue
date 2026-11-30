<template>
  <a-config-provider :locale="zhCN" :theme="theme">
    <a-app :message="messageConfig">
      <router-view v-slot="{ Component }">
        <keep-alive>
          <component :is="Component" />
        </keep-alive>
      </router-view>
    </a-app>
  </a-config-provider>
</template>

<script setup lang="ts">
import { App as AApp, ConfigProvider as AConfigProvider } from 'ant-design-vue'
import zhCN from 'ant-design-vue/es/locale/zh_CN'

const messageConfig = { duration: 1 }

const theme = {
  token: {
    colorPrimary: '#1677ff',
    colorBgLayout: '#f4f6fa',
    colorText: '#141923',
    colorTextSecondary: '#5b6472',
    borderRadius: 10,
    fontFamily: '"HarmonyOS Sans SC", "MiSans", "PingFang SC", "Segoe UI Variable Text", "Segoe UI", "Noto Sans CJK SC", "Microsoft YaHei UI", "Microsoft YaHei", sans-serif',
  },
}
</script>
