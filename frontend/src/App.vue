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
    colorBgLayout: '#f5f7fa',
    colorText: '#1f2329',
    colorTextSecondary: '#646a73',
    borderRadius: 10,
    fontFamily: '-apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", "Hiragino Sans GB", "Microsoft YaHei", sans-serif',
  },
}
</script>
