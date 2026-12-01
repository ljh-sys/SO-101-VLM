<template>
  <svg
    class="robot-logo"
    :width="size"
    :height="size"
    viewBox="0 0 36 36"
    fill="none"
    xmlns="http://www.w3.org/2000/svg"
    aria-hidden="true"
  >
    <!-- 底座基准线 -->
    <path
      d="M7 28.5H18.5"
      stroke="currentColor"
      stroke-width="1.9"
      stroke-linecap="round"
    />
    <!-- 流畅连贯机械臂轮廓线 -->
    <path
      d="M10.5 28.5L15.6 12.2C16.4 9.6 19.2 9.1 21.1 10.9L25.6 15.2"
      stroke="currentColor"
      stroke-width="1.9"
      stroke-linecap="round"
      stroke-linejoin="round"
    />
    <!-- 肘部极简空心关节 -->
    <circle
      cx="17.1"
      cy="10.4"
      r="2.2"
      fill="#ffffff"
      stroke="currentColor"
      stroke-width="1.8"
    />
    <!-- 轻盈对称爪尖曲线 -->
    <path
      d="M25.6 15.2C28.4 15.1 30.3 17.2 29.8 19.9"
      stroke="currentColor"
      stroke-width="1.8"
      stroke-linecap="round"
    />
    <path
      d="M25.6 15.2C24.2 17.7 24.9 20.6 27.4 21.7"
      stroke="currentColor"
      stroke-width="1.8"
      stroke-linecap="round"
    />
  </svg>
</template>

<script setup lang="ts">
withDefaults(defineProps<{
  size?: number | string
}>(), {
  size: 30,
})
</script>

<style scoped>
.robot-logo {
  display: block;
  flex-shrink: 0;
  color: #0f172a;
  transition: transform 0.2s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.2s ease;
}

.robot-logo:hover {
  transform: scale(1.05);
}
</style>
