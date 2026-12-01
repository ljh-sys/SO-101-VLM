<template>
  <img
    class="robot-logo"
    src="/so101-vlm-logo.svg"
    alt="SO-101 VLM"
    :style="{ height: typeof size === 'number' ? `${size}px` : size }"
    draggable="false"
  />
</template>

<script setup lang="ts">
withDefaults(defineProps<{
  size?: number | string
}>(), {
  size: 34,
})
</script>

<style scoped>
.robot-logo {
  display: block;
  width: auto;
  flex-shrink: 0;
  object-fit: contain;
  user-select: none;
  transition: transform 0.2s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.2s ease;
}

.robot-logo:hover {
  transform: scale(1.03);
}
</style>
