<template>
  <AppHeader status-text="腕部相机" />

  <main class="camera-workspace">
    <div class="camera-canvas">
      <CameraPanel :index="1" title="腕部相机" />
    </div>
  </main>
</template>

<script setup lang="ts">
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
</script>

<style scoped>
.camera-workspace {
  min-height: calc(100vh - 58px);
  background: #ffffff;
  padding: 24px 36px 32px;
}

.camera-canvas {
  max-width: 980px;
  width: 100%;
  margin: 0 auto;
  min-width: 0;
}

@media (max-width: 768px) {
  .camera-workspace {
    padding: 16px;
  }
}
</style>
