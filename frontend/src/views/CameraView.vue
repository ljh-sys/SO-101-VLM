<template>
  <AppHeader status-text="相机" />

  <main class="page camera-page">
    <div class="camera-grid">
      <CameraPanel :index="1" title="相机 1" />
      <CameraPanel :index="2" title="相机 2" />
    </div>
  </main>
</template>

<script setup lang="ts">
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
</script>

<style scoped>
.camera-page { max-width: 1400px; }

.camera-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 16px;
}

@media (max-width: 960px) {
  .camera-grid { grid-template-columns: 1fr; }
}
</style>
