<template>
  <AppHeader status-text="腕部相机" />

  <main class="page camera-page">
    <div class="camera-single">
      <CameraPanel :index="1" title="腕部相机" />
    </div>
  </main>
</template>

<script setup lang="ts">
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
</script>

<style scoped>
.camera-page {
  max-width: 980px;
}

.camera-single {
  display: grid;
  grid-template-columns: 1fr;
}
</style>
