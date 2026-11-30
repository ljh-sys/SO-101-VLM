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
  max-width: 920px;
  width: 100%;
  margin: 0 auto;
}

.camera-single {
  width: 100%;
  min-width: 0;
}
</style>
