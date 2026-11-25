<template>
  <svg
    class="robot-logo"
    :width="size"
    :height="size"
    viewBox="0 0 48 48"
    fill="none"
    xmlns="http://www.w3.org/2000/svg"
  >
    <!-- Base Ground Line -->
    <path
      d="M8 41H28"
      stroke="#1677ff"
      stroke-width="2.6"
      stroke-linecap="round"
    />
    <!-- Turntable Base Dome -->
    <path
      d="M12 41C12 36.2 24 36.2 24 41"
      stroke="#1677ff"
      stroke-width="2.2"
      stroke-linecap="round"
    />
    <!-- Shoulder Joint Bearing -->
    <circle
      cx="18"
      cy="35"
      r="3"
      stroke="#1677ff"
      stroke-width="2.2"
      fill="#ffffff"
    />

    <!-- Upper Arm Link -->
    <line
      x1="19.5"
      y1="32.5"
      x2="28"
      y2="18"
      stroke="#1677ff"
      stroke-width="2.8"
      stroke-linecap="round"
    />

    <!-- Elbow Joint Bearing & Axis -->
    <circle
      cx="29.5"
      cy="16.5"
      r="3.5"
      stroke="#1677ff"
      stroke-width="2.2"
      fill="#ffffff"
    />
    <circle
      cx="29.5"
      cy="16.5"
      r="1.2"
      fill="#1677ff"
    />

    <!-- Forearm Link -->
    <line
      x1="32"
      y1="18.5"
      x2="38.5"
      y2="26.5"
      stroke="#1677ff"
      stroke-width="2.6"
      stroke-linecap="round"
    />

    <!-- Wrist Joint Bearing -->
    <circle
      cx="39.5"
      cy="28"
      r="2.2"
      stroke="#1677ff"
      stroke-width="1.8"
      fill="#ffffff"
    />

    <!-- Gripper End-Effector Claws -->
    <path
      d="M41 26.5C43.5 25 46 26.5 45.5 29"
      stroke="#1677ff"
      stroke-width="2.2"
      stroke-linecap="round"
    />
    <path
      d="M38 30C40 32.5 43.5 32.5 44 30.5"
      stroke="#1677ff"
      stroke-width="2.2"
      stroke-linecap="round"
    />
  </svg>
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
  flex-shrink: 0;
  transition: transform 0.25s ease;
}

.robot-logo:hover {
  transform: scale(1.08) rotate(-3deg);
}
</style>
