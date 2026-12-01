<template>
  <div v-if="steps.length" class="plan-bar" aria-label="子任务拆解进度">
    <span class="plan-label">任务拆解</span>
    <div class="plan-steps">
      <template v-for="(item, idx) in steps" :key="item.index">
        <span
          class="plan-chip"
          :class="item.status"
          :title="item.instruction"
        >
          <span class="plan-num">
            <template v-if="item.status === 'done'">✓</template>
            <template v-else-if="item.status === 'failed'">✕</template>
            <template v-else>{{ item.index }}</template>
          </span>
          <span class="plan-title">{{ item.title }}</span>
        </span>
        <span v-if="idx < steps.length - 1" class="plan-arrow" aria-hidden="true">→</span>
      </template>
    </div>
  </div>
</template>

<script setup lang="ts">
import type { AgentPlanStep } from '../types'

defineProps<{
  steps: AgentPlanStep[]
}>()
</script>

<style scoped>
.plan-bar {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 8px;
  margin: 6px 0 12px;
  padding: 8px 11px;
  border-radius: 9px;
  background: #f8fafc;
  border: 1px solid #e2e8f0;
}

.plan-label {
  font-size: 11px;
  font-weight: 600;
  color: #64748b;
  flex-shrink: 0;
}

.plan-steps {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
}

.plan-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 8px;
  border-radius: 99px;
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
  background: #ffffff;
  border: 1px solid #e2e8f0;
  transition: background 0.15s, border-color 0.15s, color 0.15s;
}

.plan-chip.running {
  color: #0f172a;
  background: #eff6ff;
  border-color: #93c5fd;
  font-weight: 600;
}

.plan-chip.done {
  color: #047857;
  background: #ecfdf5;
  border-color: #a7f3d0;
}

.plan-chip.failed {
  color: #b91c1c;
  background: #fef2f2;
  border-color: #fecaca;
}

.plan-num {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 15px;
  height: 15px;
  border-radius: 50%;
  font-size: 10.5px;
  font-weight: 700;
  background: rgba(15, 23, 42, 0.06);
}

.plan-chip.running .plan-num {
  background: #2563eb;
  color: #ffffff;
}

.plan-chip.done .plan-num {
  background: #10b981;
  color: #ffffff;
}

.plan-chip.failed .plan-num {
  background: #ef4444;
  color: #ffffff;
}

.plan-arrow {
  font-size: 11.5px;
  color: #cbd5e1;
}
</style>
