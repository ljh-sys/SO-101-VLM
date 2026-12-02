<template>
  <main class="login-page">
    <div class="login-card">
      <div class="brand-block">
        <RobotLogo :size="44" />
        <p class="brand-sub">一个账号对应一套独立设备配置与云端空间</p>
      </div>

      <div class="mode-switch" role="tablist">
        <button
          type="button"
          class="mode-btn"
          :class="{ active: mode === 'login' }"
          @click="mode = 'login'"
        >
          登录设备账号
        </button>
        <button
          type="button"
          class="mode-btn"
          :class="{ active: mode === 'register' }"
          @click="mode = 'register'"
        >
          注册新设备
        </button>
      </div>

      <form class="auth-form" @submit.prevent="onSubmit">
        <div class="field">
          <label class="field-label">设备账号</label>
          <a-input
            v-model:value="username"
            size="large"
            placeholder="例如 vlm123（3~32 位字母/数字）"
            autocomplete="username"
            :disabled="submitting"
          />
        </div>

        <div v-if="mode === 'register'" class="field">
          <label class="field-label">设备备注（可选）</label>
          <a-input
            v-model:value="deviceLabel"
            size="large"
            placeholder="例如 实验室 2 号 SO-101 工作台"
            :disabled="submitting"
          />
        </div>

        <div class="field">
          <label class="field-label">密码</label>
          <a-input-password
            v-model:value="password"
            size="large"
            :placeholder="mode === 'register' ? '至少 6 位字符' : '请输入密码'"
            :autocomplete="mode === 'register' ? 'new-password' : 'current-password'"
            :disabled="submitting"
          />
        </div>

        <div v-if="mode === 'register'" class="field">
          <label class="field-label">确认密码</label>
          <a-input-password
            v-model:value="confirmPassword"
            size="large"
            placeholder="再次输入密码"
            autocomplete="new-password"
            :disabled="submitting"
          />
        </div>

        <div v-if="mode === 'register' && inviteRequired" class="field">
          <label class="field-label">注册邀请码</label>
          <a-input
            v-model:value="inviteCode"
            size="large"
            placeholder="请输入管理员提供的注册邀请码"
            :disabled="submitting"
          />
        </div>

        <button type="submit" class="submit-btn" :disabled="submitting">
          {{ submitting ? (mode === 'login' ? '登录中...' : '创建中...') : (mode === 'login' ? '进入控制台' : '创建并进入控制台') }}
        </button>
      </form>
    </div>
  </main>
</template>

<script setup lang="ts">
import { ref } from 'vue'
import { useRoute } from 'vue-router'
import { App as AntApp, Input as AInput, InputPassword as AInputPassword } from 'ant-design-vue'
import { errorMessage } from '../api'
import RobotLogo from '../components/RobotLogo.vue'
import { useAuth } from '../composables/useAuth'

const route = useRoute()
const { message } = AntApp.useApp()
const { loginAccount, registerAccount, inviteRequired } = useAuth()

const mode = ref<'login' | 'register'>('login')
const username = ref('')
const deviceLabel = ref('')
const inviteCode = ref('')
const password = ref('')
const confirmPassword = ref('')
const submitting = ref(false)

async function onSubmit(): Promise<void> {
  const u = username.value.trim()
  if (!u || !password.value) {
    message.warning('请输入账号和密码')
    return
  }
  if (mode.value === 'register') {
    if (password.value.length < 6) {
      message.warning('密码长度不能少于 6 位')
      return
    }
    if (password.value !== confirmPassword.value) {
      message.warning('两次输入的密码不一致')
      return
    }
  }

  submitting.value = true
  try {
    if (mode.value === 'login') {
      await loginAccount(u, password.value)
      message.success(`欢迎回来，${u}`)
    } else {
      await registerAccount(u, password.value, u, deviceLabel.value.trim(), inviteCode.value.trim())
      message.success(`设备账号 ${u} 创建成功`)
    }
    const redirect = typeof route.query.redirect === 'string' && route.query.redirect.startsWith('/')
      ? route.query.redirect
      : '/'
    // 整页跳转清空上一个账号在 keep-alive 中的缓存视图
    window.location.href = redirect
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    submitting.value = false
  }
}
</script>

<style scoped>
.login-page {
  min-height: 100vh;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 24px;
  background: radial-gradient(circle at 50% 0%, #f8fafc 0%, #eef2f6 100%);
}

.login-card {
  width: 100%;
  max-width: 400px;
  padding: 36px 32px 32px;
  border-radius: 18px;
  background: #ffffff;
  border: 1px solid rgba(15, 23, 42, 0.08);
  box-shadow: 0 18px 48px rgba(15, 23, 42, 0.08), 0 2px 8px rgba(15, 23, 42, 0.03);
  display: flex;
  flex-direction: column;
  gap: 22px;
}

.brand-block {
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 10px;
  text-align: center;
}

.brand-sub {
  margin: 0;
  font-size: 12.5px;
  color: #64748b;
}

.mode-switch {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 4px;
  padding: 4px;
  border-radius: 10px;
  background: #f1f5f9;
}

.mode-btn {
  height: 34px;
  border: none;
  border-radius: 7px;
  background: transparent;
  color: #64748b;
  font-size: 13px;
  font-weight: 500;
  cursor: pointer;
  transition: background-color 0.15s ease, color 0.15s ease, box-shadow 0.15s ease;
}

.mode-btn.active {
  background: #ffffff;
  color: #0f172a;
  font-weight: 600;
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.09);
}

.auth-form {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.field {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.field-label {
  font-size: 12.5px;
  font-weight: 500;
  color: #334155;
}

.submit-btn {
  margin-top: 6px;
  height: 42px;
  border: none;
  border-radius: 10px;
  background: #0f172a;
  color: #ffffff;
  font-size: 14px;
  font-weight: 600;
  cursor: pointer;
  transition: background-color 0.16s ease, transform 0.12s ease;
}

.submit-btn:hover:not(:disabled) {
  background: #1e293b;
}

.submit-btn:active:not(:disabled) {
  transform: scale(0.985);
}

.submit-btn:disabled {
  opacity: 0.55;
  cursor: not-allowed;
}
</style>
