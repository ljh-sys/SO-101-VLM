<template>
  <main class="login-page">
    <div class="login-card">
      <div class="brand-block">
        <RobotLogo :size="44" />
        <p class="brand-sub">请使用已有设备账号登录</p>
      </div>

      <form class="auth-form" @submit.prevent="onSubmit">
        <div class="field">
          <label class="field-label" for="auth-username">账号</label>
          <a-input
            id="auth-username"
            v-model:value="username"
            size="large"
            placeholder="请输入账号"
            autocomplete="username"
          />
        </div>

        <div class="field">
          <label class="field-label" for="auth-password">密码</label>
          <a-input-password
            id="auth-password"
            v-model:value="password"
            size="large"
            placeholder="请输入密码"
            autocomplete="current-password"
          />
        </div>

        <button type="submit" class="submit-btn" :disabled="submitting">
          {{ submitting ? '登录中...' : '登录' }}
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
const { loginAccount } = useAuth()

const username = ref('')
const password = ref('')
const submitting = ref(false)

async function onSubmit(): Promise<void> {
  const u = username.value.trim()
  if (!u || !password.value) {
    message.warning('请输入账号和密码')
    return
  }

  submitting.value = true
  try {
    await loginAccount(u, password.value)
    message.success(`欢迎回来，${u}`)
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
  gap: 24px;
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
