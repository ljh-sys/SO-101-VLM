<template>
  <div class="account-manage-panel">
    <header class="section-header">
      <div class="section-title-group">
        <h1 class="section-title">账号管理</h1>
        <span class="count-badge">共 {{ accounts.length }} 台设备</span>
      </div>
      <div class="header-actions">
        <a-input
          v-model:value="searchText"
          placeholder="搜索账号 / 设备备注"
          allow-clear
          class="search-input"
          @press-enter="loadAccounts"
        >
          <template #prefix><SearchOutlined class="search-prefix" /></template>
        </a-input>
        <a-button class="icon-btn" aria-label="刷新账号列表" :loading="loading" @click="loadAccounts">
          <template #icon><SyncOutlined /></template>
        </a-button>
        <button type="button" class="primary-pill-btn" @click="openCreateModal">
          <PlusOutlined />
          <span>新增账号</span>
        </button>
      </div>
    </header>

    <div v-if="loading && !accounts.length" class="empty-state">加载中...</div>

    <div v-else-if="!accounts.length" class="empty-state">
      <p>{{ searchText.trim() ? '未找到匹配的设备账号' : '暂无设备账号' }}</p>
      <button v-if="!searchText.trim()" type="button" class="primary-pill-btn" @click="openCreateModal">
        <PlusOutlined />
        <span>新增账号</span>
      </button>
    </div>

    <div v-else class="account-list">
      <div
        v-for="item in accounts"
        :key="item.id"
        class="account-card"
        :class="{ current: item.is_current }"
      >
        <div class="account-info">
          <div class="account-title-row">
            <span class="account-username">{{ item.username }}</span>
            <span v-if="item.device_label" class="device-chip">{{ item.device_label }}</span>
            <span v-if="item.is_current" class="current-tag">
              <span class="current-dot" />
              当前登录
            </span>
          </div>
          <div class="account-meta">
            <span class="meta-stat">动作 <b>{{ item.stats?.actions ?? 0 }}</b></span>
            <span class="meta-dot">·</span>
            <span class="meta-stat">会话 <b>{{ item.stats?.sessions ?? 0 }}</b></span>
            <span class="meta-dot">·</span>
            <span class="meta-stat">数据集 <b>{{ item.stats?.datasets ?? 0 }}</b></span>
            <span class="meta-dot">·</span>
            <span class="meta-stat">策略 <b>{{ item.stats?.models ?? 0 }}</b></span>
            <span class="meta-sep" />
            <span class="meta-time">创建于 {{ item.created_at || '--' }}</span>
          </div>
        </div>

        <div class="account-actions">
          <button type="button" class="row-btn" @click="openEditModal(item)">
            <EditOutlined />
            <span>编辑</span>
          </button>
          <button
            type="button"
            class="row-btn"
            :disabled="kickingId === item.id"
            title="强制下线该账号的全部已登录会话"
            @click="confirmForceLogout(item)"
          >
            <LogoutOutlined />
            <span>{{ kickingId === item.id ? '下线中' : '下线' }}</span>
          </button>
          <button
            type="button"
            class="row-btn danger"
            :disabled="deletingId === item.id"
            title="删除该设备账号及其全部数据"
            @click="confirmDelete(item)"
          >
            <DeleteOutlined />
            <span>{{ deletingId === item.id ? '删除中' : '删除' }}</span>
          </button>
        </div>
      </div>
    </div>

    <a-modal
      v-model:open="modalOpen"
      :title="editingItem ? `编辑账号 · ${editingItem.username}` : '新增设备账号'"
      :confirm-loading="saving"
      ok-text="保存"
      cancel-text="取消"
      width="500px"
      @ok="submitForm"
    >
      <a-form layout="vertical" class="account-form">
        <div class="form-grid">
          <a-form-item label="登录账号名" required>
            <a-input
              v-model:value="form.username"
              placeholder="3~32位字母/数字，如 arm_02"
              autocomplete="off"
            />
          </a-form-item>

          <a-form-item label="设备备注">
            <a-input
              v-model:value="form.device_label"
              placeholder="例如 设备1 / 2号工作台"
              autocomplete="off"
            />
          </a-form-item>
        </div>

        <a-form-item :label="editingItem ? '重置密码（留空则保持原密码不变）' : '初始密码'" :required="!editingItem">
          <a-input-password
            v-model:value="form.password"
            :placeholder="editingItem ? '至少 6 位字符，留空不修改' : '至少 6 位字符'"
            autocomplete="new-password"
          />
        </a-form-item>
      </a-form>
    </a-modal>

    <a-modal
      v-model:open="deleteModalOpen"
      title="二次确认：永久删除设备账号"
      :confirm-loading="Boolean(deletingId)"
      ok-text="确认永久删除"
      cancel-text="取消"
      :ok-button-props="{ danger: true, disabled: !canSubmitDelete }"
      :mask-closable="false"
      width="500px"
      @ok="executeDelete"
      @cancel="closeDeleteModal"
    >
      <div v-if="deleteTarget" class="delete-confirm-body">
        <div class="delete-warn-box">
          <div class="delete-warn-title">
            即将彻底删除账号「{{ deleteTarget.username }}」
            <span v-if="deleteTarget.device_label">（{{ deleteTarget.device_label }}）</span>
          </div>
          <p class="delete-warn-desc">以下关联数据将被同步永久清除，操作不可恢复：</p>
          <ul class="delete-warn-list">
            <li>
              数据库记录：示教动作 <b>{{ deleteTarget.stats?.actions ?? 0 }}</b> 条、会话
              <b>{{ deleteTarget.stats?.sessions ?? 0 }}</b> 条、数据集
              <b>{{ deleteTarget.stats?.datasets ?? 0 }}</b> 个、策略模型
              <b>{{ deleteTarget.stats?.models ?? 0 }}</b> 个，以及全部标定、串口、相机与模型配置
            </li>
            <li>云端存储（OSS）：该账号名下的全部数据集视频、Parquet 与策略模型文件</li>
            <li>本地缓存：该账号的本地模型临时缓存目录</li>
            <li v-if="deleteTarget.is_current" class="delete-warn-self">
              这是你当前登录的账号，删除完成后将立即退出并返回登录页
            </li>
          </ul>
        </div>
        <div class="delete-input-block">
          <label class="delete-input-label">
            请输入账号名 <code>{{ deleteTarget.username }}</code> 以完成二次确认：
          </label>
          <a-input
            v-model:value="deleteConfirmInput"
            :placeholder="`请输入 ${deleteTarget.username}`"
            autocomplete="off"
            @press-enter="canSubmitDelete && executeDelete()"
          />
        </div>
      </div>
    </a-modal>
  </div>
</template>

<script setup lang="ts">
import { computed, onMounted, reactive, ref, watch } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Form as AForm,
  FormItem as AFormItem,
  Input as AInput,
  InputPassword as AInputPassword,
  Modal as AModal,
} from 'ant-design-vue'
import {
  DeleteOutlined,
  EditOutlined,
  LogoutOutlined,
  PlusOutlined,
  SearchOutlined,
  SyncOutlined,
} from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import { clearAuthState, ensureAuthChecked } from '../composables/useAuth'

interface AccountStats {
  actions: number
  sessions: number
  datasets: number
  models: number
}

interface ManagedAccount {
  id: string
  username: string
  display_name: string
  device_label: string
  is_current?: boolean
  created_at: string
  updated_at: string
  stats?: AccountStats
}

interface AccountListResp {
  ok: boolean
  users: ManagedAccount[]
  total: number
}

const { message, modal } = AntApp.useApp()

const accounts = ref<ManagedAccount[]>([])
const loading = ref(false)
const searchText = ref('')
const modalOpen = ref(false)
const saving = ref(false)
const deletingId = ref<string | null>(null)
const kickingId = ref<string | null>(null)
const editingItem = ref<ManagedAccount | null>(null)
const deleteModalOpen = ref(false)
const deleteTarget = ref<ManagedAccount | null>(null)
const deleteConfirmInput = ref('')

const canSubmitDelete = computed(() => {
  if (!deleteTarget.value || deletingId.value) return false
  return deleteConfirmInput.value.trim() === deleteTarget.value.username
})

const form = reactive({
  username: '',
  device_label: '',
  password: '',
})

let searchTimer: number | null = null

watch(searchText, () => {
  if (searchTimer !== null) window.clearTimeout(searchTimer)
  searchTimer = window.setTimeout(() => {
    void loadAccounts()
  }, 240)
})

async function loadAccounts(): Promise<void> {
  loading.value = true
  try {
    const q = searchText.value.trim()
    const path = q ? `/api/auth/users?q=${encodeURIComponent(q)}` : '/api/auth/users'
    const res = await api<AccountListResp>(path)
    accounts.value = res.users || []
  } catch (err) {
    message.error(`获取账号列表失败：${errorMessage(err)}`)
  } finally {
    loading.value = false
  }
}

function openCreateModal(): void {
  editingItem.value = null
  form.username = ''
  form.device_label = ''
  form.password = ''
  modalOpen.value = true
}

function openEditModal(item: ManagedAccount): void {
  editingItem.value = item
  form.username = item.username
  form.device_label = item.device_label || ''
  form.password = ''
  modalOpen.value = true
}

async function submitForm(): Promise<void> {
  const username = form.username.trim().toLowerCase()
  if (!username || username.length < 3 || username.length > 32) {
    message.warning('账号名需为 3~32 位字母或数字')
    return
  }
  if (!editingItem.value && form.password.length < 6) {
    message.warning('初始密码至少 6 位字符')
    return
  }
  if (editingItem.value && form.password && form.password.length < 6) {
    message.warning('重置密码至少 6 位字符')
    return
  }

  saving.value = true
  try {
    if (editingItem.value) {
      const payload: Record<string, unknown> = {
        username,
        display_name: username,
        device_label: form.device_label.trim(),
      }
      if (form.password) {
        payload.password = form.password
      }
      await api(`/api/auth/users/${encodeURIComponent(editingItem.value.id)}`, 'PUT', payload)
      message.success(`账号 ${username} 已更新`)
      if (editingItem.value.is_current) {
        await ensureAuthChecked(true)
      }
    } else {
      await api('/api/auth/users', 'POST', {
        username,
        password: form.password,
        display_name: username,
        device_label: form.device_label.trim(),
      })
      message.success(`已创建设备账号 ${username}`)
    }
    modalOpen.value = false
    await loadAccounts()
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    saving.value = false
  }
}

function confirmForceLogout(item: ManagedAccount): void {
  modal.confirm({
    title: `下线账号「${item.username}」的全部设备？`,
    content: item.is_current
      ? '这是你当前正在使用的账号，确认后将立即退出并返回登录页。'
      : '该账号在所有浏览器上已保存的登录态将立即失效，需重新输入密码登录。',
    okText: '确认下线',
    cancelText: '取消',
    async onOk() {
      kickingId.value = item.id
      try {
        const res = await api<{ ok: boolean; logged_out_self?: boolean }>(
          `/api/auth/users/${encodeURIComponent(item.id)}/force-logout`,
          'POST',
        )
        message.success(`已强制下线 ${item.username}`)
        if (res.logged_out_self) {
          clearAuthState()
          window.location.href = '/login'
        }
      } catch (err) {
        message.error(errorMessage(err))
      } finally {
        kickingId.value = null
      }
    },
  })
}

function confirmDelete(item: ManagedAccount): void {
  deleteTarget.value = item
  deleteConfirmInput.value = ''
  deleteModalOpen.value = true
}

function closeDeleteModal(): void {
  if (deletingId.value) return
  deleteModalOpen.value = false
  deleteTarget.value = null
  deleteConfirmInput.value = ''
}

interface DeleteAccountResp {
  ok: boolean
  deleted_self?: boolean
  cleanup?: {
    oss_deleted_objects?: number
    warnings?: string[]
  }
}

async function executeDelete(): Promise<void> {
  const item = deleteTarget.value
  if (!item || !canSubmitDelete.value) return
  deletingId.value = item.id
  try {
    const res = await api<DeleteAccountResp>(
      `/api/auth/users/${encodeURIComponent(item.id)}`,
      'DELETE',
    )
    const ossCount = res.cleanup?.oss_deleted_objects ?? 0
    const warns = res.cleanup?.warnings ?? []
    const detail = ossCount > 0 ? `（已同步清理云端 OSS ${ossCount} 个文件）` : ''
    message.success(`已彻底删除账号 ${item.username} 及全部关联数据${detail}`)
    if (warns.length) {
      message.warning(`部分云端文件清理提示：${warns[0]}`)
    }
    deleteModalOpen.value = false
    deleteTarget.value = null
    deleteConfirmInput.value = ''
    if (res.deleted_self) {
      clearAuthState()
      window.location.href = '/login'
      return
    }
    await loadAccounts()
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    deletingId.value = null
  }
}

onMounted(() => {
  void loadAccounts()
})
</script>

<style scoped>
.account-manage-panel {
  width: 100%;
}

.section-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  flex-wrap: wrap;
  padding-bottom: 18px;
  border-bottom: 1px solid #f1f5f9;
}

.section-title-group {
  display: flex;
  align-items: center;
  gap: 10px;
}

.section-title {
  margin: 0;
  font-size: 19px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.015em;
}

.count-badge {
  display: inline-flex;
  align-items: center;
  height: 22px;
  padding: 0 9px;
  border-radius: 999px;
  background: #f1f5f9;
  color: #475569;
  font-size: 12px;
  font-weight: 500;
}

.header-actions {
  display: flex;
  align-items: center;
  gap: 8px;
}

.search-input {
  width: 220px;
}

.search-prefix {
  color: #94a3b8;
  font-size: 13px;
}

.icon-btn {
  width: 32px;
  padding: 0;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.primary-pill-btn {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 32px;
  padding: 0 14px;
  border: none;
  border-radius: 8px;
  background: #0f172a;
  color: #ffffff;
  font-size: 13px;
  font-weight: 500;
  cursor: pointer;
  transition: background-color 0.16s ease, transform 0.12s ease;
}

.primary-pill-btn:hover {
  background: #1e293b;
}

.primary-pill-btn:active {
  transform: scale(0.97);
}

.empty-state {
  padding: 56px 20px;
  text-align: center;
  color: #94a3b8;
  font-size: 13.5px;
  display: flex;
  flex-direction: column;
  align-items: center;
  gap: 12px;
}

.account-list {
  display: flex;
  flex-direction: column;
  gap: 10px;
  margin-top: 18px;
}

.account-card {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 20px;
  padding: 16px 20px;
  border-radius: 12px;
  border: 1px solid #e8edf4;
  background: #ffffff;
  transition: border-color 0.16s ease, box-shadow 0.16s ease, background-color 0.16s ease;
}

.account-card:hover {
  border-color: #cbd5e1;
  box-shadow: 0 2px 10px rgba(15, 23, 42, 0.04);
}

.account-card.current {
  border-color: #c7d9f8;
  background: linear-gradient(180deg, #fcfdff 0%, #f7faff 100%);
}

.account-info {
  display: flex;
  flex-direction: column;
  gap: 7px;
  min-width: 0;
}

.account-title-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.account-username {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
}

.account-display {
  font-size: 13px;
  font-weight: 500;
  color: #475569;
}

.device-chip {
  display: inline-flex;
  align-items: center;
  height: 21px;
  padding: 0 8px;
  border-radius: 6px;
  background: #f1f5f9;
  color: #475569;
  font-size: 12px;
  font-weight: 500;
}

.current-tag {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 21px;
  padding: 0 8px;
  border-radius: 999px;
  background: #ecfdf3;
  color: #067647;
  border: 1px solid #c6f1d8;
  font-size: 11.5px;
  font-weight: 500;
}

.current-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #10b981;
}

.account-meta {
  display: flex;
  align-items: center;
  gap: 7px;
  font-size: 12.5px;
  color: #64748b;
  flex-wrap: wrap;
  font-variant-numeric: tabular-nums;
}

.meta-stat b {
  font-weight: 600;
  color: #334155;
  margin-left: 2px;
}

.meta-dot {
  color: #cbd5e1;
}

.meta-sep {
  width: 1px;
  height: 11px;
  margin: 0 4px;
  background: #e2e8f0;
}

.meta-time {
  color: #94a3b8;
  font-size: 12px;
}

.account-actions {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
}

.row-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 30px;
  padding: 0 10px;
  border-radius: 8px;
  border: 1px solid #e2e8f0;
  background: #ffffff;
  color: #334155;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  transition: background-color 0.15s ease, border-color 0.15s ease, color 0.15s ease, transform 0.1s ease;
}

.row-btn:hover:not(:disabled) {
  background: #f8fafc;
  border-color: #cbd5e1;
  color: #0f172a;
}

.row-btn:active:not(:disabled) {
  transform: scale(0.97);
}

.row-btn:disabled {
  opacity: 0.5;
  cursor: not-allowed;
}

.row-btn.danger {
  color: #dc2626;
  border-color: #fecaca;
  background: #fffafa;
}

.row-btn.danger:hover:not(:disabled) {
  background: #fef2f2;
  border-color: #fca5a5;
  color: #b91c1c;
}

.account-form {
  padding-top: 6px;
}

.form-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 12px;
}

.delete-confirm-body {
  display: flex;
  flex-direction: column;
  gap: 14px;
  padding-top: 4px;
}

.delete-warn-box {
  background: #fef2f2;
  border: 1px solid #fecaca;
  border-radius: 10px;
  padding: 12px 14px;
  color: #7f1d1d;
  font-size: 13px;
  line-height: 1.6;
}

.delete-warn-title {
  font-weight: 600;
  font-size: 14px;
  color: #991b1b;
  margin-bottom: 4px;
}

.delete-warn-desc {
  margin: 0 0 6px;
}

.delete-warn-list {
  margin: 0;
  padding-left: 18px;
}

.delete-warn-list li {
  margin-bottom: 4px;
}

.delete-warn-self {
  font-weight: 600;
  color: #b91c1c;
}

.delete-input-block {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.delete-input-label {
  font-size: 13px;
  color: #334155;
}

.delete-input-label code {
  background: #f1f5f9;
  color: #dc2626;
  padding: 2px 6px;
  border-radius: 4px;
  font-weight: 600;
}

@media (max-width: 768px) {
  .account-card {
    flex-direction: column;
    align-items: flex-start;
  }
  .account-actions {
    width: 100%;
    justify-content: flex-end;
  }
  .search-input {
    width: 160px;
  }
  .form-grid {
    grid-template-columns: 1fr;
  }
}
</style>
