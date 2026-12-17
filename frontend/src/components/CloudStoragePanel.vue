<template>
  <div class="cloud-storage-panel">
    <header class="section-header">
      <div class="section-title-group">
        <h1 class="section-title">云端存储</h1>
        <span v-if="loaded" class="conn-indicator" :class="{ on: active }">
          <span class="conn-dot" />
          {{ active ? `已连接 · ${cfg.bucket}` : '待配置' }}
        </span>
      </div>
    </header>

    <div class="setting-rows">
      <div class="setting-row">
        <div class="setting-row-info">
          <div class="setting-row-label">服务商预设</div>
          <div class="setting-row-desc">数采轨迹、视频与 ACT 模型默认全量直存云端，基于标准 S3 协议可随时切换云商</div>
        </div>
        <div class="setting-row-control">
          <a-select
            v-model:value="cfg.provider"
            :options="PROVIDER_OPTIONS"
            class="storage-input"
            @change="onProviderChange"
          />
        </div>
      </div>

    <div class="setting-row">
      <div class="setting-row-info">
        <div class="setting-row-label">Endpoint 端点</div>
        <div class="setting-row-desc">对象存储 S3 兼容访问地址，例如 https://oss-cn-beijing.aliyuncs.com</div>
      </div>
      <div class="setting-row-control">
        <a-input
          v-model:value="cfg.endpoint"
          placeholder="https://oss-cn-beijing.aliyuncs.com"
          class="storage-input"
        />
      </div>
    </div>

    <div class="setting-row">
      <div class="setting-row-info">
        <div class="setting-row-label">Region 与 Bucket</div>
        <div class="setting-row-desc">目标地域标识及私有存储桶名称</div>
      </div>
      <div class="setting-row-control dual-inputs">
        <a-input v-model:value="cfg.region" placeholder="cn-beijing" class="region-input" />
        <a-input v-model:value="cfg.bucket" placeholder="so-101-vlm" class="bucket-input" />
      </div>
    </div>

    <div class="setting-row">
      <div class="setting-row-info">
        <div class="setting-row-label">AccessKey ID</div>
        <div class="setting-row-desc">建议使用具备单桶或 OSS 权限的 RAM 子账号</div>
      </div>
      <div class="setting-row-control">
        <a-input v-model:value="cfg.access_key_id" placeholder="LTAI..." class="storage-input" autocomplete="off" />
      </div>
    </div>

      <div class="setting-row">
        <div class="setting-row-info">
          <div class="setting-row-label">AccessKey Secret</div>
          <div class="setting-row-desc">密钥持久化于当前账号的云端配置中，界面自动脱敏展示</div>
        </div>
      <div class="setting-row-control">
        <a-input-password
          v-model:value="cfg.access_key_secret"
          :placeholder="secretMasked ? `已配置 ${secretMasked}（留空保持不变）` : '请输入 AccessKey Secret'"
          class="storage-input"
          autocomplete="new-password"
        />
      </div>
    </div>

    <div class="setting-row">
      <div class="setting-row-info">
        <div class="setting-row-label">路径前缀与寻址方式</div>
        <div class="setting-row-desc">阿里云/腾讯云建议虚拟主机模式 (virtual)，MinIO 建议路径模式 (path)</div>
      </div>
      <div class="setting-row-control dual-inputs">
        <a-input v-model:value="cfg.prefix" placeholder="前缀（可选，默认根目录）" class="bucket-input" />
        <a-select v-model:value="cfg.addressing_style" :options="ADDRESSING_OPTIONS" class="region-input" />
      </div>
    </div>

    <div class="setting-row action-row">
      <div class="setting-row-info">
        <div v-if="testResult" class="probe-line" :class="testResult.ok ? 'ok' : 'fail'">
          <span class="probe-dot" />
          <span>{{ testResult.ok ? testResult.message : `连通失败：${testResult.error}` }}</span>
        </div>
        <div v-else class="setting-row-desc">保存时会自动为存储桶配置只读 CORS，确保数采 MP4 视频可直连流畅回看</div>
      </div>
      <div class="setting-row-control">
        <a-button :loading="testing" @click="testConnection">
          <template #icon><ApiOutlined /></template>
          测试连通
        </a-button>
        <a-button type="primary" :loading="saving" @click="saveConfig">
          保存配置
        </a-button>
      </div>
    </div>
  </div>
  </div>
</template>

<script setup lang="ts">
import { onMounted, ref } from 'vue'
import {
  App as AntApp,
  Button as AButton,
  Input as AInput,
  InputPassword as AInputPassword,
  Select as ASelect,
} from 'ant-design-vue'
import { ApiOutlined } from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'

interface StorageConfigResp {
  ok: boolean
  storage: {
    enabled: boolean
    provider: string
    endpoint: string
    region: string
    bucket: string
    access_key_id: string
    access_key_secret_masked: string
    secret_set: boolean
    prefix: string
    addressing_style: string
    presign_expires_s: number
    configured: boolean
    active: boolean
  }
}

interface StorageTestResp {
  ok: boolean
  latency_ms?: number
  message?: string
  error?: string
}

const PROVIDER_OPTIONS = [
  { label: '阿里云 OSS', value: 'aliyun_oss' },
  { label: '腾讯云 COS', value: 'tencent_cos' },
  { label: 'Cloudflare R2', value: 'cloudflare_r2' },
  { label: '自建 MinIO', value: 'minio' },
  { label: 'AWS S3', value: 'aws_s3' },
  { label: '自定义 S3', value: 'custom' },
]

const ADDRESSING_OPTIONS = [
  { label: 'Virtual Host', value: 'virtual' },
  { label: 'Path Style', value: 'path' },
  { label: 'Auto', value: 'auto' },
]

const { message } = AntApp.useApp()

const active = ref(false)
const loaded = ref(false)
const secretMasked = ref('')
const saving = ref(false)
const testing = ref(false)
const testResult = ref<StorageTestResp | null>(null)

const cfg = ref({
  provider: 'aliyun_oss',
  endpoint: 'https://oss-cn-beijing.aliyuncs.com',
  region: 'cn-beijing',
  bucket: '',
  access_key_id: '',
  access_key_secret: '',
  prefix: '',
  addressing_style: 'virtual',
  presign_expires_s: 900,
})

function onProviderChange(val: unknown): void {
  const provider = String(val || '')
  if (provider === 'minio') {
    cfg.value.addressing_style = 'path'
  } else {
    cfg.value.addressing_style = 'virtual'
  }
}

async function loadConfig(): Promise<void> {
  try {
    const res = await api<StorageConfigResp>('/api/settings/storage')
    const s = res.storage
    cfg.value.provider = s.provider || 'aliyun_oss'
    cfg.value.endpoint = s.endpoint || ''
    cfg.value.region = s.region || 'cn-beijing'
    cfg.value.bucket = s.bucket || ''
    cfg.value.access_key_id = s.access_key_id || ''
    cfg.value.access_key_secret = ''
    cfg.value.prefix = s.prefix || ''
    cfg.value.addressing_style = s.addressing_style || 'virtual'
    cfg.value.presign_expires_s = s.presign_expires_s || 900
    secretMasked.value = s.access_key_secret_masked || ''
    active.value = Boolean(s.active)
  } catch (err) {
    message.error(`读取云端存储配置失败：${errorMessage(err)}`)
  } finally {
    loaded.value = true
  }
}

function buildPayload() {
  const c = cfg.value
  return {
    enabled: true,
    provider: c.provider,
    endpoint: c.endpoint.trim(),
    region: c.region.trim(),
    bucket: c.bucket.trim(),
    access_key_id: c.access_key_id.trim(),
    access_key_secret: c.access_key_secret.trim() || null,
    prefix: c.prefix.trim(),
    addressing_style: c.addressing_style,
    presign_expires_s: c.presign_expires_s,
    configure_cors: true,
  }
}

async function testConnection(): Promise<void> {
  testing.value = true
  testResult.value = null
  try {
    const res = await api<StorageTestResp>('/api/settings/storage/test', 'POST', buildPayload())
    testResult.value = res
    if (res.ok) {
      message.success(res.message || '云端存储连通正常')
    } else {
      message.error(`连通失败：${res.error || '未知错误'}`)
    }
  } catch (err) {
    const msg = errorMessage(err)
    testResult.value = { ok: false, error: msg }
    message.error(`连通测试失败：${msg}`)
  } finally {
    testing.value = false
  }
}

async function saveConfig(): Promise<void> {
  saving.value = true
  try {
    const res = await api<StorageConfigResp>('/api/settings/storage', 'POST', buildPayload())
    secretMasked.value = res.storage.access_key_secret_masked || ''
    active.value = Boolean(res.storage.active)
    cfg.value.access_key_secret = ''
    message.success('云端存储配置已保存')
  } catch (err) {
    message.error(`保存失败：${errorMessage(err)}`)
  } finally {
    saving.value = false
  }
}

onMounted(() => {
  void loadConfig()
})
</script>

<style scoped>
.section-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  padding-bottom: 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.065);
}

.section-title-group {
  display: flex;
  align-items: center;
  gap: 12px;
}

.section-title {
  margin: 0;
  font-size: 20px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.02em;
}

.conn-indicator {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 2px 10px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.05);
  font-size: 12px;
  font-weight: 500;
  color: #64748b;
}

.conn-indicator.on {
  background: #ecfdf5;
  color: #047857;
}

.conn-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}

.setting-rows {
  display: flex;
  flex-direction: column;
}

.setting-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 24px;
  padding: 16px 0;
  border-bottom: 1px solid rgba(15, 23, 42, 0.055);
}

.setting-row.action-row {
  border-bottom: none;
  padding-top: 20px;
}

.setting-row-info {
  min-width: 0;
  flex: 1;
}

.setting-row-label {
  font-size: 14px;
  font-weight: 600;
  color: #0f172a;
}

.setting-row-desc {
  margin-top: 3px;
  font-size: 12.5px;
  color: #64748b;
  line-height: 1.5;
}

.setting-row-control {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.storage-input {
  width: 320px;
}

.dual-inputs {
  width: 320px;
}

.region-input {
  width: 128px;
  flex-shrink: 0;
}

.bucket-input {
  flex: 1;
  min-width: 0;
}

.probe-line {
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-size: 12.5px;
  font-weight: 500;
}

.probe-line.ok {
  color: #047857;
}

.probe-line.fail {
  color: #dc2626;
}

.probe-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: currentColor;
  flex-shrink: 0;
}

@media (max-width: 768px) {
  .setting-row {
    flex-direction: column;
    align-items: stretch;
    gap: 10px;
  }
  .storage-input,
  .dual-inputs {
    width: 100%;
  }
}
</style>
