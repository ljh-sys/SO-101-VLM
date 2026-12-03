import { ref } from 'vue'
import { api } from '../api'

export interface AuthUser {
  id: string
  username: string
  display_name: string
  device_label: string
  is_admin: boolean
  token_version?: number
  created_at: string
  updated_at: string
}

interface AuthStatusResp {
  ok: boolean
  authenticated: boolean
  user: AuthUser | null
  db_driver?: string
  token_ttl_days?: number
  invite_required?: boolean
}

interface AuthLoginResp {
  ok: boolean
  token: string
  user: AuthUser
}

const user = ref<AuthUser | null>(null)
const authenticated = ref(false)
const checked = ref(false)
const dbDriver = ref('postgresql')
const tokenTtlDays = ref(30)
const inviteRequired = ref(false)

let inflightCheck: Promise<boolean> | null = null

interface BootWindow extends Window {
  __so101AuthBoot?: Promise<AuthStatusResp | null>
}

export async function ensureAuthChecked(force = false): Promise<boolean> {
  if (checked.value && !force) return authenticated.value
  if (inflightCheck && !force) return inflightCheck
  inflightCheck = (async () => {
    try {
      let res: AuthStatusResp | null = null
      const bootWin = typeof window !== 'undefined' ? (window as BootWindow) : null
      if (!force && bootWin?.__so101AuthBoot) {
        const bootPromise = bootWin.__so101AuthBoot
        bootWin.__so101AuthBoot = undefined
        res = await bootPromise
      }
      if (!res) {
        res = await api<AuthStatusResp>('/api/auth/status')
      }
      authenticated.value = Boolean(res.authenticated && res.user)
      user.value = res.user || null
      if (res.db_driver) dbDriver.value = res.db_driver
      if (typeof res.token_ttl_days === 'number') tokenTtlDays.value = res.token_ttl_days
      if (typeof res.invite_required === 'boolean') inviteRequired.value = res.invite_required
    } catch {
      authenticated.value = false
      user.value = null
    } finally {
      checked.value = true
      inflightCheck = null
    }
    return authenticated.value
  })()
  return inflightCheck
}

export function clearAuthState(): void {
  authenticated.value = false
  user.value = null
  checked.value = true
}

export async function loginAccount(username: string, password: string): Promise<AuthUser> {
  const res = await api<AuthLoginResp>('/api/auth/login', 'POST', { username, password })
  user.value = res.user
  authenticated.value = true
  checked.value = true
  return res.user
}

export async function registerAccount(
  username: string,
  password: string,
  displayName = '',
  deviceLabel = '',
  inviteCode = '',
): Promise<AuthUser> {
  const res = await api<AuthLoginResp>('/api/auth/register', 'POST', {
    username,
    password,
    display_name: displayName,
    device_label: deviceLabel,
    invite_code: inviteCode,
  })
  user.value = res.user
  authenticated.value = true
  checked.value = true
  return res.user
}

export async function logoutAccount(): Promise<void> {
  try {
    await api('/api/auth/logout', 'POST')
  } catch {
    // ignore
  }
  clearAuthState()
}

export async function logoutAllDevices(): Promise<void> {
  await api('/api/auth/logout-all', 'POST')
  clearAuthState()
}

export function useAuth() {
  return {
    user,
    authenticated,
    checked,
    dbDriver,
    tokenTtlDays,
    inviteRequired,
    ensureAuthChecked,
    loginAccount,
    registerAccount,
    logoutAccount,
    logoutAllDevices,
    clearAuthState,
  }
}
