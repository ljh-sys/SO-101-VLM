import { translateHardwareError } from '../utils/servoError'

type UnauthorizedHandler = () => void
let unauthorizedHandler: UnauthorizedHandler | null = null

export function setUnauthorizedHandler(fn: UnauthorizedHandler): void {
  unauthorizedHandler = fn
}

export async function api<T>(path: string, method = 'GET', body?: unknown): Promise<T> {
  const res = await fetch(path, {
    method,
    credentials: 'same-origin',
    headers: body === undefined ? undefined : { 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  })
  if (!res.ok) {
    let detail = res.statusText
    try {
      const data = (await res.json()) as { detail?: unknown }
      if (typeof data.detail === 'string' && data.detail) {
        detail = data.detail
      } else if (Array.isArray(data.detail) && data.detail.length > 0) {
        detail = data.detail
          .map((item) => {
            if (typeof item === 'string') return item
            if (item && typeof item === 'object' && 'msg' in item) {
              return String((item as { msg?: unknown }).msg || '')
            }
            return ''
          })
          .filter(Boolean)
          .join('；') || detail
      }
    } catch {
      // 非 JSON 错误体，保留 statusText
    }
    if (res.status === 401 && !path.startsWith('/api/auth/')) {
      unauthorizedHandler?.()
    }
    throw new Error(detail)
  }
  return (res.status === 204 ? null : await res.json()) as T
}

export function errorMessage(err: unknown): string {
  const raw = err instanceof Error ? err.message : String(err)
  return translateHardwareError(raw)
}
