import { translateHardwareError } from './servoError'

export async function api<T>(path: string, method = 'GET', body?: unknown): Promise<T> {
  const res = await fetch(path, {
    method,
    headers: body === undefined ? undefined : { 'Content-Type': 'application/json' },
    body: body === undefined ? undefined : JSON.stringify(body),
  })
  if (!res.ok) {
    let detail = res.statusText
    try {
      const data = (await res.json()) as { detail?: string }
      detail = data.detail || detail
    } catch {
      // 非 JSON 错误体,保留 statusText
    }
    throw new Error(detail)
  }
  return (res.status === 204 ? null : await res.json()) as T
}

export function errorMessage(err: unknown): string {
  const raw = err instanceof Error ? err.message : String(err)
  return translateHardwareError(raw)
}
