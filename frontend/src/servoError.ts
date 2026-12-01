const STATUS_BITS: Array<[number, string]> = [
  [0x01, '电压异常（过压/欠压）'],
  [0x02, '角度传感器异常'],
  [0x04, '过热保护'],
  [0x08, '过流/电气异常'],
  [0x10, '通信校验错误'],
  [0x20, '过载堵转保护'],
]

export function describeServoStatusBits(bits: number): string {
  const labels = STATUS_BITS.filter(([bit]) => (bits & bit) !== 0).map(([, label]) => label)
  return labels.length ? labels.join('、') : `未知状态码 0x${bits.toString(16).toUpperCase().padStart(2, '0')}`
}

export function isServoCommError(raw: string | null | undefined): boolean {
  if (!raw) return false
  return /serial I\/O error|no response/i.test(raw)
}

export function describeServoError(raw: string | null | undefined): string {
  if (!raw) return ''
  const match = /status error 0x([0-9a-f]{2})/i.exec(raw)
  if (match) {
    const bits = parseInt(match[1], 16)
    return `状态错误 (${describeServoStatusBits(bits)})`
  }
  if (/serial I\/O error/i.test(raw)) return '串口通信异常（请检查 USB 线或供电）'
  if (/no response/i.test(raw)) return '舵机无响应（请检查舵机供电与总线接线）'
  if (/truncated frame/i.test(raw)) return '总线回包截断（通信受干扰）'
  if (/checksum mismatch/i.test(raw)) return '总线校验和错误（通信受干扰）'
  if (/wrong id in reply/i.test(raw)) return '总线回包舵机 ID 不匹配'
  return raw
}

export function translateHardwareError(raw: string): string {
  if (!raw) return raw
  let out = raw.replace(
    /servo\s+(\d+)\s*:\s*status error 0x([0-9a-f]{2})(?:\s*\([^)]*\))?/gi,
    (_m, sid: string, hex: string) => {
      const bits = parseInt(hex, 16)
      return `舵机 ID ${sid} 故障：${describeServoStatusBits(bits)} (0x${hex.toUpperCase()})`
    },
  )
  out = out.replace(/servo\s+(\d+)\s*:\s*no response/gi, '舵机 ID $1 无响应（请检查供电或总线接线）')
  out = out.replace(/servo\s+(\d+)\s*:\s*truncated frame/gi, '舵机 ID $1 回包不完整')
  out = out.replace(/servo\s+(\d+)\s*:\s*checksum mismatch/gi, '舵机 ID $1 通信校验错误')
  out = out.replace(/servo\s+(\d+)\s*:\s*serial I\/O error\s*:/gi, '舵机 ID $1 串口通信异常:')
  return out
}
