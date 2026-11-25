const STATUS_BITS: Array<[number, string]> = [
  [0x01, '电压异常'],
  [0x02, '角度传感器异常'],
  [0x04, '过热'],
  [0x08, '电气异常'],
  [0x20, '过载'],
]

export function describeServoError(raw: string | null | undefined): string {
  if (!raw) return ''
  const match = /status error 0x([0-9a-f]{2})/i.exec(raw)
  if (match) {
    const bits = parseInt(match[1], 16)
    const labels = STATUS_BITS.filter(([bit]) => (bits & bit) !== 0).map(([, label]) => label)
    return labels.length ? `状态错误:${labels.join('、')}` : raw
  }
  if (raw.includes('serial I/O error')) return '串口通信失败'
  if (raw.includes('no response')) return '无响应'
  return raw
}
