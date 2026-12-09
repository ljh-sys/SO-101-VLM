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
  if (!raw) return '操作失败，请稍后重试'
  const text = raw.trim()

  // 串口底层 OS / pyserial 报错转友好中文
  const portMatch = /\/dev\/[^\s'":,)]+/.exec(text)
  const portLabel = portMatch ? ` ${portMatch[0]}` : ''
  if (/no such file or directory|errno\s*2\b/i.test(text) && /serial|port|串口|tty/i.test(text)) {
    return `未检测到串口${portLabel}，请检查 USB 线连接`
  }
  if (/permission denied|errno\s*13\b/i.test(text) && /serial|port|串口|tty/i.test(text)) {
    return `无权访问串口${portLabel}，请检查串口权限 (dialout)`
  }
  if (/device or resource busy|errno\s*16\b/i.test(text)) {
    if (/video|camera|相机/i.test(text)) {
      return `相机设备${portLabel}正被其他程序占用`
    }
    return `串口${portLabel}正被其他程序占用，请关闭占用进程后重试`
  }
  if (/could not open port/i.test(text)) {
    return `无法打开串口${portLabel}，请检查 USB 连接与权限`
  }
  if (/input\/output error|errno\s*5\b|device reports readiness to read/i.test(text)) {
    return '串口通信中断，请重新插拔 USB 线或检查供电'
  }

  // 网络与通用 HTTP 报错转友好中文
  if (/^failed to fetch$/i.test(text) || /^networkerror/i.test(text) || /^load failed$/i.test(text)) {
    return '无法连接本地服务，请确认后端已启动'
  }
  if (/^internal server error$/i.test(text)) {
    return '服务内部异常，请查看终端日志'
  }
  if (/^(bad gateway|service unavailable|gateway timeout)$/i.test(text)) {
    return '后端服务暂不可用，请稍后重试'
  }
  if (/^not found$/i.test(text)) {
    return '请求的接口或资源不存在'
  }
  if (/timed?\s*out/i.test(text) && !/[\u4e00-\u9fa5]/.test(text)) {
    return '请求超时，请检查设备状态后重试'
  }

  // 舵机总线状态码与通信错误翻译
  let out = text.replace(
    /servo\s+(\d+)\s*:\s*status error 0x([0-9a-f]{2})(?:\s*\([^)]*\))?/gi,
    (_m, sid: string, hex: string) => {
      const bits = parseInt(hex, 16)
      return `舵机 J${sid} 异常：${describeServoStatusBits(bits)}`
    },
  )
  out = out.replace(/servo\s+(\d+)\s*:\s*no response/gi, '舵机 J$1 无响应（请检查供电或总线接线）')
  out = out.replace(/servo\s+(\d+)\s*:\s*truncated frame/gi, '舵机 J$1 回包不完整')
  out = out.replace(/servo\s+(\d+)\s*:\s*checksum mismatch/gi, '舵机 J$1 通信校验错误')
  out = out.replace(/servo\s+(\d+)\s*:\s*serial I\/O error\s*:?\s*/gi, '舵机 J$1 串口通信中断')
  out = out.replace(/无法打开串口\s*[:：]\s*(未检测到串口|无权访问串口|串口.*占用|无法打开串口)/, '$1')
  return out
}
