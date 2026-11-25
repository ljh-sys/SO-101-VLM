/** 三维姿态显示标定：把舵机刻度映射到 URDF 关节角，仅用于前端可视化。 */

export const TICK_CENTER = 2048
export const TICKS_PER_RAD = 4096 / (2 * Math.PI)
// 实机机械限位约 1434(闭合端) / 2886(张开端)，控制端点各留少量余量
export const GRIPPER_CLOSE_TICK = 1450
export const GRIPPER_OPEN_TICK = 2850

export const JOINT_NAME_BY_SERVO: Record<number, string> = {
  1: 'shoulder_pan',
  2: 'shoulder_lift',
  3: 'elbow_flex',
  4: 'wrist_flex',
  5: 'wrist_roll',
  6: 'gripper',
}

export interface JointViewCalibration {
  /** 关节运动方向：1 与舵机正向一致，-1 反向 */
  sign: 1 | -1
  /** 零位偏移角（度），叠加在 2048 刻度的原始角度上 */
  offset_deg: number
}

export interface GripperViewCalibration {
  /** 实机完全闭合状态对应的舵机刻度 */
  closed_tick: number
  /** 实机完全张开状态对应的舵机刻度 */
  open_tick: number
  /** 闭合刻度对应的 URDF 夹爪角（度） */
  closed_deg: number
  /** 张开刻度对应的 URDF 夹爪角（度） */
  open_deg: number
}

export interface ArmViewCalibration {
  joints: Record<string, JointViewCalibration>
  gripper: GripperViewCalibration
}

// 默认值按 URDF 的 new-calib 零位约定：J1-J4 行程中点即 0°，
// J5 行程 [-2.74385, 2.84121] 的中点约 +2.789°；
// 夹爪按 URDF 机械极限 [-10°, 100°] 映射物理闭合/张开刻度。
export function defaultArmViewCalibration(): ArmViewCalibration {
  return {
    joints: {
      '1': { sign: 1, offset_deg: 0 },
      '2': { sign: 1, offset_deg: 0 },
      '3': { sign: 1, offset_deg: 0 },
      '4': { sign: 1, offset_deg: 0 },
      '5': { sign: 1, offset_deg: 2.789 },
    },
    gripper: {
      closed_tick: GRIPPER_CLOSE_TICK,
      open_tick: GRIPPER_OPEN_TICK,
      closed_deg: -10,
      open_deg: 100,
    },
  }
}

function clamp(value: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, value))
}

function finiteOr(value: unknown, fallback: number): number {
  return typeof value === 'number' && Number.isFinite(value) ? value : fallback
}

/** 将后端/本地读到的任意数据收敛为合法标定值。 */
export function normalizeArmViewCalibration(raw: unknown): ArmViewCalibration {
  const calib = defaultArmViewCalibration()
  if (!raw || typeof raw !== 'object') return calib
  const data = raw as {
    joints?: Record<string, { sign?: unknown; offset_deg?: unknown }>
    gripper?: {
      closed_tick?: unknown
      open_tick?: unknown
      closed_deg?: unknown
      open_deg?: unknown
    }
  }

  for (const sid of ['1', '2', '3', '4', '5']) {
    const entry = data.joints?.[sid]
    if (!entry || typeof entry !== 'object') continue
    if (entry.sign === 1 || entry.sign === -1) calib.joints[sid].sign = entry.sign
    calib.joints[sid].offset_deg = clamp(finiteOr(entry.offset_deg, 0), -180, 180)
  }

  if (data.gripper && typeof data.gripper === 'object') {
    const closedTick = Math.round(clamp(finiteOr(data.gripper.closed_tick, GRIPPER_CLOSE_TICK), 0, 4095))
    const openTick = Math.round(clamp(finiteOr(data.gripper.open_tick, GRIPPER_OPEN_TICK), 0, 4095))
    if (closedTick !== openTick) {
      calib.gripper.closed_tick = closedTick
      calib.gripper.open_tick = openTick
    }
    calib.gripper.closed_deg = clamp(finiteOr(data.gripper.closed_deg, -10), -180, 180)
    calib.gripper.open_deg = clamp(finiteOr(data.gripper.open_deg, 100), -180, 180)
  }
  return calib
}

function gripperFraction(tick: number, calib: ArmViewCalibration): number {
  const span = calib.gripper.open_tick - calib.gripper.closed_tick
  if (span === 0) return 0
  return clamp((tick - calib.gripper.closed_tick) / span, 0, 1)
}

/** 单轴实际刻度 → 标定后的 URDF 角度（度）。 */
export function calibratedDegFromTick(sid: number, tick: number, calib: ArmViewCalibration): number {
  if (sid === 6) {
    const p = gripperFraction(tick, calib)
    return calib.gripper.closed_deg + p * (calib.gripper.open_deg - calib.gripper.closed_deg)
  }
  const joint = calib.joints[String(sid)]
  if (!joint) return 0
  return joint.sign * ((tick - TICK_CENTER) * 360) / 4096 + joint.offset_deg
}

/** 全部刻度 → URDF 关节弧度，直接喂给 urdf-loader。 */
export function calibratedJointValues(
  ticks: Record<string, number>,
  calib: ArmViewCalibration
): Record<string, number> {
  const values: Record<string, number> = {}
  for (let sid = 1; sid <= 5; sid += 1) {
    const tick = ticks[String(sid)]
    if (!Number.isFinite(tick)) continue
    const joint = calib.joints[String(sid)]
    if (!joint) continue
    values[JOINT_NAME_BY_SERVO[sid]] = (calibratedDegFromTick(sid, tick, calib) * Math.PI) / 180
  }
  const gripperTick = ticks['6']
  if (Number.isFinite(gripperTick)) {
    values.gripper = (calibratedDegFromTick(6, gripperTick, calib) * Math.PI) / 180
  }
  return values
}
