"""正运动学与刻度/角度换算（自动融合姿态校准参数）。"""
from __future__ import annotations

import json
import math
import threading

from so101.core.auth import get_current_user_id
from so101.domain.servo import (
    DEG_PER_TICK,
    POSITION_CENTER,
    POSITION_MAX,
    POSITION_MIN,
    TICKS_PER_DEG,
)
from so101.kinematics.gripper import (
    get_tcp_tip_tf,
    gripper_close_tick,
    gripper_open_tick,
    gripper_tick_to_pct,
)
from so101.kinematics.transforms import STATIC_TFS, matmul, rot_z
from so101.repositories import settings_repo

_ARM_CALIB_KEY = "arm_view_calibration"
_calib_lock = threading.Lock()
_joint_calib_cache: dict[str, dict[int, tuple[int, float]]] = {}


def _default_joint_calib() -> dict[int, tuple[int, float]]:
    return {sid: (1, 0.0) for sid in range(1, 6)}


def _load_joint_calib() -> dict[int, tuple[int, float]]:
    calib = _default_joint_calib()
    try:
        raw = settings_repo.get(_ARM_CALIB_KEY)
    except Exception:
        return calib
    if not raw:
        return calib
    try:
        parsed = json.loads(raw)
        joints = parsed.get("joints") if isinstance(parsed, dict) else None
        if isinstance(joints, dict):
            for sid in range(1, 6):
                entry = joints.get(str(sid))
                if not isinstance(entry, dict):
                    continue
                sign = -1 if entry.get("sign") == -1 else 1
                offset = float(entry.get("offset_deg", 0.0))
                if math.isfinite(offset):
                    calib[sid] = (sign, max(-180.0, min(180.0, offset)))
    except Exception:
        pass
    return calib


def evict_user_cache(user_id: str) -> None:
    """清理指定账号在内存中的关节姿态标定缓存。"""
    with _calib_lock:
        _joint_calib_cache.pop(user_id, None)


def get_arm_joint_calib() -> dict[int, tuple[int, float]]:
    """获取当前账号缓存的 1..5 轴姿态校准 (sign, offset_deg)。"""
    uid = get_current_user_id()
    with _calib_lock:
        cached = _joint_calib_cache.get(uid)
        if cached is None:
            cached = _load_joint_calib()
            _joint_calib_cache[uid] = cached
        return dict(cached)


def refresh_arm_calib() -> dict[int, tuple[int, float]]:
    """保存姿态校准后立即刷新当前账号内存缓存。"""
    uid = get_current_user_id()
    fresh = _load_joint_calib()
    with _calib_lock:
        _joint_calib_cache[uid] = fresh
    return dict(fresh)


def tick_to_deg(tick: int | float) -> float:
    return (float(tick) - POSITION_CENTER) * DEG_PER_TICK


def deg_to_tick(deg: float) -> int:
    return max(POSITION_MIN, min(POSITION_MAX, int(round(POSITION_CENTER + deg * TICKS_PER_DEG))))


def joint_tick_to_deg(sid: int, tick: int | float) -> float:
    """将指定关节的实际舵机刻度按姿态校准参数转换为 URDF 关节角（度）。"""
    sign, offset_deg = get_arm_joint_calib().get(sid, (1, 0.0))
    return sign * (float(tick) - POSITION_CENTER) * DEG_PER_TICK + offset_deg


def joint_deg_to_unclamped_tick(sid: int, deg: float) -> int:
    """将指定关节的 URDF 关节角（度）按姿态校准参数反算为未裁剪的原始刻度（用于跨圈/禁区判断）。"""
    sign, offset_deg = get_arm_joint_calib().get(sid, (1, 0.0))
    raw_deg = (float(deg) - offset_deg) * sign
    return int(round(POSITION_CENTER + raw_deg * TICKS_PER_DEG))


def joint_deg_to_tick(sid: int, deg: float) -> int:
    """将指定关节的 URDF 关节角（度）按姿态校准参数反算为舵机刻度。"""
    return max(POSITION_MIN, min(POSITION_MAX, joint_deg_to_unclamped_tick(sid, deg)))


def fk_wrist_tf_deg(q_deg: list[float]) -> list[list[float]]:
    """计算 J1..J5 腕部末端（应用 TCP 指尖偏置之前）的 4x4 齐次变换矩阵。"""
    T = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    for stf, q in zip(STATIC_TFS, q_deg):
        T = matmul(T, matmul(stf, rot_z(math.radians(q))))
    return T


def fk_wrist_tf_ticks(ticks: dict[int, int]) -> list[list[float]]:
    """由舵机刻度计算 J5 腕部 4x4 齐次变换矩阵（含姿态校准，不含指尖偏置）。"""
    q_deg = [joint_tick_to_deg(sid, ticks.get(sid, POSITION_CENTER)) for sid in range(1, 6)]
    return fk_wrist_tf_deg(q_deg)


def jaw_opening_dir_world(ticks: dict[int, int]) -> tuple[float, float, float]:
    """返回 SO-101 动爪相对定爪张开的单位方向向量 (dx, dy, dz)（基座世界系）。

    SO-101 为单动爪结构，URDF 中 moving_jaw 相对闭爪基准点 (gripper_frame) 沿 gripper_link 的 +X 轴张开。
    """
    T = fk_wrist_tf_ticks(ticks)
    vx, vy, vz = T[0][0], T[1][0], T[2][0]
    norm = math.sqrt(vx * vx + vy * vy + vz * vz)
    if norm < 1e-9:
        return (1.0, 0.0, 0.0)
    return (vx / norm, vy / norm, vz / norm)


def _xy_vec_to_move_dir(vx: float, vy: float) -> str:
    """将基座水平面方向向量转为可读的 move_relative 方向提示（支持 45° 对角组合）。"""
    ax, ay = abs(vx), abs(vy)
    if ax < 1e-6 and ay < 1e-6:
        return "forward"
    dx_name = "forward" if vx >= 0 else "backward"
    dy_name = "left" if vy >= 0 else "right"
    if ax >= ay * 1.8:
        return dx_name
    if ay >= ax * 1.8:
        return dy_name
    return f"{dx_name} + {dy_name}"


def hover_image_directions(ticks: dict[int, int]) -> dict[str, str]:
    """根据当前腕部姿态矩阵计算悬停俯拍画面四个方向（上/下/左/右）对应的基座 move_relative 方向。

    在默认 180° 校正腕部相机下：画面右 (+u) 对应腕部 +X_w（动爪张开方向），画面上 (-v) 对应腕部 +Y_w。
    """
    T = fk_wrist_tf_ticks(ticks)
    rx, ry = T[0][0], T[1][0]   # 画面偏右 (+u)
    ux, uy = T[0][1], T[1][1]   # 画面偏上 (-v)
    return {
        "up": _xy_vec_to_move_dir(ux, uy),
        "down": _xy_vec_to_move_dir(-ux, -uy),
        "left": _xy_vec_to_move_dir(-rx, -ry),
        "right": _xy_vec_to_move_dir(rx, ry),
    }


# SO-101 URDF moving_jaw_so101_v1 转轴至爪尖 (moving_jaw_sph_tip1 pos="-0.012 -0.078") 水平旋转臂长（mm）
_MOVING_JAW_ARM_MM = math.hypot(12.0, 78.0)
# SO-101 URDF wrist_cam 光心在 wrist_roll_follower 坐标系中的真实偏移（m）
_WRIST_CAM_LOCAL_M = (-0.00296, 0.05436, -0.05310)


def wrist_camera_pos_mm(ticks: dict[int, int]) -> tuple[float, float, float]:
    """返回指定关节刻度下腕部相机光心在机械臂基座世界系中的 3D 坐标 (x, y, z)（mm）。"""
    T = fk_wrist_tf_ticks(ticks)
    cx, cy, cz = _WRIST_CAM_LOCAL_M
    wx = (T[0][0] * cx + T[0][1] * cy + T[0][2] * cz + T[0][3]) * 1000.0
    wy = (T[1][0] * cx + T[1][1] * cy + T[1][2] * cz + T[1][3]) * 1000.0
    wz = (T[2][0] * cx + T[2][1] * cy + T[2][2] * cz + T[2][3]) * 1000.0
    return (round(wx, 1), round(wy, 1), round(wz, 1))


def estimate_jaw_opening_mm(gripper_tick: int | float) -> float:
    """根据 6 号舵机相对标定闭爪位的真实转角与 URDF 动爪臂长，计算两爪尖之间的张开弦长（mm）。"""
    close_tick = float(gripper_close_tick())
    open_tick = float(gripper_open_tick())
    sign = 1.0 if open_tick >= close_tick else -1.0
    delta_ticks = max(0.0, (float(gripper_tick) - close_tick) * sign)
    delta_rad = math.radians(delta_ticks * DEG_PER_TICK)
    opening_mm = 2.0 * _MOVING_JAW_ARM_MM * math.sin(min(math.pi * 0.5, delta_rad * 0.5))
    return round(max(0.0, min(115.0, opening_mm)), 1)


def gripper_tick_for_opening_mm(opening_mm: float) -> int:
    """`estimate_jaw_opening_mm` 的逆映射：按期望爪口弦长（mm）计算目标 6 号舵机刻度并严格钳制在闭/张标定行程内。"""
    close_tick = int(gripper_close_tick())
    open_tick = int(gripper_open_tick())
    max_open_mm = estimate_jaw_opening_mm(open_tick)
    req_mm = max(0.0, float(opening_mm))
    if req_mm >= max_open_mm - 1.0:
        return open_tick
    ratio = max(0.0, min(1.0, req_mm / (2.0 * _MOVING_JAW_ARM_MM)))
    delta_rad = 2.0 * math.asin(ratio)
    delta_ticks = math.degrees(delta_rad) / DEG_PER_TICK
    sign = 1.0 if open_tick >= close_tick else -1.0
    raw = int(round(close_tick + sign * delta_ticks))
    lo, hi = min(close_tick, open_tick), max(close_tick, open_tick)
    return max(lo, min(hi, raw))


def fk_deg(q_deg: list[float]) -> tuple[float, float, float, float, float]:
    """由关节角计算指尖位姿（应用末端 TCP 标定偏置）。"""
    T = matmul(fk_wrist_tf_deg(q_deg), get_tcp_tip_tf())

    x_mm = T[0][3] * 1000.0
    y_mm = T[1][3] * 1000.0
    z_mm = T[2][3] * 1000.0
    pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, -T[2][2]))))
    roll_deg = float(q_deg[4]) if len(q_deg) >= 5 else 0.0
    return x_mm, y_mm, z_mm, pitch_deg, roll_deg


def fk_ticks(ticks: dict[int, int]) -> dict[str, float]:
    """由舵机刻度计算指尖位姿（应用姿态校准与末端标定）。"""
    q_deg = [joint_tick_to_deg(sid, ticks.get(sid, POSITION_CENTER)) for sid in range(1, 6)]
    x_mm, y_mm, z_mm, pitch_deg, roll_deg = fk_deg(q_deg)
    g_tick = ticks.get(6, gripper_open_tick())
    return {
        "x_mm": round(x_mm, 1),
        "y_mm": round(y_mm, 1),
        "z_mm": round(z_mm, 1),
        "pitch_deg": round(pitch_deg, 1),
        "roll_deg": round(roll_deg, 1),
        "gripper_pct": gripper_tick_to_pct(g_tick),
        "gripper_tick": int(g_tick),
    }


def joints_deg_from_ticks(ticks: dict[int, int]) -> dict[str, float]:
    """返回校准后的关节角与夹爪开度。"""
    return {
        "shoulder_pan": round(joint_tick_to_deg(1, ticks.get(1, POSITION_CENTER)), 1),
        "shoulder_lift": round(joint_tick_to_deg(2, ticks.get(2, POSITION_CENTER)), 1),
        "elbow_flex": round(joint_tick_to_deg(3, ticks.get(3, POSITION_CENTER)), 1),
        "wrist_flex": round(joint_tick_to_deg(4, ticks.get(4, POSITION_CENTER)), 1),
        "wrist_roll": round(joint_tick_to_deg(5, ticks.get(5, POSITION_CENTER)), 1),
        "gripper_pct": gripper_tick_to_pct(ticks.get(6, gripper_open_tick())),
    }


def estimate_cartesian_position(ticks: dict[int, int]) -> tuple[float, float, float]:
    """返回指尖 (x, y, z)，单位 mm。"""
    pose = fk_ticks(ticks)
    return pose["x_mm"], pose["y_mm"], pose["z_mm"]


# SO-101 物理机械限位在 URDF 坐标系下的标称中点（度）：
# 实测多台出厂/标准装机 SO-101 的硬件 EEPROM 限位总行程高度一致（J2≈207°、J3≈194°、J4≈205°），
# 但机械硬限位相对 URDF 0° 存在固定结构非对称（J2≈-3.0°、J3≈+3.2°、J4≈-6.5°）。
SO101_EEPROM_NOMINAL_MID_DEG: dict[int, float] = {
    2: -4.5,
    3: 3.2,
    4: -6.0,
}
SO101_EEPROM_VALID_SPAN_TICKS: tuple[int, int] = (1700, 2900)
SO101_EEPROM_MAX_OFFSET_DEG = 45.0
SO101_EEPROM_NEEDS_ALIGN_THRESHOLD_DEG = 4.5


def estimate_joint_offsets_from_eeprom_limits(
    hw_limits: dict[int, tuple[int, int]] | None,
    current_joints: dict[str, object] | None = None,
) -> dict[str, object]:
    """根据舵机硬件 EEPROM 机械限位自动估算 J2/J3/J4 零位偏置（度），免除人工肉眼微调姿态校准。"""
    if not isinstance(hw_limits, dict) or not hw_limits:
        return {
            "available": False,
            "reason": "未读取到舵机硬件 EEPROM 限位，请先连接机械臂串口",
            "hw_limits": {},
            "recommended_offsets": {},
            "deltas_deg": {},
            "max_delta_deg": 0.0,
            "needs_align": False,
        }

    lo_span, hi_span = SO101_EEPROM_VALID_SPAN_TICKS
    recommended: dict[str, float] = {}
    deltas: dict[str, float] = {}
    used_limits: dict[str, list[int]] = {}

    for sid in (2, 3, 4):
        lim = hw_limits.get(sid)
        if not isinstance(lim, (tuple, list)) or len(lim) != 2:
            return {
                "available": False,
                "reason": f"舵机 J{sid} 缺少有效的硬件 EEPROM 限位，无法自动对齐",
                "hw_limits": used_limits,
                "recommended_offsets": {},
                "deltas_deg": {},
                "max_delta_deg": 0.0,
                "needs_align": False,
            }
        lo, hi = int(lim[0]), int(lim[1])
        if (lo == 0 and hi >= 4095) or hi <= lo:
            return {
                "available": False,
                "reason": f"舵机 J{sid} 硬件 EEPROM 限位处于出厂无限制状态（{lo}~{hi}），请先完成底层限位写入",
                "hw_limits": used_limits,
                "recommended_offsets": {},
                "deltas_deg": {},
                "max_delta_deg": 0.0,
                "needs_align": False,
            }
        span = hi - lo
        if not (lo_span <= span <= hi_span):
            return {
                "available": False,
                "reason": f"舵机 J{sid} 硬件 EEPROM 行程异常（{lo}~{hi}，跨度 {span} tick），为防误对齐已取消",
                "hw_limits": used_limits,
                "recommended_offsets": {},
                "deltas_deg": {},
                "max_delta_deg": 0.0,
                "needs_align": False,
            }

        key = str(sid)
        entry = current_joints.get(key) if isinstance(current_joints, dict) else None
        sign = -1 if isinstance(entry, dict) and entry.get("sign") == -1 else 1
        cur_off = float(entry.get("offset_deg", 0.0)) if isinstance(entry, dict) else 0.0
        if not math.isfinite(cur_off):
            cur_off = 0.0

        mid_tick = 0.5 * (lo + hi)
        actual_mid_deg = sign * (mid_tick - POSITION_CENTER) * DEG_PER_TICK
        rec_off = SO101_EEPROM_NOMINAL_MID_DEG[sid] - actual_mid_deg
        rec_off = round(max(-SO101_EEPROM_MAX_OFFSET_DEG, min(SO101_EEPROM_MAX_OFFSET_DEG, rec_off)), 1)
        recommended[key] = rec_off
        deltas[key] = round(rec_off - cur_off, 1)
        used_limits[key] = [lo, hi]

    max_delta = max((abs(v) for v in deltas.values()), default=0.0)
    return {
        "available": True,
        "reason": "",
        "hw_limits": used_limits,
        "recommended_offsets": recommended,
        "deltas_deg": deltas,
        "max_delta_deg": round(max_delta, 1),
        "needs_align": max_delta >= SO101_EEPROM_NEEDS_ALIGN_THRESHOLD_DEG,
    }
