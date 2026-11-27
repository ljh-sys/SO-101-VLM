"""正运动学与刻度/角度换算（自动融合姿态校准参数）。"""
from __future__ import annotations

import json
import math
import threading

from so101.domain.servo import (
    DEG_PER_TICK,
    POSITION_CENTER,
    POSITION_MAX,
    POSITION_MIN,
    TICKS_PER_DEG,
)
from so101.kinematics.gripper import get_tcp_tip_tf, gripper_open_tick, gripper_tick_to_pct
from so101.kinematics.transforms import STATIC_TFS, matmul, rot_z
from so101.repositories import settings_repo

_ARM_CALIB_KEY = "arm_view_calibration"
_calib_lock = threading.Lock()
_joint_calib_cache: dict[int, tuple[int, float]] | None = None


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


def get_arm_joint_calib() -> dict[int, tuple[int, float]]:
    """获取缓存的 1..5 轴姿态校准 (sign, offset_deg)。"""
    global _joint_calib_cache
    with _calib_lock:
        if _joint_calib_cache is None:
            _joint_calib_cache = _load_joint_calib()
        return dict(_joint_calib_cache)


def refresh_arm_calib() -> dict[int, tuple[int, float]]:
    """保存姿态校准后立即刷新内存缓存。"""
    global _joint_calib_cache
    fresh = _load_joint_calib()
    with _calib_lock:
        _joint_calib_cache = fresh
    return dict(fresh)


def tick_to_deg(tick: int | float) -> float:
    return (float(tick) - POSITION_CENTER) * DEG_PER_TICK


def deg_to_tick(deg: float) -> int:
    return max(POSITION_MIN, min(POSITION_MAX, int(round(POSITION_CENTER + deg * TICKS_PER_DEG))))


def joint_tick_to_deg(sid: int, tick: int | float) -> float:
    """将指定关节的实际舵机刻度按姿态校准参数转换为 URDF 关节角（度）。"""
    sign, offset_deg = get_arm_joint_calib().get(sid, (1, 0.0))
    return sign * (float(tick) - POSITION_CENTER) * DEG_PER_TICK + offset_deg


def joint_deg_to_tick(sid: int, deg: float) -> int:
    """将指定关节的 URDF 关节角（度）按姿态校准参数反算为舵机刻度。"""
    sign, offset_deg = get_arm_joint_calib().get(sid, (1, 0.0))
    raw_deg = (float(deg) - offset_deg) * sign
    return max(POSITION_MIN, min(POSITION_MAX, int(round(POSITION_CENTER + raw_deg * TICKS_PER_DEG))))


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


def estimate_jaw_opening_mm(gripper_tick: int | float) -> float:
    """根据 6 号舵机刻度估算当前两爪尖之间的张开宽度（mm）。"""
    pct = gripper_tick_to_pct(gripper_tick)
    # 实测 URDF 几何在 0..60% 开度段近似线性（~1.45 mm/%），上限约 105mm
    return round(max(0.0, min(105.0, pct * 1.45)), 1)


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
