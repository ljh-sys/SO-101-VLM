"""正运动学与刻度/角度换算。"""
from __future__ import annotations

import math

from so101.domain.servo import (
    DEG_PER_TICK,
    GRIPPER_OPEN,
    POSITION_CENTER,
    POSITION_MAX,
    POSITION_MIN,
    TICKS_PER_DEG,
)
from so101.kinematics.gripper import gripper_tick_to_pct
from so101.kinematics.transforms import STATIC_TFS, TIP_TF, matmul, rot_z


def tick_to_deg(tick: int | float) -> float:
    return (float(tick) - POSITION_CENTER) * DEG_PER_TICK


def deg_to_tick(deg: float) -> int:
    return max(POSITION_MIN, min(POSITION_MAX, int(round(POSITION_CENTER + deg * TICKS_PER_DEG))))


def fk_deg(q_deg: list[float]) -> tuple[float, float, float, float, float]:
    """由关节角计算指尖位姿。"""
    T = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
    for stf, q in zip(STATIC_TFS, q_deg):
        T = matmul(T, matmul(stf, rot_z(math.radians(q))))
    T = matmul(T, TIP_TF)

    x_mm = T[0][3] * 1000.0
    y_mm = T[1][3] * 1000.0
    z_mm = T[2][3] * 1000.0
    pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, -T[2][2]))))
    roll_deg = float(q_deg[4]) if len(q_deg) >= 5 else 0.0
    return x_mm, y_mm, z_mm, pitch_deg, roll_deg


def fk_ticks(ticks: dict[int, int]) -> dict[str, float]:
    """由舵机刻度计算指尖位姿。"""
    q_deg = [tick_to_deg(ticks.get(sid, POSITION_CENTER)) for sid in range(1, 6)]
    x_mm, y_mm, z_mm, pitch_deg, roll_deg = fk_deg(q_deg)
    g_tick = ticks.get(6, GRIPPER_OPEN)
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
    """返回关节角与夹爪开度。"""
    return {
        "shoulder_pan": round(tick_to_deg(ticks.get(1, POSITION_CENTER)), 1),
        "shoulder_lift": round(tick_to_deg(ticks.get(2, POSITION_CENTER)), 1),
        "elbow_flex": round(tick_to_deg(ticks.get(3, POSITION_CENTER)), 1),
        "wrist_flex": round(tick_to_deg(ticks.get(4, POSITION_CENTER)), 1),
        "wrist_roll": round(tick_to_deg(ticks.get(5, POSITION_CENTER)), 1),
        "gripper_pct": gripper_tick_to_pct(ticks.get(6, GRIPPER_OPEN)),
    }


def estimate_cartesian_position(ticks: dict[int, int]) -> tuple[float, float, float]:
    """返回指尖 (x, y, z)，单位 mm。"""
    pose = fk_ticks(ticks)
    return pose["x_mm"], pose["y_mm"], pose["z_mm"]
