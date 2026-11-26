"""网球抓取精校数据持久化与视差/高度补偿计算。"""
from __future__ import annotations

import json
from typing import Any

from so101.repositories import settings_repo

GRASP_CALIB_KEY = "grasp_calibration_json"


def load_grasp_calibration() -> dict[str, Any] | None:
    raw = settings_repo.get(GRASP_CALIB_KEY)
    if not raw:
        return None
    try:
        data = json.loads(raw)
    except Exception:
        return None
    if not isinstance(data, dict) or not data.get("calibrated"):
        return None
    return data


def save_grasp_calibration(data: dict[str, Any]) -> dict[str, Any]:
    payload = dict(data)
    payload["calibrated"] = True
    settings_repo.set(GRASP_CALIB_KEY, json.dumps(payload, ensure_ascii=False))
    return payload


def clear_grasp_calibration() -> None:
    settings_repo.delete(GRASP_CALIB_KEY)


def apply_ball_offset(
    x_mm: float,
    y_mm: float,
    grasp_calib: dict[str, Any] | None = None,
) -> tuple[float, float]:
    """将手眼桌面单应矩阵算出的球坐标加上球心高度视差偏移补偿 (dx, dy)。"""
    calib = grasp_calib if grasp_calib is not None else load_grasp_calibration()
    if not calib:
        return float(x_mm), float(y_mm)
    dx = float(calib.get("ball_offset_x_mm") or 0.0)
    dy = float(calib.get("ball_offset_y_mm") or 0.0)
    # 防止异常脏数据导致超大偏移
    dx = max(-60.0, min(60.0, dx))
    dy = max(-60.0, min(60.0, dy))
    return round(float(x_mm) + dx, 2), round(float(y_mm) + dy, 2)


def resolve_grasp_params(
    surface_z_mm: float = 0.0,
    grasp_calib: dict[str, Any] | None = None,
    override_roll_deg: float | None = None,
) -> dict[str, Any]:
    """解析生效的抓取高度、悬停高度、第 5 轴角度与悬停像素靶心。"""
    calib = grasp_calib if grasp_calib is not None else load_grasp_calibration()
    default_grasp_z = surface_z_mm + 20.0
    default_hover_z = max(surface_z_mm + 105.0, 95.0)
    default_roll = -90.0

    if not calib:
        return {
            "calibrated": False,
            "grasp_z_mm": default_grasp_z,
            "hover_z_mm": default_hover_z,
            "roll_deg": default_roll if override_roll_deg is None else float(override_roll_deg),
            "hover_target_uv": None,
            "ball_offset_x_mm": 0.0,
            "ball_offset_y_mm": 0.0,
            "table_surface": "smooth",
        }

    grasp_z = float(calib["ball_grasp_z_mm"]) if calib.get("ball_grasp_z_mm") is not None else default_grasp_z
    hover_z = float(calib["hover_z_mm"]) if calib.get("hover_z_mm") is not None else default_hover_z
    roll_deg = (
        float(override_roll_deg)
        if override_roll_deg is not None
        else float(calib.get("grasp_roll_deg", default_roll))
    )
    uv = calib.get("hover_target_uv")
    hover_uv = (float(uv[0]), float(uv[1])) if isinstance(uv, (list, tuple)) and len(uv) == 2 else None
    return {
        "calibrated": True,
        "grasp_z_mm": grasp_z,
        "hover_z_mm": hover_z,
        "roll_deg": roll_deg,
        "hover_target_uv": hover_uv,
        "ball_offset_x_mm": float(calib.get("ball_offset_x_mm") or 0.0),
        "ball_offset_y_mm": float(calib.get("ball_offset_y_mm") or 0.0),
        "table_surface": str(calib.get("table_surface") or "smooth"),
    }
