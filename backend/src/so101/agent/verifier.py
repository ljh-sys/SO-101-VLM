"""done 声明的服务端校验。"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any

_PICK_PATTERN = re.compile(r"抓|拿|夹|拾取|pick|grab|grasp", re.IGNORECASE)
_LIFT_CLEARANCE_MM = 20.0


@dataclass(frozen=True)
class DoneCheck:
    ok: bool
    reason: str
    evidence: dict[str, Any]


def verify_done(
    *,
    success: bool,
    instruction: str,
    blocked: bool,
    aborted: bool,
    close_commanded: bool,
    last_holding: bool,
    ever_held: bool,
    z_mm: float,
    grasp_z: float,
) -> DoneCheck:
    evidence = {
        "blocked": blocked,
        "aborted": aborted,
        "close_commanded": close_commanded,
        "last_holding": last_holding,
        "ever_held": ever_held,
        "z_mm": round(z_mm, 1),
        "grasp_z": round(grasp_z, 1),
    }
    if not success:
        return DoneCheck(True, "模型主动声明任务失败", evidence)
    if aborted:
        return DoneCheck(False, "最近一次运动被急停中断，不能声明成功", evidence)
    if blocked:
        return DoneCheck(False, "最近一次运动受阻（blocked=true），请先抬高并重新定位", evidence)
    if close_commanded and not last_holding:
        return DoneCheck(False, "闭爪后未检测到夹持物体（holding=false），请重新对准并闭爪", evidence)
    if _PICK_PATTERN.search(instruction) and not ever_held:
        return DoneCheck(False, "任务要求抓取，但全程未检测到夹持物体，不能声明成功", evidence)
    if ever_held and z_mm < grasp_z + _LIFT_CLEARANCE_MM:
        return DoneCheck(
            False,
            f"夹持物体尚未抬升到安全净空（Z={z_mm:.1f} < {grasp_z + _LIFT_CLEARANCE_MM:.1f}mm）",
            evidence,
        )
    return DoneCheck(True, "通过服务端证据校验", evidence)
