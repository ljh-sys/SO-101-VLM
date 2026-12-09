"""done 声明的服务端校验。"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Any

_PICK_PATTERN = re.compile(r"抓|拿|夹|拾取|pick|grab|grasp", re.IGNORECASE)
_PLACE_PATTERN = re.compile(
    r"放|丢|置|[装投移送搬摆搁塞收存插][进入到至]|[抓拿夹].{0,14}?[进入]|"
    r"归类|分类|分拣|盖上|盖住|盖到|盖在|盖好|罩|倒扣|叠|堆|摞|移开|挪开|"
    r"\b(?:place|drop|put|into|insert|sort|deposit|cover|stack)\b",
    re.IGNORECASE,
)
_LIFT_CLEARANCE_MM = 20.0


def is_place_instruction(instruction: str) -> bool:
    """判断用户指令是否包含明确放置/投放/罩盖/移位意图（避免因“瓶盖/笔盒/碗”等物体名词误判纯抓取指令）。"""
    return bool(_PLACE_PATTERN.search(instruction or ""))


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
    placed_ok: bool = False,
) -> DoneCheck:
    is_place_task = is_place_instruction(instruction)
    evidence = {
        "blocked": blocked,
        "aborted": aborted,
        "close_commanded": close_commanded,
        "last_holding": last_holding,
        "ever_held": ever_held,
        "placed_ok": placed_ok,
        "is_place_task": is_place_task,
        "z_mm": round(z_mm, 1),
        "grasp_z": round(grasp_z, 1),
    }
    if not success:
        return DoneCheck(True, "模型主动声明任务失败", evidence)
    if aborted:
        return DoneCheck(False, "最近一次运动被急停中断，不能声明成功", evidence)
    # 若已真实抓起并完成放置闭环，即使此前某次移动有轻微载荷告警也直接放行，避免模型死循环不结束
    if placed_ok and ever_held and not last_holding:
        return DoneCheck(True, "通过标定抓放闭环校验", evidence)
    if blocked:
        return DoneCheck(False, "最近一次运动受阻（blocked=true），请先抬高并重新定位", evidence)
    if is_place_task and not placed_ok:
        return DoneCheck(False, "任务要求放置到目标位置，但尚未完成放置动作（placed_ok=false）", evidence)
    if close_commanded and not last_holding:
        return DoneCheck(False, "闭爪后未检测到夹持物体（holding=false），请重新对准并闭爪", evidence)
    if _PICK_PATTERN.search(instruction) and not ever_held:
        return DoneCheck(False, "任务要求抓取，但全程未检测到夹持物体，不能声明成功", evidence)
    # 仅对“抓取抬起”类任务强制要求当前仍在抓持且高于安全净空；若是抓放任务且已松爪释放则允许
    if ever_held and (last_holding or not is_place_task) and z_mm < grasp_z + _LIFT_CLEARANCE_MM:
        return DoneCheck(
            False,
            f"夹持物体尚未抬升到安全净空（Z={z_mm:.1f} < {grasp_z + _LIFT_CLEARANCE_MM:.1f}mm）",
            evidence,
        )
    return DoneCheck(True, "通过服务端证据校验", evidence)
