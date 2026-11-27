"""Agent 执行 Harness：工具参数校验、物理安全护栏、死循环/振荡检测与运行遥测。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from so101 import kinematics

VALID_TOOLS = {
    "scan_tabletop",
    "hover_pixel",
    "descend_and_pick",
    "pick_pixel",
    "place_pixel",
    "place_here",
    "go_home",
    "move_to",
    "move_relative",
    "pick_xy",
    "pick_and_place_xy",
    "open_gripper",
    "close_gripper",
    "move_joints",
    "park_out_of_view",
    "done",
}

_OPPOSITE_DIRS = {
    "forward": "backward",
    "backward": "forward",
    "left": "right",
    "right": "left",
    "up": "down",
    "down": "up",
}


@dataclass(frozen=True)
class ValidationResult:
    ok: bool
    error: str = ""
    sanitized_args: dict[str, Any] = field(default_factory=dict)
    warnings: tuple[str, ...] = ()


def _to_float(val: Any, name: str) -> tuple[float | None, str | None]:
    try:
        num = float(val)
    except (TypeError, ValueError):
        return None, f"参数 `{name}` 必须为数字，收到: {val!r}"
    if not math.isfinite(num):
        return None, f"参数 `{name}` 不能为 NaN/Inf"
    return num, None


def validate_tool_call(
    tool_name: str,
    raw_args: dict[str, Any] | None,
    *,
    surface_z_mm: float | None = None,
) -> ValidationResult:
    """在执行真机/仿真运动前校验工具名、必填字段与工作空间安全边界。"""
    if tool_name not in VALID_TOOLS:
        return ValidationResult(
            ok=False,
            error=f"未知工具 `{tool_name}`，可用工具: {', '.join(sorted(VALID_TOOLS))}",
        )

    args = dict(raw_args or {})
    warnings: list[str] = []
    min_safe_z = float(getattr(kinematics, 'Z_MIN_MM', -160.0))
    if surface_z_mm is not None:
        # 允许比标定桌面略低 15mm 以兼容指尖/球体压紧，但严禁猛撞桌面
        min_safe_z = max(float(getattr(kinematics, 'Z_MIN_MM', -160.0)), surface_z_mm - 15.0)

    if tool_name == "move_to":
        for req in ("x_mm", "y_mm", "z_mm"):
            if req not in args:
                return ValidationResult(ok=False, error=f"move_to 缺少必填参数 `{req}`")
        x, err = _to_float(args["x_mm"], "x_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        y, err = _to_float(args["y_mm"], "y_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        z, err = _to_float(args["z_mm"], "z_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        assert x is not None and y is not None and z is not None

        r = math.hypot(x, y)
        if not (75.0 <= r <= 365.0):
            return ValidationResult(
                ok=False,
                error=f"move_to 目标水平半径 R={r:.1f}mm 超出机械臂可达区间 [75, 365]mm",
            )
        if z < min_safe_z:
            warnings.append(f"z_mm={z:.1f} 低于桌面安全下限，已钳制为 {min_safe_z:.1f}mm")
            z = min_safe_z
        elif z > float(getattr(kinematics, 'Z_MAX_MM', 260.0)):
            warnings.append(f"z_mm={z:.1f} 高于上限，已钳制为 {float(getattr(kinematics, 'Z_MAX_MM', 260.0)):.1f}mm")
            z = float(getattr(kinematics, 'Z_MAX_MM', 260.0))

        args["x_mm"] = round(x, 2)
        args["y_mm"] = round(y, 2)
        args["z_mm"] = round(z, 2)
        if "pitch_deg" in args and args["pitch_deg"] is not None:
            pitch, err = _to_float(args["pitch_deg"], "pitch_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert pitch is not None
            args["pitch_deg"] = max(20.0, min(115.0, pitch))
        if "roll_deg" in args and args["roll_deg"] is not None:
            roll, err = _to_float(args["roll_deg"], "roll_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert roll is not None
            args["roll_deg"] = max(-120.0, min(120.0, roll))
        return ValidationResult(ok=True, sanitized_args=args, warnings=tuple(warnings))

    if tool_name == "move_relative":
        direction = str(args.get("direction") or "").strip().lower()
        if direction not in _OPPOSITE_DIRS:
            return ValidationResult(
                ok=False,
                error=f"move_relative 方向 `{direction}` 无效，仅支持 forward/backward/left/right/up/down",
            )
        dist, err = _to_float(args.get("distance_mm"), "distance_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        assert dist is not None
        if dist <= 0:
            return ValidationResult(ok=False, error="move_relative 的 distance_mm 必须大于 0")
        if dist > 120.0:
            warnings.append(f"distance_mm={dist:.1f} 过大，已钳制为 120.0mm")
            dist = 120.0
        args["direction"] = direction
        args["distance_mm"] = round(dist, 2)
        return ValidationResult(ok=True, sanitized_args=args, warnings=tuple(warnings))

    if tool_name in ("hover_pixel", "pick_pixel", "place_pixel"):
        for req in ("u", "v"):
            if req not in args:
                return ValidationResult(ok=False, error=f"{tool_name} 缺少必填参数 `{req}`")
        u_val, err = _to_float(args["u"], "u")
        if err:
            return ValidationResult(ok=False, error=err)
        v_val, err = _to_float(args["v"], "v")
        if err:
            return ValidationResult(ok=False, error=err)
        assert u_val is not None and v_val is not None
        if not (0.0 <= u_val <= 1000.0 and 0.0 <= v_val <= 1000.0):
            return ValidationResult(
                ok=False,
                error=f"{tool_name} 像素坐标 ({u_val}, {v_val}) 必须在归一化范围 [0, 1000] 内",
            )
        args["u"] = round(u_val, 1)
        args["v"] = round(v_val, 1)
        if args.get("height_above_table_mm") is not None:
            h_val, err = _to_float(args["height_above_table_mm"], "height_above_table_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert h_val is not None
            args["height_above_table_mm"] = round(max(45.0, min(170.0, h_val)), 1)
        if args.get("object_height_mm") is not None:
            oh_val, err = _to_float(args["object_height_mm"], "object_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert oh_val is not None
            args["object_height_mm"] = round(max(4.0, min(140.0, oh_val)), 1)
        if args.get("object_width_mm") is not None:
            ow_val, err = _to_float(args["object_width_mm"], "object_width_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ow_val is not None
            args["object_width_mm"] = round(max(4.0, min(90.0, ow_val)), 1)
        if args.get("place_height_mm") is not None:
            ph_val, err = _to_float(args["place_height_mm"], "place_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ph_val is not None
            args["place_height_mm"] = round(max(8.0, min(175.0, ph_val)), 1)
        if args.get("roll_deg") is not None:
            roll, err = _to_float(args["roll_deg"], "roll_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert roll is not None
            args["roll_deg"] = round(max(-120.0, min(120.0, roll)), 1)
        return ValidationResult(ok=True, sanitized_args=args)

    if tool_name == "place_here":
        if args.get("place_height_mm") is None:
            args["place_height_mm"] = 28.0
        ph_val, err = _to_float(args["place_height_mm"], "place_height_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        assert ph_val is not None
        args["place_height_mm"] = round(max(8.0, min(140.0, ph_val)), 1)
        return ValidationResult(ok=True, sanitized_args=args)

    if tool_name == "descend_and_pick":
        if args.get("object_height_mm") is None:
            args["object_height_mm"] = 25.0
        oh_val, err = _to_float(args["object_height_mm"], "object_height_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        assert oh_val is not None
        args["object_height_mm"] = round(max(4.0, min(140.0, oh_val)), 1)
        if args.get("roll_deg") is not None:
            roll, err = _to_float(args["roll_deg"], "roll_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert roll is not None
            args["roll_deg"] = round(max(-120.0, min(120.0, roll)), 1)
        return ValidationResult(ok=True, sanitized_args=args)

    if tool_name == "pick_xy":
        for req in ("pick_x_mm", "pick_y_mm"):
            if req not in args:
                return ValidationResult(ok=False, error=f"pick_xy 缺少必填参数 `{req}`")
        px, err = _to_float(args["pick_x_mm"], "pick_x_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        py, err = _to_float(args["pick_y_mm"], "pick_y_mm")
        if err:
            return ValidationResult(ok=False, error=err)
        assert px is not None and py is not None
        r_pick = math.hypot(px, py)
        if not (85.0 <= r_pick <= 365.0):
            return ValidationResult(
                ok=False,
                error=f"pick_xy 抓取点 ({px:.1f}, {py:.1f}) 半径 R={r_pick:.1f}mm 超出可达区间 [85, 365]mm",
            )
        args["pick_x_mm"] = round(px, 2)
        args["pick_y_mm"] = round(py, 2)
        if args.get("object_height_mm") is not None:
            oh_val, err = _to_float(args["object_height_mm"], "object_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert oh_val is not None
            args["object_height_mm"] = round(max(4.0, min(140.0, oh_val)), 1)
        if args.get("object_width_mm") is not None:
            ow_val, err = _to_float(args["object_width_mm"], "object_width_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ow_val is not None
            args["object_width_mm"] = round(max(4.0, min(90.0, ow_val)), 1)
        if args.get("roll_deg") is not None:
            roll, err = _to_float(args["roll_deg"], "roll_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert roll is not None
            args["roll_deg"] = max(-120.0, min(120.0, roll))
        return ValidationResult(ok=True, sanitized_args=args)

    if tool_name == "pick_and_place_xy":
        for req in ("pick_x_mm", "pick_y_mm", "place_x_mm", "place_y_mm"):
            if req not in args:
                return ValidationResult(ok=False, error=f"pick_and_place_xy 缺少必填参数 `{req}`")
        vals: dict[str, float] = {}
        for req in ("pick_x_mm", "pick_y_mm", "place_x_mm", "place_y_mm"):
            v, err = _to_float(args[req], req)
            if err:
                return ValidationResult(ok=False, error=err)
            assert v is not None
            vals[req] = v
        r_pick = math.hypot(vals["pick_x_mm"], vals["pick_y_mm"])
        r_place = math.hypot(vals["place_x_mm"], vals["place_y_mm"])
        if not (85.0 <= r_pick <= 365.0):
            return ValidationResult(
                ok=False,
                error=f"抓取点 ({vals['pick_x_mm']:.1f}, {vals['pick_y_mm']:.1f}) 半径 R={r_pick:.1f}mm 超出可达区间 [85, 365]mm",
            )
        if not (85.0 <= r_place <= 365.0):
            return ValidationResult(
                ok=False,
                error=f"放置点 ({vals['place_x_mm']:.1f}, {vals['place_y_mm']:.1f}) 半径 R={r_place:.1f}mm 超出可达区间 [85, 365]mm",
            )
        for k, v in vals.items():
            args[k] = round(v, 2)
        if args.get("object_height_mm") is not None:
            oh_val, err = _to_float(args["object_height_mm"], "object_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert oh_val is not None
            args["object_height_mm"] = round(max(4.0, min(140.0, oh_val)), 1)
        if args.get("object_width_mm") is not None:
            ow_val, err = _to_float(args["object_width_mm"], "object_width_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ow_val is not None
            args["object_width_mm"] = round(max(4.0, min(90.0, ow_val)), 1)
        if args.get("place_height_mm") is not None:
            ph_val, err = _to_float(args["place_height_mm"], "place_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ph_val is not None
            args["place_height_mm"] = round(max(8.0, min(175.0, ph_val)), 1)
        if args.get("place_z_mm") is not None:
            pz, err = _to_float(args["place_z_mm"], "place_z_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert pz is not None
            args["place_z_mm"] = round(max(min_safe_z, min(float(getattr(kinematics, 'Z_MAX_MM', 260.0)), pz)), 2)
        if args.get("roll_deg") is not None:
            roll, err = _to_float(args["roll_deg"], "roll_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert roll is not None
            args["roll_deg"] = max(-120.0, min(120.0, roll))
        return ValidationResult(ok=True, sanitized_args=args, warnings=tuple(warnings))

    if tool_name == "done":
        if "success" not in args:
            args["success"] = True
        args["success"] = bool(args["success"])
        args["summary"] = str(args.get("summary") or ("任务完成" if args["success"] else "任务未完成"))
        return ValidationResult(ok=True, sanitized_args=args)

    return ValidationResult(ok=True, sanitized_args=args)


class LoopGuard:
    """检测重复无效调用、往复振荡与连续受阻，并生成给模型的纠偏提示。"""

    def __init__(self) -> None:
        self._history: list[tuple[str, dict[str, Any], bool, bool]] = []

    def record(
        self,
        tool_name: str,
        args: dict[str, Any],
        *,
        blocked: bool = False,
        unreachable: bool = False,
    ) -> str:
        self._history.append((tool_name, dict(args), blocked, unreachable))
        alerts: list[str] = []

        # 1. 连续 2 次相同动作且参数几乎一致
        if len(self._history) >= 2:
            t1, a1, _, _ = self._history[-2]
            t2, a2, _, _ = self._history[-1]
            if t1 == t2 and t2 not in ("open_gripper", "scan_tabletop"):
                k1 = {k: v for k, v in a1.items() if k != "why"}
                k2 = {k: v for k, v in a2.items() if k != "why"}
                if k1 == k2:
                    alerts.append(
                        f"【重复动作提醒】连续两次调用 `{t2}` 且参数完全相同，请更换策略或先调用 `scan_tabletop` 重新观测。"
                    )

        # 2. 往复振荡检测（如 left -> right 或 forward -> backward）
        if len(self._history) >= 2:
            t1, a1, _, _ = self._history[-2]
            t2, a2, _, _ = self._history[-1]
            if t1 == "move_relative" and t2 == "move_relative":
                d1 = str(a1.get("direction", ""))
                d2 = str(a2.get("direction", ""))
                if _OPPOSITE_DIRS.get(d1) == d2:
                    alerts.append(
                        f"【振荡检测】刚刚出现 `{d1}` ↔ `{d2}` 反向往复移动，请减小步长（10~15mm）或直接改用 `scan_tabletop` + `pick_and_place_xy`。"
                    )

        # 3. 连续 2 次不可达或受阻
        if len(self._history) >= 2:
            _, _, b1, u1 = self._history[-2]
            _, _, b2, u2 = self._history[-1]
            if (b1 or u1) and (b2 or u2):
                alerts.append(
                    "【连续受限告警】连续两步出现阻挡或逆解不可达，请先抬高到安全净空或调用 `scan_tabletop` 回到标定扫描位。"
                )

        return "\n".join(alerts)


@dataclass
class HarnessMetrics:
    llm_calls: int = 0
    llm_total_ms: int = 0
    motion_total_s: float = 0.0
    guardrail_blocks: int = 0
    verify_rejects: int = 0
    tool_counts: dict[str, int] = field(default_factory=dict)

    def record_llm(self, latency_ms: int) -> None:
        self.llm_calls += 1
        self.llm_total_ms += max(0, int(latency_ms))

    def record_tool(self, tool_name: str, move_s: float) -> None:
        self.tool_counts[tool_name] = self.tool_counts.get(tool_name, 0) + 1
        self.motion_total_s = round(self.motion_total_s + max(0.0, float(move_s)), 2)

    def to_dict(self) -> dict[str, Any]:
        return {
            "llm_calls": self.llm_calls,
            "llm_avg_ms": round(self.llm_total_ms / self.llm_calls, 1) if self.llm_calls else 0.0,
            "motion_total_s": self.motion_total_s,
            "guardrail_blocks": self.guardrail_blocks,
            "verify_rejects": self.verify_rejects,
            "tool_counts": dict(self.tool_counts),
        }
