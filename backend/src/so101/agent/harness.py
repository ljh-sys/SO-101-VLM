"""Agent 执行 Harness：工具参数校验、物理安全护栏、死循环/振荡检测与运行遥测。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

from so101 import kinematics
from so101.agent.tool_registry import tool_registry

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


MAX_GRASPABLE_WIDTH_MM = 105.0
MAX_GRASP_RETRIES = 3
STUCK_CONSECUTIVE_STEPS = 3
STUCK_DISPLACEMENT_MM = 3.0


@dataclass(frozen=True)
class ValidationResult:
    ok: bool
    error: str = ""
    sanitized_args: dict[str, Any] = field(default_factory=dict)
    warnings: tuple[str, ...] = ()
    ungraspable: bool = False


def classify_failure_tag(tool_name: str, result: dict[str, Any]) -> str:
    """为每步执行结果打上标准化失败归因标签，便于落库统计与前端展示。"""
    if not isinstance(result, dict):
        return ""
    if result.get("ungraspable"):
        return "ungraspable"
    if result.get("slipped_after_lift"):
        return "slip_after_lift"
    if result.get("timed_out"):
        return "timeout"
    if result.get("unreachable"):
        return "unreachable"
    if result.get("blocked"):
        # 若动作已明确成功（ok=True 且无报错，如已顺利放置或已稳稳夹起），前期瞬时微阻不归类为失败
        if not (result.get("ok") is True and not result.get("error") and (result.get("placed") or result.get("holding"))):
            return "blocked"
    if result.get("guardrail_blocked"):
        return "guardrail"
    if tool_name == "done" and result.get("verify_ok") is False:
        return "verify_rejected"
    if (
        tool_name in ("descend_and_pick", "pick_pixel", "pick_xy", "close_gripper")
        and result.get("holding") is False
        and not result.get("placed")
    ):
        return "empty_grasp"
    if result.get("ok") is False and result.get("error"):
        return "error"
    return ""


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
    allowed_tools = VALID_TOOLS | tool_registry.names()
    if tool_name not in allowed_tools:
        return ValidationResult(
            ok=False,
            error=f"未知工具 `{tool_name}`，可用工具: {', '.join(sorted(allowed_tools))}",
        )

    args = dict(raw_args or {})
    custom_validator = tool_registry.get_validator(tool_name)
    if custom_validator is not None:
        return custom_validator(args, surface_z_mm)

    if tool_name not in VALID_TOOLS:
        spec = tool_registry.get(tool_name)
        schema = spec.schema if spec is not None else None
        params = (schema or {}).get("function", {}).get("parameters", {}) if isinstance(schema, dict) else {}
        for req in params.get("required") or ():
            if req not in args or args.get(req) is None:
                return ValidationResult(ok=False, error=f"{tool_name} 缺少必填参数 `{req}`")
        return ValidationResult(ok=True, sanitized_args=args)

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

        if z < min_safe_z:
            warnings.append(f"z_mm={z:.1f} 低于桌面安全下限，已钳制为 {min_safe_z:.1f}mm")
            z = min_safe_z
        elif z > float(getattr(kinematics, 'Z_MAX_MM', 260.0)):
            warnings.append(f"z_mm={z:.1f} 高于上限，已钳制为 {float(getattr(kinematics, 'Z_MAX_MM', 260.0)):.1f}mm")
            z = float(getattr(kinematics, 'Z_MAX_MM', 260.0))

        ok_reach, reach_err = kinematics.check_spherical_reach(x, y, z, min_radius_mm=75.0)
        if not ok_reach:
            return ValidationResult(ok=False, error=f"move_to {reach_err}")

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
            args["roll_deg"] = max(-135.0, min(135.0, roll))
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
            if ow_val > 90.0:
                warnings.append(f"估算夹持宽度 {ow_val:.0f}mm 已按夹爪可用跨度收敛至 90.0mm")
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
            args["roll_deg"] = round(max(-135.0, min(135.0, roll)), 1)
        for group_keys in (
            ("axis_u1", "axis_v1", "axis_u2", "axis_v2"),
            ("place_axis_u1", "place_axis_v1", "place_axis_u2", "place_axis_v2"),
        ):
            if any(args.get(k) is not None for k in group_keys):
                if all(args.get(k) is not None for k in group_keys):
                    parsed_axis: dict[str, float] = {}
                    valid_axis = True
                    for ak in group_keys:
                        av, err = _to_float(args[ak], ak)
                        if err or av is None or not (0.0 <= av <= 1000.0):
                            valid_axis = False
                            break
                        parsed_axis[ak] = round(av, 1)
                    if valid_axis:
                        args.update(parsed_axis)
                    else:
                        for ak in group_keys:
                            args.pop(ak, None)
                else:
                    for ak in group_keys:
                        args.pop(ak, None)
        if args.get("off_center_grasp") is not None:
            args["off_center_grasp"] = bool(args["off_center_grasp"])
        if args.get("place_height_mm") is not None:
            ph, err = _to_float(args["place_height_mm"], "place_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ph is not None
            args["place_height_mm"] = round(max(8.0, min(190.0, ph)), 1)
        if args.get("place_u") is not None or args.get("place_v") is not None:
            if args.get("place_u") is None or args.get("place_v") is None:
                return ValidationResult(ok=False, error="预记录放置坐标需同时提供 place_u 与 place_v")
            pu, err = _to_float(args["place_u"], "place_u")
            if err:
                return ValidationResult(ok=False, error=err)
            pv, err = _to_float(args["place_v"], "place_v")
            if err:
                return ValidationResult(ok=False, error=err)
            assert pu is not None and pv is not None
            if not (0.0 <= pu <= 1000.0 and 0.0 <= pv <= 1000.0):
                return ValidationResult(
                    ok=False,
                    error=f"预记录放置坐标 ({pu}, {pv}) 必须在 [0, 1000] 内",
                )
            args["place_u"] = round(pu, 1)
            args["place_v"] = round(pv, 1)
        if args.get("place_target_height_mm") is not None:
            pth, err = _to_float(args["place_target_height_mm"], "place_target_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert pth is not None
            args["place_target_height_mm"] = round(max(0.0, min(160.0, pth)), 1)
        for sp_key in ("span_u", "span_v"):
            if args.get(sp_key) is not None:
                sp_val, err = _to_float(args[sp_key], sp_key)
                if err or sp_val is None or not (2.0 <= sp_val <= 900.0):
                    args.pop(sp_key, None)
                else:
                    args[sp_key] = round(sp_val, 1)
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
            args["roll_deg"] = round(max(-135.0, min(135.0, roll)), 1)
        for group_keys in (
            ("axis_u1", "axis_v1", "axis_u2", "axis_v2"),
            ("place_axis_u1", "place_axis_v1", "place_axis_u2", "place_axis_v2"),
        ):
            if any(args.get(k) is not None for k in group_keys):
                if all(args.get(k) is not None for k in group_keys):
                    parsed_axis: dict[str, float] = {}
                    valid_axis = True
                    for ak in group_keys:
                        av, err = _to_float(args[ak], ak)
                        if err or av is None or not (0.0 <= av <= 1000.0):
                            valid_axis = False
                            break
                        parsed_axis[ak] = round(av, 1)
                    if valid_axis:
                        args.update(parsed_axis)
                    else:
                        for ak in group_keys:
                            args.pop(ak, None)
                else:
                    for ak in group_keys:
                        args.pop(ak, None)
        if args.get("off_center_grasp") is not None:
            args["off_center_grasp"] = bool(args["off_center_grasp"])
        if args.get("place_height_mm") is not None:
            ph, err = _to_float(args["place_height_mm"], "place_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert ph is not None
            args["place_height_mm"] = round(max(8.0, min(190.0, ph)), 1)
        if args.get("place_u") is not None or args.get("place_v") is not None:
            if args.get("place_u") is None or args.get("place_v") is None:
                return ValidationResult(ok=False, error="预记录放置坐标需同时提供 place_u 与 place_v")
            pu, err = _to_float(args["place_u"], "place_u")
            if err:
                return ValidationResult(ok=False, error=err)
            pv, err = _to_float(args["place_v"], "place_v")
            if err:
                return ValidationResult(ok=False, error=err)
            assert pu is not None and pv is not None
            if not (0.0 <= pu <= 1000.0 and 0.0 <= pv <= 1000.0):
                return ValidationResult(
                    ok=False,
                    error=f"预记录放置坐标 ({pu}, {pv}) 必须在 [0, 1000] 内",
                )
            args["place_u"] = round(pu, 1)
            args["place_v"] = round(pv, 1)
        if args.get("place_target_height_mm") is not None:
            pth, err = _to_float(args["place_target_height_mm"], "place_target_height_mm")
            if err:
                return ValidationResult(ok=False, error=err)
            assert pth is not None
            args["place_target_height_mm"] = round(max(0.0, min(160.0, pth)), 1)
        for sp_key in ("span_u", "span_v"):
            if args.get(sp_key) is not None:
                sp_val, err = _to_float(args[sp_key], sp_key)
                if err or sp_val is None or not (2.0 <= sp_val <= 900.0):
                    args.pop(sp_key, None)
                else:
                    args[sp_key] = round(sp_val, 1)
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
        ok_pick, pick_err = kinematics.check_spherical_reach(px, py, surface_z_mm, min_radius_mm=85.0)
        if not ok_pick:
            return ValidationResult(ok=False, error=f"pick_xy 抓取点 {pick_err}")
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
            if ow_val > 90.0:
                warnings.append(f"估算夹持宽度 {ow_val:.0f}mm 已按夹爪可用跨度收敛至 90.0mm")
            args["object_width_mm"] = round(max(4.0, min(90.0, ow_val)), 1)
        if args.get("roll_deg") is not None:
            roll, err = _to_float(args["roll_deg"], "roll_deg")
            if err:
                return ValidationResult(ok=False, error=err)
            assert roll is not None
            args["roll_deg"] = max(-135.0, min(135.0, roll))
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
        ok_pick, pick_err = kinematics.check_spherical_reach(
            vals["pick_x_mm"], vals["pick_y_mm"], surface_z_mm, min_radius_mm=85.0
        )
        if not ok_pick:
            return ValidationResult(ok=False, error=f"抓取点 {pick_err}")
        ok_place, place_err = kinematics.check_spherical_reach(
            vals["place_x_mm"], vals["place_y_mm"], surface_z_mm, min_radius_mm=85.0
        )
        if not ok_place:
            return ValidationResult(ok=False, error=f"放置点 {place_err}")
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
            if ow_val > 90.0:
                warnings.append(f"估算夹持宽度 {ow_val:.0f}mm 已按夹爪可用跨度收敛至 90.0mm")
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
            args["roll_deg"] = max(-135.0, min(135.0, roll))
        return ValidationResult(ok=True, sanitized_args=args, warnings=tuple(warnings))

    if tool_name == "done":
        if "success" not in args:
            args["success"] = True
        args["success"] = bool(args["success"])
        args["summary"] = str(args.get("summary") or ("任务完成" if args["success"] else "任务未完成"))
        return ValidationResult(ok=True, sanitized_args=args)

    return ValidationResult(ok=True, sanitized_args=args)


class LoopGuard:
    """检测重复无效调用、往复振荡、连续受阻、抓取重试上限（3 次）与原地卡死（连续 3 步位移 < 3mm）。"""

    _GRASP_TOOLS = {"descend_and_pick", "pick_pixel", "pick_xy", "close_gripper"}
    _MOTION_TOOLS = {
        "hover_pixel",
        "descend_and_pick",
        "pick_pixel",
        "place_pixel",
        "place_here",
        "move_to",
        "move_relative",
        "move_joints",
        "pick_xy",
        "pick_and_place_xy",
    }

    def __init__(self) -> None:
        self._history: list[tuple[str, dict[str, Any], bool, bool]] = []
        self._last_tcp: tuple[float, float, float] | None = None
        self.grasp_failures: int = 0
        self.stuck_count: int = 0
        self.hover_adjust_count: int = 0
        self._in_hover_align: bool = False
        self.abort_reason: str = ""

    def record(
        self,
        tool_name: str,
        args: dict[str, Any],
        *,
        blocked: bool = False,
        unreachable: bool = False,
        tcp_xyz: tuple[float, float, float] | None = None,
        holding: bool = False,
        placed: bool = False,
    ) -> str:
        self._history.append((tool_name, dict(args), blocked, unreachable))
        alerts: list[str] = []

        # 0. 悬停后微调次数软约束：圆球等难抓物品保留最多 1 次精准纠偏，随后督促直接下抓，避免连续微调耗时
        if tool_name == "hover_pixel":
            self._in_hover_align = not holding
            self.hover_adjust_count = 0
        elif tool_name in self._GRASP_TOOLS or tool_name in ("scan_tabletop", "place_pixel", "place_here", "done") or holding or placed:
            self._in_hover_align = False
            self.hover_adjust_count = 0
        elif self._in_hover_align and tool_name == "move_relative" and not holding:
            self.hover_adjust_count += 1
            if self.hover_adjust_count >= 1:
                alerts.append(
                    "【悬停纠偏已到位】悬停后已完成微调纠偏，下一步请直接调用 `descend_and_pick(object_height_mm=...)` 下探抓取，不要继续重复微调！"
                )

        # 0a. 抓取重试上限检测（连续 3 次抓取失败即触发卡点上报）
        if holding or placed:
            self.grasp_failures = 0
        elif tool_name in self._GRASP_TOOLS and not holding:
            self.grasp_failures += 1
            if self.grasp_failures >= MAX_GRASP_RETRIES:
                self.abort_reason = (
                    f"连续 {self.grasp_failures} 次抓取未成功（上限 {MAX_GRASP_RETRIES} 次），已自动上报卡点中止，请检查物体位置或标定精度"
                )
                alerts.append(f"【抓取重试超限】{self.abort_reason}")

        # 0b. 原地卡死检测（连续 3 步运动目标位移 < 3mm 且未形成夹持/放置进展）
        if tcp_xyz is not None and tool_name in self._MOTION_TOOLS:
            if holding or placed:
                self.stuck_count = 0
            elif self._last_tcp is not None:
                disp = math.sqrt(
                    (tcp_xyz[0] - self._last_tcp[0]) ** 2
                    + (tcp_xyz[1] - self._last_tcp[1]) ** 2
                    + (tcp_xyz[2] - self._last_tcp[2]) ** 2
                )
                if disp < STUCK_DISPLACEMENT_MM:
                    self.stuck_count += 1
                else:
                    self.stuck_count = 0
            self._last_tcp = tcp_xyz
            if self.stuck_count >= STUCK_CONSECUTIVE_STEPS and not self.abort_reason:
                self.abort_reason = (
                    f"连续 {self.stuck_count} 步运动末端位移小于 {STUCK_DISPLACEMENT_MM:.0f}mm 且未收敛，判定原地卡死并自动中止"
                )
                alerts.append(f"【原地卡死检测】{self.abort_reason}")
        elif tcp_xyz is not None:
            self._last_tcp = tcp_xyz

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
                        f"【振荡检测】刚刚出现 `{d1}` ↔ `{d2}` 反向往复移动，请减小步长（10~15mm）或直接改用 `scan_tabletop` 重新定位。"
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
    prompt_tokens: int = 0
    cached_tokens: int = 0
    completion_tokens: int = 0
    reasoning_tokens: int = 0
    tool_counts: dict[str, int] = field(default_factory=dict)

    def record_llm(self, latency_ms: int, usage: dict[str, Any] | None = None) -> None:
        self.llm_calls += 1
        self.llm_total_ms += max(0, int(latency_ms))
        if isinstance(usage, dict):
            self.prompt_tokens += max(0, int(usage.get("prompt_tokens", 0) or 0))
            self.cached_tokens += max(0, int(usage.get("cached_tokens", 0) or 0))
            self.completion_tokens += max(0, int(usage.get("completion_tokens", 0) or 0))
            self.reasoning_tokens += max(0, int(usage.get("reasoning_tokens", 0) or 0))

    def record_tool(self, tool_name: str, move_s: float) -> None:
        self.tool_counts[tool_name] = self.tool_counts.get(tool_name, 0) + 1
        self.motion_total_s = round(self.motion_total_s + max(0.0, float(move_s)), 2)

    def to_dict(self) -> dict[str, Any]:
        cache_hit_pct = (
            round(self.cached_tokens / self.prompt_tokens * 100.0, 1) if self.prompt_tokens > 0 else 0.0
        )
        return {
            "llm_calls": self.llm_calls,
            "llm_avg_ms": round(self.llm_total_ms / self.llm_calls, 1) if self.llm_calls else 0.0,
            "motion_total_s": self.motion_total_s,
            "guardrail_blocks": self.guardrail_blocks,
            "verify_rejects": self.verify_rejects,
            "token_usage": {
                "prompt_tokens": self.prompt_tokens,
                "cached_tokens": self.cached_tokens,
                "completion_tokens": self.completion_tokens,
                "reasoning_tokens": self.reasoning_tokens,
                "total_tokens": self.prompt_tokens + self.completion_tokens,
                "cache_hit_pct": cache_hit_pct,
            },
            "tool_counts": dict(self.tool_counts),
        }
