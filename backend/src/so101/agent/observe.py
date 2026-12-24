"""Agent 观测层：新鲜帧采集、网格叠加、上下文状态与进度提示组装。"""
from __future__ import annotations

import base64
import json
import logging
from dataclasses import dataclass
from typing import Any

from so101 import kinematics
from so101.agent.prompts import format_step_history
from so101.domain.handeye import eval_table_z
from so101.domain.vision import compress_vlm_image, draw_vlm_coordinate_grid
from so101.hardware.camera_hub import camera_hub

logger = logging.getLogger(__name__)


def _placeholder_jpeg() -> bytes:
    return (
        b"\xff\xd8\xff\xe0\x00\x10JFIF\x00\x01\x01\x01\x00H\x00H\x00\x00\xff\xdb"
        b"\x00C\x00\x08\x06\x06\x07\x06\x05\x08\x07\x07\x07\t\t\x08\n\x0c\x14\r\x0c"
        b"\x0b\x0b\x0c\x19\x12\x13\x0f\x14\x1d\x1a\x1f\x1e\x1d\x1a\x1c\x1c $.' \",#\x1c\x1c"
        b"(7),01444\x1f'9=82<.342\xff\xc0\x00\x0b\x08\x00\x01\x00\x01\x01\x01\x11\x00"
        b"\xff\xc4\x00\x1f\x00\x00\x01\x05\x01\x01\x01\x01\x01\x01\x00\x00\x00\x00\x00\x00"
        b"\x00\x00\x01\x02\x03\x04\x05\x06\x07\x08\t\n\x0b\xff\xda\x00\x08\x01\x01\x00\x00"
        b"?\x00\xbf\x00\xff\xd9"
    )


def capture_fresh_frame(
    device: str | None = None,
    after_seq: int = 0,
    timeout_s: float = 3.0,
    max_age_s: float = 1.5,
    allow_placeholder: bool = False,
) -> bytes:
    """取一帧严格新鲜图像（拒绝超时旧帧；Dry-Run 相机不可用时允许回退占位图）。"""
    try:
        return camera_hub.capture_fresh_jpeg(
            device=device,
            after_seq=after_seq,
            timeout_s=timeout_s,
            max_age_s=max_age_s,
        )
    except Exception as exc:
        if allow_placeholder:
            logger.warning("Dry-Run 模式下相机不可用 (%s)，使用占位图", exc)
            return _placeholder_jpeg()
        raise RuntimeError(f"相机采集失败，已安全中止（避免盲目动作）: {exc}") from exc


@dataclass
class ObservationFrame:
    curr_ticks: dict[int, int]
    curr_pose: dict[str, Any]
    holding_est: bool
    img_primary: bytes
    img_secondary: bytes | None
    content: list[dict[str, Any]]
    seq_primary: int
    seq_secondary: int
    raw_primary: bytes = b""



def is_hover_3d_xy_aligned(hover_3d_refinement: dict[str, Any] | None) -> bool:
    """判断悬停 3D 实测中心与扫描目标是否一致（<=16mm 且未抑制贴边）；大偏差时不可隐藏红线或误称已锁定。"""
    if not isinstance(hover_3d_refinement, dict) or not hover_3d_refinement.get("reliable"):
        return False
    if hover_3d_refinement.get("edge_servo_suppressed_reason") is not None:
        return False
    return float(hover_3d_refinement.get("delta_norm_mm", 0.0) or 0.0) <= 16.0


def format_depth_context_note(
    *,
    scene_3d_summary: list[dict[str, Any]] | None = None,
    hover_3d_refinement: dict[str, Any] | None = None,
    depth_delta_check: dict[str, Any] | None = None,
) -> str:
    """将 D405 双目深度实测结果压缩为简短中文观测块供 VLM 决策参考（无深度数据时返回空串）。"""
    lines: list[str] = []
    if scene_3d_summary:
        parts = [
            f"(X≈{float(b['x_mm']):.0f},Y≈{float(b['y_mm']):.0f}) 高≈{float(b['height_mm']):.0f}mm 跨度≈{float(b['span_mm']):.0f}mm"
            for b in scene_3d_summary[:5]
        ]
        lines.append("- 【D405 扫描位 3D 场景实测】桌面主要物体：" + "；".join(parts) + "（优先参考此实测高度估算物高与杯口高度）。")
    if isinstance(hover_3d_refinement, dict) and hover_3d_refinement.get("reliable"):
        h_mm = float(hover_3d_refinement.get("height_mm", 0.0))
        w_mm = float(hover_3d_refinement.get("width_mm", 0.0))
        d_mm = float(hover_3d_refinement.get("delta_norm_mm", 0.0))
        roll_rec = hover_3d_refinement.get("recommended_roll_deg")
        roll_txt = f"、自动主轴 roll={float(roll_rec):.0f}°" if roll_rec is not None else ""
        hollow_txt = "（检测到开口容器特征）" if hover_3d_refinement.get("is_hollow_container") else ""
        if is_hover_3d_xy_aligned(hover_3d_refinement):
            lines.append(
                f"- 【D405 悬停 3D 精对准已锁定】实测高≈{h_mm:.0f}mm、宽≈{w_mm:.0f}mm、中心纠偏={d_mm:.1f}mm{roll_txt}{hollow_txt}；"
                f"下探时后端将自动应用 3D 精对准，请直接调用 `descend_and_pick(object_height_mm={h_mm:.0f})`，无需多余 `move_relative` 微调。"
            )
        else:
            lines.append(
                f"- 【D405 悬停 3D 偏差预警】实测高≈{h_mm:.0f}mm、宽≈{w_mm:.0f}mm，但悬停实体相对扫描初点偏离 {d_mm:.1f}mm（弯曲物中空落空或偏移），后端未强行平移中心；"
                f"请务必对照实时画面红色定爪禁区线（u=520）核验：若物体实体压在红线附近或红线左侧，先向画面左侧调用 `move_relative` 退让，确认实体完整落在红线右侧后再下探！"
            )
    if isinstance(depth_delta_check, dict) and depth_delta_check.get("reliable"):
        b_h = float(depth_delta_check.get("before_h90_mm", 0.0))
        a_h = float(depth_delta_check.get("after_h90_mm", 0.0))
        if depth_delta_check.get("confirmed_removed"):
            lines.append(f"- 【D405 3D 差分复核】原抓取区物体已确认移走（顶高 {b_h:.0f}mm -> {a_h:.0f}mm）。")
        elif a_h >= 15.0:
            lines.append(f"- 【D405 3D 差分复核】原抓取区仍检测到物体残留（顶高 {b_h:.0f}mm -> {a_h:.0f}mm），若上次抓空请重新对准抓取。")
    return "\n".join(lines)


def build_observation_text(
    *,
    step_idx: int,
    instruction: str,
    curr_ticks: dict[int, int],
    curr_pose: dict[str, Any],
    holding_est: bool,
    at_scan_pose: bool,
    held_object_width_mm: float | None,
    surface_z_mm: float | None,
    table_plane: list[float] | None,
    is_place_task: bool,
    placed_ok: bool,
    ever_held: bool,
    wants_home: bool,
    at_home_after_task: bool,
    grasp_z: float,
    max_motion_s: float,
    motion_used: float,
    recent_steps: list[dict[str, Any]],
    last_motion_alert: str,
    has_initial_empty_scan: bool = False,
    saved_place_uv: tuple[float, float] | None = None,
    depth_context_note: str = "",
    hover_edge_confirmed: bool = False,
    reusing_cached_scan: bool = False,
) -> str:
    """组装发给 VLM 的结构化文本观测上下文（可在 Planner 激活子任务后零耗时重建首帧语义）。"""
    curr_joints = kinematics.joints_deg_from_ticks(curr_ticks)
    hover_overhead = (not at_scan_pose) and (not reusing_cached_scan) and (not holding_est) and float(curr_pose["pitch_deg"]) >= 68.0
    local_table_z = (
        round(eval_table_z(table_plane, curr_pose["x_mm"], curr_pose["y_mm"], surface_z_mm), 1)
        if surface_z_mm is not None
        else None
    )
    holding_banner = (
        f"- [注意] 当前夹爪正稳稳持物（holding=true，估计物宽≈{held_object_width_mm or kinematics.estimate_jaw_opening_mm(curr_ticks.get(6, 0)):.0f}mm），"
        "严禁在空中张爪或调用 hover_pixel/pick_pixel！若要稳稳放回桌面，请直接调用 `place_here(place_height_mm=...)`。\n"
        if holding_est
        else ""
    )
    pitch_now = float(curr_pose.get("pitch_deg", 90.0))
    roll_now = float(curr_pose.get("roll_deg", 0.0))
    pan_now = float(curr_joints.get("shoulder_pan", 0.0))
    tilt_note = (
        f"当前悬停倾角 pitch={pitch_now:.0f}° 略前倾，正下方物体在画面中自然偏下（v≈520..660 均属已对准），切勿对照 v=500 盲目 backward；"
        if pitch_now < 85.0
        else ""
    )
    rotated_dir_note = ""
    hover_left_dir = "left"
    hover_right_dir = "right"
    if hover_overhead:
        dirs = kinematics.hover_image_directions(curr_ticks)
        hover_left_dir = dirs["left"]
        hover_right_dir = dirs["right"]
        if abs(roll_now) > 15.0 or abs(pan_now) > 15.0:
            rotated_dir_note = (
                f"当前底座偏航 pan={pan_now:.0f}° / 腕翻 roll={roll_now:.0f}°（画面坐标系随腕部同步旋转），"
                f"如确需微调请严格按实时映射：目标在画面偏上→{dirs['up']}、偏下→{dirs['down']}、偏左→{dirs['left']}、偏右→{dirs['right']}；"
            )
    if hover_overhead and hover_edge_confirmed:
        hover_guide_desc = (
            f"正上方悬停俯拍（后端 3D/视觉已实测锁定固定爪安全外缘与对中退让，宽大物体左缘视觉上贴近中线属正常，**禁止多余 move_relative 微调（左移过头会把物体推出动爪）**，请直接调用 descend_and_pick！{tilt_note}）"
        )
    else:
        hover_guide_desc = (
            f"正上方悬停俯拍（hover_pixel 已内置 3D 视差、长轴垂直对角与单动爪左侧退让，**物体位于 u≈550..690（红色虚线右侧）属完全居中，严禁右移拉回 u=500**！{tilt_note}{rotated_dir_note}"
            f"**【固定爪防撞红线】画面中 u=520 红色虚线及其左侧为左侧固定爪下探撞击禁区**：若目标主体中心压在红线附近或红线左侧（u≤540），必须让机械臂向画面左侧退让——调用 move_relative(direction='{hover_left_dir}', distance_mm=15..20)（**严禁调用 '{hover_right_dir}'，机械臂向右移会让固定爪直接撞进物体！**）；若目标已在红线右侧（u≥550）且未偏出绿线前后，直接调用 descend_and_pick 不要多余微调）"
        )
    view_mode_desc = (
        "标定扫描位（已就位，无需重复调用 scan_tabletop；直接读取物体/目的地网格坐标 u,v 调用 hover_pixel / place_pixel）"
        if at_scan_pose
        else (
            "已复用初始空爪全景扫描图（机械臂正停在上一投放点上方，无需调用 scan_tabletop 回扫描位；请直接从附带的【初始空爪扫描位全景图】读取当前阶段目标的 (u, v) 与目的地 (place_u, place_v)，直接调用 hover_pixel 飞往下一目标正上方）"
            if reusing_cached_scan
            else (
                "持物悬空视角（当前已抓稳物体，严禁再次下抓或调用 scan_tabletop；请对照初始空爪扫描图直接调用 place_pixel，或调用 place_here 轻放）"
                if holding_est
                else (
                    hover_guide_desc
                    if hover_overhead
                    else "非扫描位视角（如需重新从全局读取像素坐标，先调用 scan_tabletop）"
                )
            )
        )
    )
    if is_place_task:
        if placed_ok and ever_held and not holding_est:
            if wants_home and not at_home_after_task:
                progress_line = "- 【当前任务进度】[已完成] 抓取与放置已完成（placed=true），只差最后一步：请调用 `go_home()` 回到初始位置，随后立即调用 `done(success=true)` 结束。\n"
            else:
                progress_line = (
                    "- 【当前任务进度】[已完成] 抓取与放置均已完成（ever_held=true, placed=true）！"
                    "若画面已确认目标到位，请**立即调用 `done(success=true)` 结束任务**；若视野受限不确定落点，最多调用 1 次 `scan_tabletop` 复核后立刻调用 `done(success=true)`。\n"
                )
        elif holding_est:
            if saved_place_uv is not None:
                progress_line = (
                    f"- 【当前任务进度】[阶段 1/2 已完成] 已抓起物体（holding=true）-> 空爪扫描位已预记录放置目的地 `(u={saved_place_uv[0]}, v={saved_place_uv[1]})`，"
                    "请直接调用 `place_pixel(u, v, place_height_mm=...)`（严禁持物调用 `scan_tabletop` 避免手中物体遮挡镜头）！\n"
                )
            elif has_initial_empty_scan:
                progress_line = (
                    "- 【当前任务进度】[阶段 1/2 已完成] 已抓起物体（holding=true）-> 请直接对照上下文保留的**第 1 步空爪无遮挡扫描图**读取容器/目标精确 `(u, v)` 并调用 `place_pixel`（严禁持物调用 `scan_tabletop`，手中物体会遮挡腕部镜头导致偏位）！\n"
                )
            else:
                progress_line = "- 【当前任务进度】[阶段 1/2 已完成] 已抓起物体（holding=true）-> 请执行阶段 2/2 放置（`place_pixel` 或 `place_here`）。\n"
        else:
            progress_line = "- 【当前任务进度】[进行中] 阶段 1/2 尚未抓起物体（holding=false）-> 必须先夹起并确认 `holding=true`，严禁空爪调用放置工具。\n"
    else:
        if holding_est and curr_pose["z_mm"] >= grasp_z + 25.0:
            if wants_home and not at_home_after_task:
                progress_line = "- 【当前任务进度】[已完成] 已抓起并抬离桌面（holding=true），请调用 `go_home()` 后再调用 `done(success=true)`。\n"
            else:
                progress_line = "- 【当前任务进度】[已完成] 目标已稳稳抓起并抬离桌面（holding=true），确认画面无误后请**立即调用 `done(success=true)` 结束任务**！\n"
        elif holding_est:
            progress_line = "- 【当前任务进度】[已夹持] 已夹住物体（holding=true），请垂直抬升至安全高度后调用 `done(success=true)`。\n"
        else:
            progress_line = "- 【当前任务进度】[进行中] 尚未夹住目标（holding=false），请继续视觉对准并抓取。\n"

    depth_line = f"{depth_context_note.strip()}\n" if depth_context_note and depth_context_note.strip() else ""
    alert_line = f"- {last_motion_alert}\n" if last_motion_alert else ""
    history_text = format_step_history(recent_steps)
    return (
        f"第 {step_idx + 1} 步观测：\n"
        f"【本次执行上下文】\n"
        f"- 用户任务：{instruction}\n"
        f"{progress_line}"
        f"{holding_banner}"
        f"{depth_line}"
        f"- 当前视角状态：{view_mode_desc}\n"
        f"- 已完成步骤（最近 6 步）：\n{history_text}\n"
        f"- 当前指尖位姿：{json.dumps(curr_pose, ensure_ascii=False)}"
        + (f"（当前处桌面高度 Z≈{local_table_z}mm）\n" if local_table_z is not None else "\n")
        + f"- 当前关节角度：{json.dumps(curr_joints, ensure_ascii=False)}\n"
        f"- 夹爪估计持物：{holding_est} (开度 {curr_pose['gripper_pct']}%)\n"
        f"- 剩余运动时间预算：{max(0.0, max_motion_s - motion_used):.1f}s\n"
        f"{alert_line}"
        "请结合带 0..1000 网格的最新画面与历史步骤，调用 1 个最合适的控制工具。"
    )


def build_observation(
    *,
    step_idx: int,
    instruction: str,
    primary_camera: str,
    secondary_camera: str = "",
    last_seq_primary: int,
    last_seq_secondary: int = 0,
    dry_run: bool,
    curr_ticks: dict[int, int],
    at_scan_pose: bool,
    close_commanded: bool,
    held_object_width_mm: float | None,
    surface_z_mm: float | None,
    table_plane: list[float] | None,
    is_place_task: bool,
    placed_ok: bool,
    ever_held: bool,
    wants_home: bool,
    at_home_after_task: bool,
    grasp_z: float,
    max_motion_s: float,
    motion_used: float,
    recent_steps: list[dict[str, Any]],
    last_motion_alert: str,
    has_initial_empty_scan: bool = False,
    saved_place_uv: tuple[float, float] | None = None,
    last_holding: bool = False,
    depth_context_note: str = "",
    hover_edge_confirmed: bool = False,
    reusing_cached_scan: bool = False,
) -> ObservationFrame:
    """采集新鲜观测帧，叠加参考网格与压缩，并组装发给 VLM 的多模态上下文。"""
    raw_primary = capture_fresh_frame(
        device=primary_camera,
        after_seq=last_seq_primary if step_idx > 0 else 0,
        timeout_s=2.5,
        max_age_s=1.5,
        allow_placeholder=dry_run,
    )
    new_seq_primary = camera_hub.current_seq(primary_camera)

    curr_pose = kinematics.fk_ticks(curr_ticks)
    g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    holding_est = close_commanded and (
        kinematics.is_gripper_holding(g_tick)
        or (
            last_holding
            and kinematics.is_gripper_holding(g_tick, load=kinematics.GRIPPER_HOLD_LOAD_THRESHOLD)
        )
    )
    hover_overhead = (not at_scan_pose) and (not reusing_cached_scan) and (not holding_est) and float(curr_pose["pitch_deg"]) >= 68.0
    img_primary = draw_vlm_coordinate_grid(
        raw_primary,
        show_center_cross=False,
        show_horizontal_guide=hover_overhead,
        show_fixed_jaw_danger_line=(hover_overhead and not hover_edge_confirmed),
    )
    b64_primary = base64.b64encode(img_primary).decode("utf-8")

    img_secondary: bytes | None = None
    new_seq_secondary = last_seq_secondary
    state_text = build_observation_text(
        step_idx=step_idx,
        instruction=instruction,
        curr_ticks=curr_ticks,
        curr_pose=curr_pose,
        holding_est=holding_est,
        at_scan_pose=at_scan_pose,
        held_object_width_mm=held_object_width_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        is_place_task=is_place_task,
        placed_ok=placed_ok,
        ever_held=ever_held,
        wants_home=wants_home,
        at_home_after_task=at_home_after_task,
        grasp_z=grasp_z,
        max_motion_s=max_motion_s,
        motion_used=motion_used,
        recent_steps=recent_steps,
        last_motion_alert=last_motion_alert,
        has_initial_empty_scan=has_initial_empty_scan,
        saved_place_uv=saved_place_uv,
        depth_context_note=depth_context_note,
        hover_edge_confirmed=hover_edge_confirmed,
        reusing_cached_scan=reusing_cached_scan,
    )

    content: list[dict[str, Any]] = [
        {"type": "text", "text": state_text},
        {"type": "text", "text": "【腕部相机】"},
        {"type": "image_url", "image_url": {"url": f"data:image/jpeg;base64,{b64_primary}"}},
    ]

    return ObservationFrame(
        curr_ticks=curr_ticks,
        curr_pose=curr_pose,
        holding_est=holding_est,
        img_primary=img_primary,
        img_secondary=img_secondary,
        content=content,
        seq_primary=new_seq_primary,
        seq_secondary=new_seq_secondary,
        raw_primary=raw_primary,
    )
