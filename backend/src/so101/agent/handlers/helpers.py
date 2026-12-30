"""工具处理器共享几何、尺寸融合、长轴找角与门面解析辅助函数。"""
from __future__ import annotations

import math
import re
from typing import Any

from so101 import kinematics
from so101.agent.context import SessionContext
from so101.domain.vision import (
    correct_ray_height_parallax,
    estimate_object_footprint_mm,
    norm_pixel_to_robot_xyz,
)
from so101.motion.trajectory import reachable_grasp_roll


def _dp():
    """延迟解析 dispatch 门面模块，确保单测对 so101.agent.dispatch.* 的 monkeypatch 透明生效。"""
    import so101.agent.dispatch as _facade

    return _facade


def _holding_live(ctx: SessionContext, curr_ticks: dict[int, int]) -> bool:
    curr_g_tick = curr_ticks.get(6, kinematics.gripper_open_tick())
    return bool(ctx.last_holding or (ctx.close_commanded and kinematics.is_gripper_holding(curr_g_tick)))


_COVER_OR_STACK_RE = re.compile(r"盖|罩|扣|叠|堆|摞|cover|stack", re.IGNORECASE)
_CONTAINER_INSTR_RE = re.compile(
    r"杯|盒|桶|碗|框|篮|盘|碟|槽|袋|罐|cup|box|bin|mug|bowl|basket|plate|tray|jar|container",
    re.IGNORECASE,
)
_WALLED_CONTAINER_RE = re.compile(
    r"杯|盒|桶|碗|框|篮|槽|罐|cup|box|bin|mug|bowl|basket|jar|container",
    re.IGNORECASE,
)
_OPEN_CONTAINER_DROP_RE = re.compile(
    r"杯|盒|桶|碗|框|篮|盘|碟|槽|袋|罐|cup|box|bin|mug|bowl|basket|plate|tray|jar|container|drop",
    re.IGNORECASE,
)


def _workspace_reach_error(
    x_mm: float,
    y_mm: float,
    z_mm: float | None = None,
    *,
    margin_mm: float = 10.0,
) -> str | None:
    """检查手眼换算出的桌面坐标是否超出机械臂三维球形可达包络，避免静默截断造成假到位。"""
    ok_env, env_msg = kinematics.check_spherical_reach(x_mm, y_mm, z_mm, margin_mm=margin_mm)
    if not ok_env:
        return (
            f"换算后的桌面坐标超出机械臂物理三维球形工作区（{env_msg}）；"
            "若读取了高容器/物体顶部口沿，请改读底部与桌面接触处中心，否则说明物体过远无法触及。"
        )
    return None


def _refine_container_place_xy_from_3d(
    dx: float,
    dy: float,
    depth_rim_meta: dict[str, Any] | None,
    calib: dict[str, Any] | None,
    *,
    is_container_target: bool,
) -> tuple[float, float, dict[str, Any] | None]:
    """用 D405 实测 3D 容器口沿中心校准 2D 视差投放点，消除斜视或视野边缘裁切导致的落到容器近边/外侧偏差。"""
    if not is_container_target or not isinstance(depth_rim_meta, dict):
        return dx, dy, None
    if not (depth_rim_meta.get("reliable") and depth_rim_meta.get("is_elevated")):
        return dx, dy, None
    if float(depth_rim_meta.get("valid_ratio", 0.0) or 0.0) < 0.45:
        return dx, dy, None
    rim_c = depth_rim_meta.get("rim_center_xy_mm")
    rim_span = depth_rim_meta.get("rim_span_xy_mm")
    if not (isinstance(rim_c, (list, tuple)) and len(rim_c) == 2 and isinstance(rim_span, (list, tuple)) and len(rim_span) == 2):
        return dx, dy, None

    cx, cy = float(rim_c[0]), float(rim_c[1])
    sx, sy = float(rim_span[0]), float(rim_span[1])
    if max(sx, sy) > 220.0:
        return dx, dy, None

    cand_x: float | None = None
    cand_y: float | None = None
    mode = ""

    rim_encloses_seed = bool(depth_rim_meta.get("rim_encloses_seed", True))
    aspect_ok = (min(sx, sy) / max(sx, sy, 1.0)) >= 0.35

    if sx >= 48.0 and sy >= 48.0 and rim_encloses_seed and aspect_ok:
        # 完整识别容器两侧口沿且像素空间包围查询中心：直接使用 3D 点云实测口沿几何中心（避开 2D 斜视内偏 20~44mm），
        # 同时防止紧邻两容器隔墙条带（如 44×123mm 单壁或未包围查询点的邻筐壁）把落点跨墙拉偏到错误容器。
        if math.hypot(cx - dx, cy - dy) <= 65.0:
            cand_x, cand_y = cx, cy
            mode = "rim_center_3d"
    else:
        # 画面边缘裁切导致仅拍到近侧单壁：当且仅当 ROI 触及外侧画幅边界且单壁紧贴视差落点（<=22mm）时，
        # 沿远离相机方向推入容器内部半宽，彻底避免直接丢在近侧框沿上。
        clipped_raw = depth_rim_meta.get("clipped_edges") or []
        clipped = {str(e) for e in clipped_raw}
        if clipped:
            cam_x, cam_y = 200.0, 0.0
            if isinstance(calib, dict) and isinstance(calib.get("scan_ticks"), dict) and len(calib["scan_ticks"]) >= 5:
                try:
                    from so101.domain.vision import estimate_scan_camera_pos_mm
                    from so101.kinematics.fk import wrist_camera_pos_mm

                    st = {int(k): int(v) for k, v in calib["scan_ticks"].items()}
                    cam_x, cam_y, _ = estimate_scan_camera_pos_mm(calib, wrist_camera_pos_mm(st))
                except Exception:
                    pass
            if sy < 42.0 and sx >= 50.0 and ("left" in clipped or "right" in clipped):
                if abs(cy - dy) <= 22.0 and abs(cx - dx) <= 35.0:
                    out_y = -1.0 if cy < cam_y else 1.0
                    inward_shift = min(38.0, max(28.0, sx * 0.40))
                    cand_x, cand_y = cx, cy + out_y * inward_shift
                    mode = "border_wall_offset_y"
            elif sx < 42.0 and sy >= 50.0 and ("top" in clipped or "bottom" in clipped):
                if abs(cx - dx) <= 22.0 and abs(cy - dy) <= 35.0:
                    out_x = 1.0 if cx >= cam_x else -1.0
                    inward_shift = min(38.0, max(28.0, sy * 0.40))
                    cand_x, cand_y = cx + out_x * inward_shift, cy
                    mode = "border_wall_offset_x"

    if cand_x is None or cand_y is None:
        return dx, dy, None

    # 可达性兜底：若目标中心逼近三维球形包络外沿，则沿 (dx, dy)->(cand_x, cand_y) 连线按比例回拉至安全可达点
    chosen_x, chosen_y = None, None
    for alpha in (1.0, 0.75, 0.5, 0.25):
        tx = dx + (cand_x - dx) * alpha
        ty = dy + (cand_y - dy) * alpha
        if _workspace_reach_error(tx, ty) is None:
            chosen_x, chosen_y = round(tx, 1), round(ty, 1)
            break
    if chosen_x is None or chosen_y is None:
        return dx, dy, None

    shift_x = round(chosen_x - dx, 1)
    shift_y = round(chosen_y - dy, 1)
    if math.hypot(shift_x, shift_y) < 1.5:
        return dx, dy, None
    return chosen_x, chosen_y, {
        "mode": mode,
        "raw_dst_xy_mm": [round(dx, 1), round(dy, 1)],
        "center_xy_mm": [chosen_x, chosen_y],
        "shift_mm": [shift_x, shift_y],
    }


def _is_depth_height_plausible(
    d_h: float,
    footprint_meta: dict[str, float] | None,
    vlm_h: float | None,
) -> bool:
    """结合 2D 单应脚印跨度与 VLM 估值过滤极端异常深度物高（如夹爪/杯沿/噪点导致的 50~134mm 或 19mm 误报）。"""
    if d_h < 4.0 or d_h > 165.0:
        return False
    # 独立校验 VLM 估算物高上限：斜放扁平长物（如笔）的轴对齐单应脚印 fp_long 很大，
    # 不能因为存在 footprint_meta 就跳过 vlm_h 防护而放行 10mm->52mm 的悬浮深度尖刺
    if vlm_h is not None and float(vlm_h) >= 4.0:
        if d_h > float(vlm_h) * 2.15 + 22.0:
            return False
    if footprint_meta is not None:
        fp_long = float(footprint_meta.get("long_mm", 0.0))
        fp_short = float(footprint_meta.get("short_mm", 0.0))
        if fp_long > 5.0 and d_h > fp_long * 1.65 + 14.0 and (vlm_h is None or d_h > float(vlm_h) * 1.55 + 14.0):
            return False
        if fp_short >= 35.0 and vlm_h is not None and float(vlm_h) >= 45.0:
            if d_h < fp_short * 0.55 and d_h < float(vlm_h) * 0.45:
                return False
    return True


def _fuse_homography_object_size(
    calib: dict[str, Any] | None,
    u_norm: float,
    v_norm: float,
    args: dict[str, Any],
    obj_w: float,
    obj_h_opt: float | None,
    *,
    preserve_local_width: bool = False,
) -> tuple[float, float | None, dict[str, float] | None]:
    """用标定单应矩阵实测的物体像素跨度 (span_u, span_v) 校准 VLM 估算的物理宽高，避免任意未知物体被估大擦顶。

    当 `preserve_local_width=True`（如斜放细长物或头重脚轻物体的偏心局部抓点）时，仅保留「防估大压顶」截断，
    禁止用轴对齐外接框短边反向把细长物/局部抓点宽度拉胖。
    """
    fp = estimate_object_footprint_mm(
        calib, u_norm, v_norm, args.get("span_u"), args.get("span_v")
    )
    if fp is None:
        return obj_w, obj_h_opt, None
    meas_short = float(fp["short_mm"])
    meas_long = float(fp["long_mm"])
    fused_w = float(obj_w)
    if fused_w > meas_short * 1.40 + 6.0 or (not preserve_local_width and fused_w < meas_short * 0.45):
        fused_w = round(max(6.0, min(90.0, meas_short)), 1)
    fused_h = obj_h_opt
    if fused_h is not None and fused_h > meas_long * 1.55 + 8.0:
        fused_h = round(max(6.0, min(140.0, meas_long * 1.30 + 4.0)), 1)
    return fused_w, fused_h, fp


def _extract_place_axis_uv(args: dict[str, Any]) -> tuple[float, float, float, float] | None:
    keys = ("place_axis_u1", "place_axis_v1", "place_axis_u2", "place_axis_v2")
    if all(args.get(k) is not None for k in keys):
        return (
            round(float(args["place_axis_u1"]), 1),
            round(float(args["place_axis_v1"]), 1),
            round(float(args["place_axis_u2"]), 1),
            round(float(args["place_axis_v2"]), 1),
        )
    return None


def _is_off_center_grasp(
    args: dict[str, Any],
    calib: dict[str, Any] | None,
    tx: float,
    ty: float,
    center_height_mm: float,
) -> bool:
    """判断本次抓取是否为有意偏离几何中心的平衡/重心抓点（显式标记或抓点偏离长轴中点 >=12mm）。"""
    if bool(args.get("off_center_grasp")):
        return True
    axis_keys = ("axis_u1", "axis_v1", "axis_u2", "axis_v2")
    if calib is None or not all(args.get(k) is not None for k in axis_keys):
        return False
    raw_x1, raw_y1, z1 = norm_pixel_to_robot_xyz(calib, float(args["axis_u1"]), float(args["axis_v1"]))
    raw_x2, raw_y2, z2 = norm_pixel_to_robot_xyz(calib, float(args["axis_u2"]), float(args["axis_v2"]))
    x1, y1, _ = correct_ray_height_parallax(calib, raw_x1, raw_y1, z1, object_center_height_mm=center_height_mm)
    x2, y2, _ = correct_ray_height_parallax(calib, raw_x2, raw_y2, z2, object_center_height_mm=center_height_mm)
    axis_len = math.hypot(x2 - x1, y2 - y1)
    if axis_len < 30.0:
        return False
    mid_x, mid_y = 0.5 * (x1 + x2), 0.5 * (y1 + y2)
    return math.hypot(tx - mid_x, ty - mid_y) >= 12.0


DEFAULT_GRASP_ROLL_DEG = 0.0


def resolve_default_grasp_roll(
    ctx: SessionContext,
    args: dict[str, Any],
    curr_ticks: dict[int, int],
) -> float:
    """解析安全可达的默认 5 轴腕翻角：显式参数 > 标准垂直零位 0°（左定爪、右动爪），并经 J5 限位保护防止拧死。"""
    curr_pose = kinematics.fk_ticks(curr_ticks)
    curr_roll = float(curr_pose.get("roll_deg", DEFAULT_GRASP_ROLL_DEG))
    start_j5 = int(curr_ticks.get(5, kinematics.POSITION_CENTER))

    if args.get("roll_deg") is not None:
        raw_cand = float(args["roll_deg"])
    else:
        raw_cand = DEFAULT_GRASP_ROLL_DEG

    # 校验候选角及等价 ±180°/±360° 水平角是否在 J5 安全行程内，杜绝大跨圈撞死限位
    for delta in (0.0, 180.0, -180.0, 360.0, -360.0):
        cand = raw_cand + delta
        safe = reachable_grasp_roll(start_j5, cand)
        if safe is not None:
            return round(float(safe), 1)
    return round(curr_roll, 1)


def _resolve_auto_grasp_roll(
    ctx: SessionContext,
    args: dict[str, Any],
    *,
    target_x_mm: float,
    target_y_mm: float,
    target_z_mm: float,
    center_height_mm: float,
    curr_ticks: dict[int, int],
    object_width_mm: float | None = None,
    grasp_z_mm: float | None = None,
    scan_3d_meta: dict[str, Any] | None = None,
    off_center_grasp: bool = False,
) -> tuple[float, dict[str, Any] | None]:
    """根据扫描位 3D 旋转外接矩形（优先）或 VLM 提供的长轴端点 axis_u1..v2，自动求解沿物体短边抓取的腕角 roll_deg。

    - 只要 3D 点云存在清晰短边（长宽比 >= 1.24 或旋转短边较最宽对角线收窄 >= 8.5mm 且 >= 15%），
      即使 VLM 未手填 axis_u1..v2，也能在起飞前直接转腕对准短边（圆球各向跨度一致则保持 0° 不乱转）；
    - 对于靠近工作区外沿的目标，自动比较 180° 等效翻转角的可达性，必要时改向内退让防下探报 unreachable。
    """
    base_roll = resolve_default_grasp_roll(ctx, args, curr_ticks)
    if ctx.handeye_calib is None:
        return base_roll, None

    axis_keys = ("axis_u1", "axis_v1", "axis_u2", "axis_v2")
    has_vlm_axis = all(args.get(k) is not None for k in axis_keys)

    # 评估扫描位 3D 旋转外接框是否给出可靠短边主轴
    scan_axis_xy: tuple[float, float] | None = None
    scan_axis_strong = False
    if isinstance(scan_3d_meta, dict) and scan_3d_meta.get("reliable"):
        maj = scan_3d_meta.get("major_axis_xy")
        sw = float(scan_3d_meta.get("width_mm", 0.0) or 0.0)
        sl = float(scan_3d_meta.get("length_mm", 0.0) or 0.0)
        smax = float(scan_3d_meta.get("max_span_mm", sl) or sl)
        fg_n = int(scan_3d_meta.get("fg_points", 0) or 0)
        if (
            isinstance(maj, (list, tuple))
            and len(maj) == 2
            and fg_n >= 80
            and 6.0 <= sw <= 72.0
            and sl >= 24.0
        ):
            el_s = sl / max(1.0, sw)
            saving_s = smax - sw
            has_short_side = (el_s >= 1.24 and (sl - sw) >= 6.0) or (
                el_s >= 1.12 and (sl - sw) >= 5.0 and saving_s >= 8.5 and sw <= smax * 0.85
            )
            if has_short_side:
                scan_axis_xy = (float(maj[0]) * sl, float(maj[1]) * sl)
                scan_axis_strong = (fg_n >= 150) and (el_s >= 1.35 or saving_s >= 10.0)

    dx_mm: float | None = None
    dy_mm: float | None = None
    axis_source = "vlm"
    if scan_axis_xy is not None and ((not has_vlm_axis) or (scan_axis_strong and not off_center_grasp)):
        dx_mm, dy_mm = scan_axis_xy
        axis_source = "scan_3d_obb"
    elif has_vlm_axis:
        raw_x1, raw_y1, z1 = norm_pixel_to_robot_xyz(ctx.handeye_calib, float(args["axis_u1"]), float(args["axis_v1"]))
        raw_x2, raw_y2, z2 = norm_pixel_to_robot_xyz(ctx.handeye_calib, float(args["axis_u2"]), float(args["axis_v2"]))
        x1, y1, _ = correct_ray_height_parallax(
            ctx.handeye_calib, raw_x1, raw_y1, z1, object_center_height_mm=center_height_mm
        )
        x2, y2, _ = correct_ray_height_parallax(
            ctx.handeye_calib, raw_x2, raw_y2, z2, object_center_height_mm=center_height_mm
        )
        dx_mm, dy_mm = x2 - x1, y2 - y1
    else:
        return base_roll, None

    solved_roll, rotated, axis_len = kinematics.solve_perpendicular_roll_deg(
        target_x_mm,
        target_y_mm,
        target_z_mm,
        dx_mm,
        dy_mm,
        pitch_deg=90.0,
        preferred_roll_deg=base_roll,
        seed_ticks=curr_ticks,
        deadband_deg=8.0 if axis_source == "scan_3d_obb" else 12.0,
    )
    inward_flipped = False
    if object_width_mm is not None and grasp_z_mm is not None and axis_len >= 20.0:
        try:
            from so101.motion.cartesian_primitives import compute_fixed_jaw_clearance_mm, effective_open_span_mm
            from so101.motion.trajectory import clamp_joint_tick_to_limits, wrist_path_crosses_gap, wrist_tick_ranges

            alt_roll = round(solved_roll + 180.0 if solved_roll <= 0.0 else solved_roll - 180.0, 1)
            alt_tick = kinematics.joint_deg_to_tick(5, alt_roll)
            clamped_alt = clamp_joint_tick_to_limits(5, alt_tick)
            w_ranges = wrist_tick_ranges()
            start_j5 = int(curr_ticks.get(5, kinematics.joint_deg_to_tick(5, 0.0)))
            alt_safe = (
                abs(alt_roll) <= 148.0
                and abs(clamped_alt - alt_tick) <= 6
                and (len(w_ranges) < 2 or not wrist_path_crosses_gap(start_j5, alt_tick, w_ranges))
            )
            if alt_safe:
                clr = compute_fixed_jaw_clearance_mm(float(object_width_mm), effective_open_span_mm())
                c1x, c1y, _ = kinematics.compensate_single_jaw_xy(
                    target_x_mm, target_y_mm, target_z_mm,
                    object_width_mm=float(object_width_mm), pitch_deg=90.0, roll_deg=solved_roll,
                    seed_ticks=curr_ticks, clearance_mm=clr,
                )
                c2x, c2y, _ = kinematics.compensate_single_jaw_xy(
                    target_x_mm, target_y_mm, target_z_mm,
                    object_width_mm=float(object_width_mm), pitch_deg=90.0, roll_deg=alt_roll,
                    seed_ticks=curr_ticks, clearance_mm=clr,
                )
                r1 = math.hypot(c1x, c1y)
                r2 = math.hypot(c2x, c2y)
                sol1, err1, _ = kinematics.solve_ik_flexible_pitch(
                    c1x, c1y, float(grasp_z_mm), preferred_pitch_deg=84.0, roll_deg=solved_roll, seed_ticks=curr_ticks
                )
                ok1 = sol1 is not None and err1 <= 4.0
                if (not ok1) or (r1 >= 335.0 and r2 <= r1 - 15.0):
                    sol2, err2, _ = kinematics.solve_ik_flexible_pitch(
                        c2x, c2y, float(grasp_z_mm), preferred_pitch_deg=84.0, roll_deg=alt_roll, seed_ticks=curr_ticks
                    )
                    ok2 = sol2 is not None and err2 <= 4.0
                    if ok2 and ((not ok1) or r2 <= r1 - 15.0):
                        solved_roll = alt_roll
                        rotated = abs(solved_roll - base_roll) >= 8.0
                        inward_flipped = True
        except Exception:
            pass
    meta: dict[str, Any] = {
        "roll_deg": solved_roll,
        "rotated": rotated,
        "source": axis_source,
        "axis_len_mm": axis_len,
        "axis_dx_mm": round(dx_mm, 1),
        "axis_dy_mm": round(dy_mm, 1),
    }
    if inward_flipped:
        meta["inward_flipped"] = True
    return solved_roll, meta


def _record_held_axis_from_grasp(
    ctx: SessionContext,
    grasp_ticks: dict[int, int],
    *,
    hover_ref_meta: dict[str, Any] | None = None,
) -> None:
    """在抓取成功确认后记录手持长条物体的长度与腕部系内真实偏角，供放置时对齐容器长边。"""
    axis_xy = ctx.pending_pick_axis_world_xy
    axis_len = ctx.pending_pick_length_mm
    if (axis_xy is None or not axis_len or axis_len < 25.0) and isinstance(hover_ref_meta, dict):
        el = float(hover_ref_meta.get("elongation", 0.0) or 0.0)
        hl = float(hover_ref_meta.get("length_mm", 0.0) or 0.0)
        maj = hover_ref_meta.get("major_axis_xy")
        if el >= 1.55 and hl >= 35.0 and isinstance(maj, (list, tuple)) and len(maj) == 2:
            axis_xy = (float(maj[0]) * hl, float(maj[1]) * hl)
            axis_len = hl
    if axis_xy is not None and axis_len is not None and float(axis_len) >= 25.0:
        ctx.held_axis_skew_deg = kinematics.compute_held_axis_skew_deg(grasp_ticks, axis_xy[0], axis_xy[1])
        ctx.held_object_length_mm = round(float(axis_len), 1)
        ctx.held_axis_known = True
    else:
        ctx.held_axis_skew_deg = 0.0
        ctx.held_object_length_mm = None
        ctx.held_axis_known = False


def _resolve_auto_place_roll(
    ctx: SessionContext,
    args: dict[str, Any],
    *,
    place_x_mm: float,
    place_y_mm: float,
    place_z_mm: float,
    place_target_height_mm: float,
    curr_ticks: dict[int, int],
) -> tuple[float | None, float, dict[str, Any] | None]:
    """当手持长条物体且提供了目标容器长轴 `place_axis_u1..v2` 时，自动解算对齐放置腕角与杆端倾斜下垂量。"""
    if args.get("roll_deg") is not None:
        return round(float(args["roll_deg"]), 1), 0.0, None
    place_axis = _extract_place_axis_uv(args) or ctx.saved_place_axis_uv
    if place_axis is None or ctx.handeye_calib is None:
        return None, 0.0, None
    eff_w = float(ctx.held_object_width_mm or 25.0)
    held_len = float(ctx.held_object_length_mm or 0.0)
    if not ctx.held_axis_known and held_len < max(1.7 * eff_w, 35.0):
        return None, 0.0, None

    u1, v1, u2, v2 = place_axis
    raw_x1, raw_y1, z1 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u1, v1)
    raw_x2, raw_y2, z2 = norm_pixel_to_robot_xyz(ctx.handeye_calib, u2, v2)
    x1, y1, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_x1, raw_y1, z1, object_center_height_mm=place_target_height_mm
    )
    x2, y2, _ = correct_ray_height_parallax(
        ctx.handeye_calib, raw_x2, raw_y2, z2, object_center_height_mm=place_target_height_mm
    )
    curr_pose = kinematics.fk_ticks(curr_ticks)
    start_j5 = int(curr_ticks.get(5, kinematics.POSITION_CENTER))
    solved_roll, rotated, target_axis_len, tip_drop = kinematics.solve_aligned_place_roll_deg(
        place_x_mm,
        place_y_mm,
        place_z_mm,
        x2 - x1,
        y2 - y1,
        held_axis_skew_deg=ctx.held_axis_skew_deg,
        held_length_mm=held_len,
        pitch_deg=90.0,
        current_roll_deg=float(curr_pose["roll_deg"]),
        seed_ticks=curr_ticks,
        roll_validator=lambda cand: reachable_grasp_roll(start_j5, cand),
    )
    return solved_roll, tip_drop, {
        "roll_deg": solved_roll,
        "rotated": rotated,
        "place_axis_len_mm": target_axis_len,
        "shaft_tip_drop_mm": tip_drop,
        "held_axis_skew_deg": ctx.held_axis_skew_deg,
    }
