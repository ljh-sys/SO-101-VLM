"""标定悬停、垂直下探抓取与一步抓取运动原语（hover / descend_and_pick / pick_xy）。"""
from __future__ import annotations

import logging
import math
import time
from typing import Any, Callable

from so101.domain.handeye import eval_table_z
from so101.hardware.servo_bus import ServoBus
from so101.motion.cartesian_primitives import (
    _clamp_xy,
    _compute_grasp_z,
    _fixed_jaw_inward_mm,
    _move_cart_step,
    _moving_pad_span,
    _projected_grasp_gaps,
    _target_on_closing_line,
    compute_fixed_jaw_clearance_mm,
    compute_pre_grasp_tick,
    effective_open_span_mm,
    tick_for_moving_pad_span,
)

logger = logging.getLogger(__name__)


def _cp():
    """延迟解析 calibrated_pick 门面模块，确保单测对门面符号的 monkeypatch 透明生效。"""
    import so101.motion.calibrated_pick as _facade

    return _facade


def _compute_far_hover_ff(tx: float, ty: float, hover_z: float) -> tuple[float, float, float]:
    """远端悬停（r > 240mm）重力下垂前馈补偿：消除 15~19mm 径向欠程与 9~13mm 下垂，避免无积分微调停太远。"""
    r = math.hypot(tx, ty)
    if r <= 240.0:
        return tx, ty, hover_z
    excess_r = r - 240.0
    ff_r = min(8.5, excess_r * 0.16)
    if r > 305.0:
        ff_r *= max(0.0, (328.0 - r) / 23.0)
    ff_z = min(10.0, excess_r * 0.16)
    ff_tx, ff_ty = _clamp_xy(tx + ff_r * (tx / r), ty + ff_r * (ty / r))
    ff_hz = min(_cp().kinematics.Z_MAX_MM, hover_z + ff_z)
    return ff_tx, ff_ty, ff_hz


def execute_hover_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    target_x_mm: float,
    target_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    hover_clearance_mm: float = 95.0,
    object_width_mm: float = 25.0,
    object_height_mm: float | None = None,
    roll_deg: float = 0.0,
    open_gripper: bool = True,
    corridor_obstacle_z_mm: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """安全抬升并垂直悬停于目标 (x, y) 正上方（自动按 SO-101 单动爪结构补偿定爪退让偏置，支持 2.5D 走廊避障）。"""
    abort = abort_fn or (lambda: False)
    obj_x, obj_y = _clamp_xy(target_x_mm, target_y_mm)
    # 球形包络钳制仅用于吸收毫米级目标抖动；若钳制位移过大说明目标本身已超出臂展，
    # 必须立刻按不可达返回并拒绝下发任何运动指令，绝不能"悄悄挪到边界"继续盲动。
    clamp_shift_mm = math.hypot(obj_x - float(target_x_mm), obj_y - float(target_y_mm))
    if clamp_shift_mm > 12.0:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": False,
            "error": (
                f"目标 ({float(target_x_mm):.1f}, {float(target_y_mm):.1f})mm 超出臂展可达范围"
                f"（包络钳制位移 {clamp_shift_mm:.1f}mm），已拒绝运动"
            ),
            "achieved": _cp().kinematics.fk_ticks(dict(curr_ticks)),
            "elapsed_s": 0.0,
        }
    local_z = eval_table_z(table_plane, obj_x, obj_y, surface_z_mm)
    # 物理防撞护栏：按目标自身外径 object_width_mm 留足顶部悬停净空，杜绝低空横扫撞滚目标；
    # 小物体（<=38mm）允许适度降低悬停高度以放大腕部视角，方便精细复核
    w_val = float(object_width_mm)
    min_hover_clearance = (
        min(95.0, max(48.0, w_val + 32.0))
        if w_val <= 38.0
        else min(130.0, max(55.0, w_val + 35.0))
    )
    clearance = max(min_hover_clearance, min(170.0, float(hover_clearance_mm)))
    hover_z = min(_cp().kinematics.Z_MAX_MM, local_z + clearance)

    # SO-101 单动爪防砸顶补偿：基于硬件真实有效全张口动态均衡分配左侧定爪安全间隙
    open_span_mm = effective_open_span_mm()
    fixed_jaw_clear = compute_fixed_jaw_clearance_mm(object_width_mm, open_span_mm)
    tx, ty, jaw_shift = _cp().kinematics.compensate_single_jaw_xy(
        obj_x,
        obj_y,
        hover_z,
        object_width_mm=object_width_mm,
        pitch_deg=90.0,
        roll_deg=roll_deg,
        seed_ticks=curr_ticks,
        clearance_mm=fixed_jaw_clear,
    )

    ticks = dict(curr_ticks)
    curr_pose = _cp().kinematics.fk_ticks(ticks)
    ok_pre, err_pre, _ = _cp().preflight_cartesian_waypoints(
        [("悬停位", tx, ty, hover_z, 90.0, roll_deg)],
        seed_ticks=ticks,
    )
    if not ok_pre:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": False,
            "error": err_pre,
            "achieved": curr_pose,
            "elapsed_s": 0.0,
        }
    total_s = 0.0
    blocked = False

    # 夹爪张开与机械臂平移到悬停位同步联动（_move_cart_step 在 keep_grip=False 时会自动置位 J6=open_tick），
    # 无需在起飞前额外串行等待一次独立的 execute_gripper

    # 若当前高度低于悬停净空且水平位移较大，将“原地垂直抬升 + 高位平移到目标正上方”合并为单次连续融合轨迹，
    # 既避免低空横扫桌面物体，又消除中途刹停顿挫与抬升抽动
    xy_dist = math.hypot(tx - curr_pose["x_mm"], ty - curr_pose["y_mm"])
    hover_wps: list[dict[int, int]] = []
    seed_h = dict(ticks)
    pre_grasp_tick = compute_pre_grasp_tick(object_width_mm, fixed_jaw_clear, object_height_mm=object_height_mm)
    grip_val = ticks.get(6, _cp().kinematics.gripper_open_tick()) if not open_gripper else pre_grasp_tick
    corridor_obs = float(corridor_obstacle_z_mm) if (corridor_obstacle_z_mm is not None and float(corridor_obstacle_z_mm) > 15.0) else 0.0
    start_local_z = eval_table_z(table_plane, curr_pose["x_mm"], curr_pose["y_mm"], surface_z_mm)
    ref_table_z = max(local_z, start_local_z)
    transit_z = min(_cp().kinematics.Z_MAX_MM, max(hover_z, ref_table_z + corridor_obs + 38.0)) if corridor_obs > 0.0 else hover_z
    lifted_over_obstacle = False
    hover_wp_blends: list[int] = []
    if xy_dist > 20.0 and (curr_pose["z_mm"] < transit_z - 4.0 or transit_z > hover_z + 10.0):
        if curr_pose["z_mm"] < transit_z - 4.0:
            # 垂直起飞越障段保持当前腕角 curr_pose["roll_deg"]，杜绝在容器/物体正上方原地拧转 J5 导致顿挫或刮壁；
            # J5 旋转与接下来的高空水平飞行（wp_over -> wp_hover）完全并行同步完成。
            sol_lift, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                curr_pose["x_mm"], curr_pose["y_mm"], transit_z,
                preferred_pitch_deg=85.0 if transit_z > hover_z + 10.0 else 90.0,
                roll_deg=float(curr_pose["roll_deg"]), seed_ticks=seed_h,
            )
            if sol_lift is not None:
                wp_lift = dict(seed_h)
                wp_lift.update(sol_lift)
                wp_lift[6] = grip_val
                hover_wps.append(wp_lift)
                seed_h = wp_lift
                if corridor_obs > 35.0:
                    lifted_over_obstacle = True
                hover_wp_blends.append(30 if corridor_obs > 35.0 else 55)
        if transit_z > hover_z + 10.0:
            sol_over, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                tx, ty, transit_z, preferred_pitch_deg=85.0, roll_deg=roll_deg, seed_ticks=seed_h,
            )
            if sol_over is not None:
                wp_over = dict(seed_h)
                wp_over.update(sol_over)
                wp_over[6] = grip_val
                hover_wps.append(wp_over)
                seed_h = wp_over
                hover_wp_blends.append(85)

    ff_tx, ff_ty, ff_hz = _compute_far_hover_ff(tx, ty, hover_z)
    sol_hover, ik_err_raw, msg_h = _cp().kinematics.solve_ik_flexible_pitch(
        ff_tx, ff_ty, ff_hz, preferred_pitch_deg=90.0, roll_deg=roll_deg, seed_ticks=seed_h
    )
    if sol_hover is None and (ff_tx, ff_ty, ff_hz) != (tx, ty, hover_z):
        sol_hover, ik_err_raw, msg_h = _cp().kinematics.solve_ik_flexible_pitch(
            tx, ty, hover_z, preferred_pitch_deg=90.0, roll_deg=roll_deg, seed_ticks=seed_h
        )
    if sol_hover is None:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": blocked,
            "error": f"目标 ({tx:.1f}, {ty:.1f}, {hover_z:.1f})mm 逆解不可达: {msg_h}",
            "achieved": curr_pose,
            "elapsed_s": round(total_s, 2),
        }
    wp_hover = dict(seed_h)
    wp_hover.update(sol_hover)
    if open_gripper and grip_val != _cp().kinematics.gripper_open_tick():
        # 在真实下探抓取姿态与肩部高度处按 URDF 单动爪圆弧校核动爪侧净隙，不足时按缺口增量加宽，避免悬停收窄后下探再猛张到最大
        h_chk = float(object_height_mm) if object_height_mm is not None else max(18.0, float(object_width_mm))
        shoulder_depth_chk = max(12.0, h_chk * 0.85, float(object_width_mm) * 0.65)
        grasp_z_chk = _compute_grasp_z(local_z, h_chk)
        sol_grasp_chk, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
            tx, ty, grasp_z_chk, preferred_pitch_deg=90.0, roll_deg=roll_deg, seed_ticks=wp_hover
        )
        probe_h_ticks = {**wp_hover, **(sol_grasp_chk or {}), 6: grip_val}
        gaps = _projected_grasp_gaps(
            probe_h_ticks,
            (obj_x, obj_y),
            object_width_mm,
            local_z + shoulder_depth_chk,
        )
        need_mov_h = max(7.5, fixed_jaw_clear)
        if gaps is None or gaps[1] < need_mov_h:
            open_t_h = _cp().kinematics.gripper_open_tick()
            close_t_h = _cp().kinematics.gripper_close_tick()
            if gaps is None:
                grip_val = open_t_h
            else:
                from so101.domain.servo import DEG_PER_TICK

                wrist_h = _cp().kinematics.fk_wrist_tf_ticks(probe_h_ticks)
                depth_h = max(0.0, (local_z + shoulder_depth_chk) - float(_cp().kinematics.fk_ticks(probe_h_ticks)["z_mm"]))
                cur_ang_h = math.radians(max(0.0, (grip_val - close_t_h) * (1.0 if open_t_h >= close_t_h else -1.0)) * DEG_PER_TICK)
                cur_pad_h = _moving_pad_span(cur_ang_h, depth_h, wrist_h)
                deficit_h = max(4.0, (need_mov_h - float(gaps[1])) + 8.0)
                wider_h = tick_for_moving_pad_span(cur_pad_h + deficit_h, depth_h, wrist_h)
                grip_val = open_t_h if wider_h == grip_val else wider_h
            for prev_wp in hover_wps:
                prev_wp[6] = grip_val
    wp_hover[6] = grip_val
    hover_wps.append(wp_hover)
    hover_wp_blends.append(16)

    hover_extra_kw: dict[str, Any] = {}
    if len(hover_wps) > 1 and len(hover_wp_blends) == len(hover_wps):
        hover_extra_kw["waypoint_blends"] = hover_wp_blends
    mr_hover = _cp().motion.execute_cartesian_path(
        bus,
        ticks,
        hover_wps,
        timeout_s=5.5 if len(hover_wps) > 1 else 3.5,
        keep_vertical=False,
        abort_fn=abort,
        settle_after_s=0.02,
        blend_ticks=35 if lifted_over_obstacle else 100,
        max_speed_rad_s=2.85,
        enable_gravity_trim=False,
        **hover_extra_kw,
    )
    ticks = dict(mr_hover.achieved_ticks)
    total_s += mr_hover.elapsed_s
    aborted = mr_hover.aborted
    blocked = blocked or mr_hover.blocked
    ik_err = round(ik_err_raw, 1)
    achieved = _cp().kinematics.fk_ticks(ticks)
    return {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "ik_error_mm": ik_err,
        "object_center_xy_mm": [round(obj_x, 1), round(obj_y, 1)],
        "target_xy_mm": [round(tx, 1), round(ty, 1)],
        "jaw_shift_mm": [jaw_shift[0], jaw_shift[1]],
        "object_width_mm": round(float(object_width_mm), 1),
        "local_table_z_mm": round(local_z, 1),
        "hover_z_mm": round(hover_z, 1),
        "achieved": achieved,
        "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def _safe_tip_z(ticks: dict[int, int]) -> float | None:
    """安全读取当前末端 Z（遥测专用）：正运动学异常或测试替身返回非数值时一律返回 None，绝不打断抓取主流程。"""
    try:
        pose = _cp().kinematics.fk_ticks(ticks)
        if not isinstance(pose, dict):
            return None
        z_val = pose.get("z_mm")
        if isinstance(z_val, bool) or not isinstance(z_val, (int, float)):
            return None
        return round(float(z_val), 1)
    except Exception:
        return None


def _joint_limit_margin_ticks(sol: dict[int, int]) -> int:
    """计算 J2/J3 距离物理/软件限位的最小裕量（ticks）；异常时返回大值不干扰主流程。"""
    try:
        from so101.motion.trajectory import clamp_joint_tick_to_limits

        margins: list[int] = []
        for sid in (2, 3):
            val = sol.get(sid)
            if val is None:
                continue
            lo = int(clamp_joint_tick_to_limits(sid, 0))
            hi = int(clamp_joint_tick_to_limits(sid, 4095))
            t = int(val)
            margins.append(min(t - lo, hi - t))
        return min(margins) if margins else 999
    except Exception:
        return 999


def _select_descent_pitch(
    px: float,
    py: float,
    grasp_z: float,
    curr_pitch: float,
    roll_deg: float,
    seed_ticks: dict[int, int],
) -> float:
    """严格优先保持 J5 轴线垂直于桌面（pitch=90°）下探；仅在远端极限处 J2/J3 逼近限位时才温和放宽俯仰角。"""
    nominal = 90.0
    try:
        sol0, err0, _ = _cp().kinematics.solve_ik_flexible_pitch(
            px, py, grasp_z, preferred_pitch_deg=nominal, roll_deg=roll_deg, seed_ticks=seed_ticks
        )
        if sol0 is not None:
            m0 = _joint_limit_margin_ticks(sol0)
            if m0 >= 140 and float(err0) <= 1.2:
                return nominal
            best_pitch = nominal
            best_score = (m0, -float(err0))
        else:
            err0 = 99.0
            best_pitch = max(78.0, min(90.0, float(curr_pitch) + 6.0))
            best_score = (-1, -99.0)
        raw_cands = [
            88.0,
            86.0,
            84.0,
            82.0,
            80.0,
            round(float(curr_pitch), 1),
            78.0,
            76.0,
            74.0,
            70.0,
            66.0,
            62.0,
        ]
        seen: set[float] = set()
        cands: list[float] = []
        for p in sorted(raw_cands, reverse=True):
            if 60.0 <= p < nominal - 0.5 and p not in seen:
                seen.add(p)
                cands.append(p)
        for cand_p in cands:
            sol_c, err_c, _ = _cp().kinematics.solve_ik_flexible_pitch(
                px, py, grasp_z, preferred_pitch_deg=cand_p, roll_deg=roll_deg, seed_ticks=seed_ticks
            )
            if sol_c is None:
                continue
            mc = _joint_limit_margin_ticks(sol_c)
            if mc >= 200 and float(err_c) <= 1.2:
                return cand_p
            score = (mc, -float(err_c))
            if score > best_score and float(err_c) <= max(1.5, float(err0) + 0.3):
                best_score = score
                best_pitch = cand_p
        return best_pitch
    except Exception:
        return nominal


def execute_descend_and_pick(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    object_height_mm: float = 25.0,
    object_width_mm: float | None = None,
    roll_deg: float | None = None,
    lift_clearance_mm: float = 95.0,
    settle_after_lift_s: float = 0.14,
    target_xy_mm: tuple[float, float] | None = None,
    max_target_xy_shift_mm: float = 12.0,
    min_table_z_mm: float | None = None,
    fast_approach: bool = False,
    object_center_xy_mm: tuple[float, float] | None = None,
    object_jaw_edges_xy_mm: tuple[tuple[float, float], tuple[float, float]] | None = None,
    empty_return_scan_ticks: dict[int, int] | None = None,
    skip_lift_for_chained_place: bool = False,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """保持当前悬停 (x, y)（或融合近距 3D 悬停精对准目标点）：张爪 → 悬停对齐 → 纯垂直下探 → 闭爪复核 → 垂直抬升。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = _cp().kinematics.fk_ticks(ticks)
    px, py = _clamp_xy(curr_pose["x_mm"], curr_pose["y_mm"])
    curr_roll = float(curr_pose["roll_deg"])
    req_roll = float(roll_deg) if roll_deg is not None else curr_roll
    roll_delta = abs(req_roll - curr_roll)
    # 发生悬停改角时单爪偏置绕物体中心旋转的弦长天然达 30~65mm，按旋转弦长动态放宽 XY 上限；
    # 若目标 XY 仍超出上限被拒，必须同步取消改角，严禁“只拧腕不移 XY”导致偏轴空夹或撞飞物体。
    roll_chord_allow = (
        2.0 * 38.0 * math.sin(math.radians(min(180.0, roll_delta) * 0.5)) + 16.0
        if roll_delta > 8.0
        else 0.0
    )
    eff_xy_shift_cap = max(12.0, float(max_target_xy_shift_mm), min(78.0, roll_chord_allow))
    use_roll = req_roll
    if target_xy_mm is not None:
        tx_cand, ty_cand = _clamp_xy(target_xy_mm[0], target_xy_mm[1])
        xy_shift_req = math.hypot(tx_cand - px, ty_cand - py)
        if xy_shift_req <= eff_xy_shift_cap:
            px, py = tx_cand, ty_cand
        elif roll_delta > 8.0:
            use_roll = curr_roll
            logger.warning(
                "descend_and_pick 目标 XY 偏移 %.1fmm 超限 %.1fmm，同步取消腕角改角 (%.1f° -> %.1f°)",
                xy_shift_req,
                eff_xy_shift_cap,
                curr_roll,
                req_roll,
            )
    curr_pitch = float(curr_pose.get("pitch_deg", 90.0))
    is_flush_grasp = float(object_height_mm) <= 18.0
    tip_table_z = eval_table_z(table_plane, px, py, surface_z_mm)
    obj_table_z = (
        eval_table_z(table_plane, float(object_center_xy_mm[0]), float(object_center_xy_mm[1]), surface_z_mm)
        if object_center_xy_mm is not None
        else tip_table_z
    )
    if is_flush_grasp:
        # 扁矮物体（<=18mm）保持在真实桌面上方安全落位，避免追随倾斜低侧把爪尖砸进高侧桌面
        local_z = max(tip_table_z - 1.0, min(tip_table_z, obj_table_z))
        if min_table_z_mm is not None and math.isfinite(float(min_table_z_mm)):
            local_z = max(local_z, min(float(min_table_z_mm), obj_table_z + 1.0))
    else:
        local_z = tip_table_z
        # 动态桌面底板防护：单爪退让沿倾斜桌面平移或边缘外推时，取当前点与物体处/实测桌面高度的较高者防顶桌
        if min_table_z_mm is not None and math.isfinite(float(min_table_z_mm)):
            local_z = max(local_z, float(min_table_z_mm))
    grasp_z = _compute_grasp_z(local_z, object_height_mm)
    # 下探关闭重力积分微调后，SO-101 悬伸自重在全工作区存在约 1.5~4.2mm 自然下垂；
    # 按悬伸半径预抬温和前馈补偿，既保持爪尖贴桌 +1~2mm，又避免落点沉入桌面以下反复触发“轻退抽动”。
    reach_r_desc = math.hypot(px, py)
    if is_flush_grasp:
        reach_droop_z = min(2.2, 0.8 + max(0.0, reach_r_desc - 180.0) * 0.015)
    else:
        reach_droop_z = min(4.2, 1.5 + max(0.0, reach_r_desc - 180.0) * 0.025)
    if reach_droop_z > 0.05:
        grasp_z = min(_cp().kinematics.Z_MAX_MM, round(grasp_z + reach_droop_z, 1))
    # 严格优先保持 J5 垂直于桌面（90°）下探与抬升；仅在远端 J2/J3 逼近硬限位时温和放宽
    descent_pitch = _select_descent_pitch(px, py, grasp_z, curr_pitch, use_roll, ticks)
    lift_pitch = descent_pitch
    # 通用连续抬升净空模型：根据抓取点到物体底面的悬垂深度 (grasp_z - local_z) 与物体高度连续抬升，
    # 自动适配扁平小件到高大容器，无固定物体阈值硬编码；边缘极限处自动回退至最高可达高度。
    bottom_drop = max(0.0, grasp_z - local_z)
    adaptive_lift_clear = max(
        float(lift_clearance_mm),
        bottom_drop + max(65.0, min(125.0, float(object_height_mm) * 0.85 + 40.0)),
    )
    desired_lift_z = min(_cp().kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + adaptive_lift_clear, grasp_z + 75.0))
    min_lift_z = min(_cp().kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + lift_clearance_mm, grasp_z + 75.0))
    # 下探前定爪净隙闭环（全物宽/全俯仰泛化）：
    # 悬停阶段的退让量是"希望值"，真正决定会不会顶到物体腹部的是下探姿态下的实测净隙。
    # 这里用真实下探俯仰求解 IK 后实算 (定爪侧净隙, 动爪侧净隙)：
    #   1) 动爪侧不足 -> 加宽开口（只影响动爪侧弧线）；
    #   2) 定爪侧不足 -> 整个抓取点沿 -e_x 平移补足（定爪相对臂体的位置是刚性的，只能整体让开）。
    gap_meta: dict[str, Any] = {}
    resolved_pre_tick: int | None = None
    if object_center_xy_mm is not None and object_width_mm is not None:
        try:
            obj_cx, obj_cy = float(object_center_xy_mm[0]), float(object_center_xy_mm[1])
            w_gap = max(0.0, float(object_width_mm))
            open_span_gap = effective_open_span_mm()
            base_clear = compute_fixed_jaw_clearance_mm(w_gap, open_span_gap)
            droop_pad = max(0.0, min(1.5, (math.hypot(px, py) - 250.0) * 0.025))
            # 已有悬停 3D 实测外缘（object_jaw_edges_xy_mm）时，净隙已扣除指身斜度 inward，
            # 目标门槛收紧至 <=6.8mm+下垂余量，与悬停贴边目标口径对齐，杜绝「悬停拉近 → 下探再推远」
            clear_cap = 6.8 + droop_pad if object_jaw_edges_xy_mm is not None else 13.0
            need_fixed = round(min(clear_cap, max(5.0, base_clear + droop_pad)), 1)
            # 用真实物高算肩部高度，避免高窄物体低估指腹斜率侵占
            shoulder_z = local_z + max(12.0, float(object_height_mm) * 0.85, w_gap * 0.65)
            grip_probe = compute_pre_grasp_tick(w_gap, base_clear, object_height_mm=object_height_mm)
            any_gap_solved = False
            recentered_on_gap_unknown = False
            last_eff_need_fixed = need_fixed
            for _ in range(5):
                sol_gap, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                    px, py, grasp_z, preferred_pitch_deg=descent_pitch, roll_deg=use_roll, seed_ticks=ticks
                )
                if sol_gap is None:
                    break
                any_gap_solved = True
                ex_chk, ey_chk, _ = _cp().kinematics.jaw_opening_dir_world(sol_gap)
                exy_chk = max(1e-6, math.hypot(ex_chk, ey_chk))
                reach_r_chk = math.hypot(px, py)
                # 远端且固定爪处于 +X 外侧时，无积分下探的 -X 回缩会把定爪拖向物体顶面，额外预留安全余量
                outer_droop_pad = (
                    min(4.0, (reach_r_chk - 245.0) * 0.065)
                    if (reach_r_chk > 245.0 and (ex_chk / exy_chk) < -0.35)
                    else 0.0
                )
                eff_need_fixed = round(need_fixed + outer_droop_pad, 1)
                last_eff_need_fixed = eff_need_fixed
                probe = {**ticks, **sol_gap, 6: grip_probe}
                gaps = _projected_grasp_gaps(
                    probe,
                    (obj_cx, obj_cy),
                    w_gap,
                    shoulder_z,
                    jaw_edges_xy=object_jaw_edges_xy_mm,
                )
                if gaps is not None:
                    fixed_gap, moving_gap = float(gaps[0]), float(gaps[1])
                else:
                    # 指尖已落入物体投影内部/超出动爪弧线时 _projected_grasp_gaps 会拒答，
                    # 此处按张合轴投影自行分解，叠加实测外缘与指身斜率侵占，保证任何姿态都有可用净隙值
                    tip_probe = _cp().kinematics.fk_ticks(probe)
                    wrist_probe = _cp().kinematics.fk_wrist_tf_ticks(probe)
                    along_p, across_p = _target_on_closing_line((obj_cx, obj_cy), tip_probe, wrist_probe)
                    if across_p > w_gap * 0.5 + 8.0:
                        if not recentered_on_gap_unknown:
                            rx, ry, _ = _cp().kinematics.compensate_single_jaw_xy(
                                obj_cx,
                                obj_cy,
                                grasp_z,
                                object_width_mm=w_gap,
                                pitch_deg=descent_pitch,
                                roll_deg=use_roll,
                                seed_ticks=ticks,
                                clearance_mm=base_clear,
                            )
                            rx, ry = _clamp_xy(rx, ry)
                            if math.hypot(rx - px, ry - py) <= 36.0:
                                px, py = rx, ry
                                recentered_on_gap_unknown = True
                                gap_meta["gap_recentered"] = True
                                continue
                        gap_meta["gap_unknown"] = True
                        break
                    ex_p, ey_p = wrist_probe[0][0], wrist_probe[1][0]
                    h_p = max(1e-6, math.hypot(ex_p, ey_p))
                    inward_p = _fixed_jaw_inward_mm(tip_probe, wrist_probe, shoulder_z)
                    cur_span_p = _cp().kinematics.estimate_jaw_opening_mm(grip_probe)
                    sym_fixed_p = along_p - w_gap * 0.5 - inward_p
                    sym_moving_p = cur_span_p - (along_p + w_gap * 0.5)
                    if object_jaw_edges_xy_mm is not None:
                        fe_xy, me_xy = object_jaw_edges_xy_mm
                        edge_f_p = (
                            (float(fe_xy[0]) - float(tip_probe["x_mm"])) * ex_p
                            + (float(fe_xy[1]) - float(tip_probe["y_mm"])) * ey_p
                        ) / h_p - inward_p
                        edge_m_along = (
                            (float(me_xy[0]) - float(tip_probe["x_mm"])) * ex_p
                            + (float(me_xy[1]) - float(tip_probe["y_mm"])) * ey_p
                        ) / h_p
                        fixed_gap = min(sym_fixed_p, edge_f_p)
                        moving_gap = max(0.0, min(sym_moving_p, cur_span_p - edge_m_along))
                    else:
                        fixed_gap = sym_fixed_p
                        moving_gap = max(0.0, sym_moving_p)
                    gap_meta["gap_fallback_projection"] = [round(along_p, 1), round(across_p, 1)]
                gap_meta["fixed_gap_mm"] = round(fixed_gap, 1)
                gap_meta["moving_gap_mm"] = round(moving_gap, 1)
                reach_r_gap = math.hypot(px, py)
                far_mov_pad = max(0.0, min(3.0, (reach_r_gap - 275.0) * 0.08))
                # 宽物（如网球/大果）动爪侧留 5~7mm 即可可靠包夹，避免动爪门槛过高反向把定爪钳死在 12mm 撞球
                need_moving = round(min(7.5 + far_mov_pad, max(3.5, open_span_gap - w_gap - need_fixed - 2.0)), 1)
                # 动爪侧不足：按真实圆弧净跨度缺口增量加宽（不再一棍子猛张到最大开度）
                if moving_gap < need_moving - 0.5 and grip_probe != _cp().kinematics.gripper_open_tick():
                    open_t_g = _cp().kinematics.gripper_open_tick()
                    close_t_g = _cp().kinematics.gripper_close_tick()
                    wrist_g = _cp().kinematics.fk_wrist_tf_ticks(probe)
                    depth_g = max(0.0, shoulder_z - float(_cp().kinematics.fk_ticks(probe)["z_mm"]))
                    from so101.domain.servo import DEG_PER_TICK

                    cur_ang_g = math.radians(
                        max(0.0, (grip_probe - close_t_g) * (1.0 if open_t_g >= close_t_g else -1.0)) * DEG_PER_TICK
                    )
                    cur_pad_g = _moving_pad_span(cur_ang_g, depth_g, wrist_g)
                    deficit_g = max(4.0, (need_moving - moving_gap) + 8.0)
                    wider_t = tick_for_moving_pad_span(cur_pad_g + deficit_g, depth_g, wrist_g)
                    if wider_t == grip_probe:
                        wider_t = open_t_g
                    grip_probe = wider_t
                    gap_meta["widened_gripper"] = True
                    continue
                if fixed_gap >= eff_need_fixed - 0.3:
                    # 已有悬停 3D 实测外缘且定爪侧净隙明显偏远时，沿 +e_x 温和拉近贴边防空夹
                    if object_jaw_edges_xy_mm is not None and fixed_gap > eff_need_fixed + 6.0:
                        pull_used = float(gap_meta.get("fixed_gap_pull_mm", 0.0))
                        pull_cap_total = max(0.0, 28.0 - pull_used)
                        pull = min(14.0, pull_cap_total, fixed_gap - eff_need_fixed)
                        if pull > 0.5:
                            ex_p2, ey_p2, _ = _cp().kinematics.jaw_opening_dir_world(sol_gap)
                            exy_p2 = math.hypot(ex_p2, ey_p2)
                            if exy_p2 >= 1e-6:
                                nx_p, ny_p = _clamp_xy(px + (ex_p2 / exy_p2) * pull, py + (ey_p2 / exy_p2) * pull)
                                actual_pull = math.hypot(nx_p - px, ny_p - py)
                                if actual_pull >= pull * 0.5:
                                    px, py = nx_p, ny_p
                                    gap_meta["fixed_gap_pull_mm"] = round(pull_used + actual_pull, 1)
                                    continue
                    break
                # 定爪侧不足：沿 -e_x 整体平移补足，给出 1.0mm 安全余量。
                # 总位移必须封顶：过度平移会把物体推出两爪包夹区，反而夹不住。
                total_shift = float(gap_meta.get("fixed_gap_shift_mm", 0.0))
                shift_cap_total = max(0.0, min(40.0, open_span_gap * 0.35) - total_shift)
                shift = min(24.0, shift_cap_total, (eff_need_fixed - fixed_gap) + 1.0)
                if shift <= 0.05:
                    gap_meta["fixed_gap_clamped"] = True
                    break
                # 动爪侧余量不足时禁止一刀切退让 0mm 硬砸：先尝试张到全开腾出动爪空间，
                # 仍受限时按可用余量部分退让；fixed_gap < 4.5mm（明确会砸物）优先退离物体。
                if moving_gap - shift < need_moving - 0.5:
                    open_t_chk = _cp().kinematics.gripper_open_tick()
                    if grip_probe != open_t_chk:
                        grip_probe = open_t_chk
                        gap_meta["widened_gripper"] = True
                        continue
                    avail_mov_shift = max(0.0, moving_gap - (need_moving - 0.5))
                    if fixed_gap < 4.5:
                        shift = max(avail_mov_shift, min(shift, max(0.0, moving_gap - 2.0)))
                    else:
                        shift = min(shift, avail_mov_shift)
                    gap_meta["fixed_gap_clamped"] = True
                    if shift <= 0.5:
                        break
                ex, ey, _ = _cp().kinematics.jaw_opening_dir_world(sol_gap)
                exy = math.hypot(ex, ey)
                if exy < 1e-6:
                    break
                nx, ny = _clamp_xy(px - (ex / exy) * shift, py - (ey / exy) * shift)
                if math.hypot(nx - px, ny - py) < shift * 0.5:
                    # 被臂展包络钳制，无法再退，保留当前最优解并记录
                    gap_meta["fixed_gap_clamped"] = True
                    break
                px, py = nx, ny
                gap_meta["fixed_gap_shift_mm"] = round(float(gap_meta.get("fixed_gap_shift_mm", 0.0)) + shift, 1)
            if any_gap_solved:
                resolved_pre_tick = grip_probe
            gap_meta["need_fixed_mm"] = last_eff_need_fixed
        except Exception as exc:
            gap_meta["gap_check_error"] = str(exc)[:120]

    lift_z = min_lift_z
    ok_pre, err_pre = False, ""
    lift_candidates = [desired_lift_z]
    if desired_lift_z > min_lift_z + 5.0:
        lift_candidates.append(round((desired_lift_z + min_lift_z) * 0.5, 1))
        lift_candidates.append(min_lift_z)
    for lz_try in lift_candidates:
        ok_try, err_try, _ = _cp().preflight_cartesian_waypoints(
            [
                ("抓取深度", px, py, grasp_z, descent_pitch, use_roll),
                ("抬升净空", px, py, lz_try, lift_pitch, use_roll),
            ],
            seed_ticks=ticks,
        )
        if ok_try:
            lift_z = lz_try
            ok_pre, err_pre = True, ""
            break
        err_pre = err_try
    if not ok_pre:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": False,
            "holding": False,
            "error": err_pre,
            "reason": err_pre,
            "achieved": curr_pose,
            "elapsed_s": 0.0,
            **gap_meta,
        }

    total_s = 0.0

    # 1. 若夹爪当前开口小于预抓取安全口度才先张开，避免悬停已按自适应口度就位时重复串行等待
    open_tick = _cp().kinematics.gripper_open_tick()
    close_tick = _cp().kinematics.gripper_close_tick()
    if resolved_pre_tick is not None:
        pre_tick = resolved_pre_tick
    elif object_width_mm is not None:
        open_span_mm = effective_open_span_mm()
        pre_tick = compute_pre_grasp_tick(
            float(object_width_mm),
            compute_fixed_jaw_clearance_mm(float(object_width_mm), open_span_mm),
            object_height_mm=object_height_mm,
        )
    else:
        pre_tick = open_tick
    align_xy_err = math.hypot(px - float(curr_pose["x_mm"]), py - float(curr_pose["y_mm"]))
    align_roll_err = abs(use_roll - float(curr_pose.get("roll_deg", use_roll)))
    approach_z = min(
        float(curr_pose["z_mm"]) - 16.0,
        max(grasp_z + 32.0, local_z + float(object_height_mm) + 20.0),
    )
    use_two_stage = bool(fast_approach and float(curr_pose["z_mm"]) > approach_z + 16.0 and approach_z > grasp_z + 20.0)

    cur_g = ticks.get(6, close_tick)
    need_pre_open = (cur_g < pre_tick - 45) if open_tick >= close_tick else (cur_g > pre_tick + 45)
    if need_pre_open:
        # 直接高速异步张至预抓口度并与高空下探并行完成，严禁调用慢速阻塞 execute_gripper 导致物体上方卡停 1.1~1.9s
        try:
            if hasattr(bus, "sync_set_goal_speeds"):
                bus.sync_set_goal_speeds({6: 2200})
            if hasattr(bus, "set_goal_pos_ex"):
                bus.set_goal_pos_ex(6, pre_tick, 2200, 120, ignore_status=True)
            else:
                bus.set_goal(6, pre_tick, ignore_status=True)
            g_delta_pre = abs(int(pre_tick) - int(cur_g))
            if not use_two_stage and g_delta_pre > 260:
                _cp().time.sleep(0.14)
                ticks = _cp().motion.read_arm_ticks(bus, ticks)
            else:
                ticks = dict(ticks)
                ticks[6] = pre_tick
        except Exception:
            pass
    # 中间过渡段与末段轻柔触桌下探融合（快慢变速连续轨迹）：
    # - 高空对齐+逼近段使用 2.75 rad/s 全速下压，过 approach_z 融合半径后不停顿、在运动中平滑切速至 final_descent_speed
    #   并动态激活末段负载触停保护（contact_stop_from_wp_idx），彻底消除物顶上方刹停顿挫且不砸桌偏移。
    merge_align_into_approach = bool(
        use_two_stage
        and align_xy_err <= 6.5
        and align_roll_err <= 8.0
        and float(gap_meta.get("fixed_gap_shift_mm", 0.0)) <= 0.5
    )
    final_descent_speed = 0.85 if is_flush_grasp else (1.05 if fast_approach else 0.95)
    descent_start_z = _safe_tip_z(ticks)
    did_fused_full_descent = False
    did_fused_approach = False
    aborted = False
    blk_descend = False
    if use_two_stage and float(curr_pose["z_mm"]) > grasp_z + 25.0 and not abort():
        try:
            need_align_wp = (not merge_align_into_approach) and (align_xy_err > 1.5 or align_roll_err > 8.0)
            desc_wps: list[dict[int, int]] = []
            desc_speeds: list[float] = []
            desc_blends: list[int] = []
            seed_d = dict(ticks)
            g_hold = ticks.get(6, pre_tick)
            ik_ok = True
            if need_align_wp:
                sol_al, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                    px, py, float(curr_pose["z_mm"]), preferred_pitch_deg=descent_pitch, roll_deg=use_roll, seed_ticks=seed_d
                )
                if sol_al is None:
                    ik_ok = False
                else:
                    wp_al = {**seed_d, **sol_al, 6: g_hold}
                    desc_wps.append(wp_al)
                    desc_speeds.append(2.75)
                    desc_blends.append(30)
                    seed_d = wp_al
            if ik_ok:
                sol_ap, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                    px, py, approach_z, preferred_pitch_deg=descent_pitch, roll_deg=use_roll, seed_ticks=seed_d
                )
                if sol_ap is None:
                    ik_ok = False
                else:
                    wp_ap = {**seed_d, **sol_ap, 6: g_hold}
                    desc_wps.append(wp_ap)
                    desc_speeds.append(2.80 if merge_align_into_approach else 2.75)
                    desc_blends.append(35)
                    seed_d = wp_ap
            if ik_ok:
                sol_gr, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                    px, py, grasp_z, preferred_pitch_deg=descent_pitch, roll_deg=use_roll, seed_ticks=seed_d
                )
                if sol_gr is not None:
                    wp_gr = {**seed_d, **sol_gr, 6: g_hold}
                    desc_wps.append(wp_gr)
                    desc_speeds.append(final_descent_speed)
                    desc_blends.append(16)
                    descent_start_z = _safe_tip_z(ticks)
                    mr_desc = _cp().motion.execute_cartesian_path(
                        bus,
                        ticks,
                        desc_wps,
                        timeout_s=6.0,
                        keep_vertical=False,
                        abort_fn=abort,
                        settle_after_s=0.05,
                        blend_ticks=35,
                        max_speed_rad_s=desc_speeds[0],
                        enable_gravity_trim=False,
                        contact_stop_on_load=True,
                        waypoint_speeds=desc_speeds,
                        waypoint_blends=desc_blends,
                        contact_stop_from_wp_idx=len(desc_wps) - 1,
                    )
                    ticks = dict(mr_desc.achieved_ticks)
                    total_s += mr_desc.elapsed_s
                    aborted = bool(mr_desc.aborted)
                    blk_descend = bool(mr_desc.blocked)
                    did_fused_full_descent = True
                    did_fused_approach = True
        except (RuntimeError, TypeError):
            pass

    if (
        (not did_fused_full_descent)
        and (not merge_align_into_approach)
        and (not did_fused_approach)
        and (align_xy_err > 1.5 or align_roll_err > 8.0)
        and float(curr_pose["z_mm"]) > grasp_z + 25.0
        and not abort()
    ):
        try:
            ticks, dt_al, ab_al, _, _ = _cp()._move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=float(curr_pose["z_mm"]),
                pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                timeout_s=3.5, settle_after_s=0.0 if use_two_stage else 0.03, max_speed_rad_s=2.65 if fast_approach else 2.25,
                enable_gravity_trim=False,
            )
            total_s += dt_al
            if ab_al:
                return {"ok": False, "aborted": True, "holding": False, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
        except RuntimeError:
            pass

    # 2. 两段变速垂直下探（未走单次多速融合时的安全回退路径）
    if (not did_fused_full_descent) and use_two_stage and (not did_fused_approach) and not abort():
        try:
            ticks, dt_fast, ab_fast, _, _ = _cp()._move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=approach_z,
                pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                timeout_s=3.5, settle_after_s=0.0, max_speed_rad_s=2.80 if merge_align_into_approach else 2.60,
                enable_gravity_trim=False,
            )
            total_s += dt_fast
            if ab_fast:
                return {"ok": False, "aborted": True, "holding": False, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
        except RuntimeError:
            pass

    # 末段下探低速平稳落至桌面 +1.5mm 以上，关闭重力积分微调并开启负载动态触停，杜绝惯性砸桌导致底盘/爪尖偏移
    if not did_fused_full_descent:
        descent_start_z = _safe_tip_z(ticks)
        try:
            ticks, dt, aborted, blk_descend, _ = _cp()._move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=grasp_z,
                pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                timeout_s=5.0, settle_after_s=0.05, max_speed_rad_s=final_descent_speed,
                enable_gravity_trim=False, contact_stop_on_load=True,
            )
        except RuntimeError as exc:
            return {
                "ok": False,
                "unreachable": True,
                "aborted": False,
                "blocked": False,
                "holding": False,
                "error": str(exc),
                "reason": str(exc),
                "achieved": _cp().kinematics.fk_ticks(ticks),
                "elapsed_s": round(total_s, 2),
            }
        total_s += dt

    # 下探落点 Z 闭环：
    # - 扁矮物（<=18mm）若初探偏高（高于桌面 +3.0mm）仅轻柔补降到桌面 +1.2mm，严禁向下探破桌面砸桌；
    # - 任何物体若因重力/惯性沉入标定桌面以下（< local_z + 0.5mm），轻抬回桌面 +1.2mm 防顶桌偏移。
    descent_final_z = _safe_tip_z(ticks)
    if is_flush_grasp:
        if (
            not abort()
            and not aborted
            and not blk_descend
            and descent_final_z is not None
            and float(descent_final_z) > float(local_z) + 3.0
        ):
            flush_target_z = max(_cp().kinematics.Z_FLOOR_MM, round(float(local_z) + 1.2, 1))
            if flush_target_z < float(descent_final_z) - 0.5:
                try:
                    ticks, dt_fl, ab_fl, blk_fl, _ = _cp()._move_cartesian_linear(
                        bus, ticks,
                        tx=px, ty=py, tz=flush_target_z,
                        pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                        timeout_s=1.8, settle_after_s=0.04, max_speed_rad_s=0.55,
                        enable_gravity_trim=False, contact_stop_on_load=True,
                    )
                    total_s += dt_fl
                    aborted = aborted or ab_fl
                    blk_descend = blk_descend or blk_fl
                    descent_final_z = _safe_tip_z(ticks)
                except RuntimeError:
                    pass
        if not abort() and descent_final_z is not None and float(descent_final_z) < float(local_z) - 0.5:
            logger.warning(
                "扁矮物下探触及桌面以下: tip=%.1fmm table=%.1fmm，已轻抬至桌面上方 +1.2mm",
                float(descent_final_z), float(local_z),
            )
            try:
                ticks, dt_fix, _, _, _ = _cp()._move_cartesian_linear(
                    bus, ticks,
                    tx=px, ty=py, tz=round(float(local_z) + 1.2, 1),
                    pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                    timeout_s=1.5, settle_after_s=0.03, max_speed_rad_s=0.8,
                    enable_gravity_trim=False,
                )
                total_s += dt_fix
                descent_final_z = _safe_tip_z(ticks)
            except RuntimeError:
                pass
    else:
        # 仅当实测指尖显著压入标定桌面以下（< local_z - 2.8mm，排除 ±1.5mm RANSAC 平面拟合噪点）时才轻退至贴桌安全位；
        # 若指尖仍在桌面附近，严禁反向拉高离开桌面导致闭爪悬空抓不到或落地抽动。
        if not abort() and descent_final_z is not None and float(descent_final_z) < float(local_z) - 2.8:
            logger.warning(
                "下探落点低于桌面: tip=%.1fmm table=%.1fmm，已轻退至贴桌安全位",
                float(descent_final_z), float(local_z),
            )
            try:
                ticks, dt_fix, ab_fix, _, _ = _cp()._move_cartesian_linear(
                    bus, ticks,
                    tx=px, ty=py, tz=float(local_z) + 1.0,
                    pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                    timeout_s=1.5, settle_after_s=0.02, max_speed_rad_s=1.2,
                    enable_gravity_trim=False,
                )
                total_s += dt_fix
                aborted = aborted or ab_fix
                descent_final_z = _safe_tip_z(ticks)
            except RuntimeError:
                pass

    # 下探欠程安全补降闭环（防远端大阻力/静摩擦停在半空直接闭空爪）：
    # 仅在未触发负载触碰保护（not blk_descend）且距目标深度仍欠缺 >4.0mm 时执行 1 次受限轻柔补降，
    # 保留 contact_stop_on_load=True 与桌面硬护栏，避免硬顶桌面。
    descent_shortfall = (
        round(max(0.0, float(descent_final_z) - float(grasp_z)), 1) if descent_final_z is not None else None
    )
    underreach_recovered = False
    if (
        not abort()
        and not aborted
        and not blk_descend
        and descent_start_z is not None
        and descent_final_z is not None
        and (float(descent_start_z) - float(descent_final_z)) >= 2.0
        and descent_shortfall is not None
        and descent_shortfall > 4.0
    ):
        prev_shortfall = descent_shortfall
        recover_pitch = _select_descent_pitch(
            px, py, grasp_z, max(74.0, descent_pitch - 3.0), use_roll, ticks
        )
        try:
            ticks, dt_rec, ab_rec, blk_rec, _ = _cp()._move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=grasp_z,
                pitch_deg=recover_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                timeout_s=2.8, settle_after_s=0.02, max_speed_rad_s=1.05,
                enable_gravity_trim=True, contact_stop_on_load=True,
            )
            total_s += dt_rec
            aborted = aborted or ab_rec
            blk_descend = blk_descend or blk_rec
            descent_final_z = _safe_tip_z(ticks)
            rec_floor_margin = 5.0 if is_flush_grasp else 0.3
            rec_back_z = float(local_z) - 1.0 if is_flush_grasp else float(local_z)
            if not abort() and descent_final_z is not None and float(descent_final_z) < float(local_z) - rec_floor_margin:
                ticks, dt_fix, _, _, _ = _cp()._move_cartesian_linear(
                    bus, ticks,
                    tx=px, ty=py, tz=rec_back_z,
                    pitch_deg=recover_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                    timeout_s=2.5, settle_after_s=0.02, max_speed_rad_s=0.9,
                    enable_gravity_trim=True,
                )
                total_s += dt_fix
                descent_final_z = _safe_tip_z(ticks)
            descent_shortfall = (
                round(max(0.0, float(descent_final_z) - float(grasp_z)), 1)
                if descent_final_z is not None
                else None
            )
            if descent_shortfall is not None and prev_shortfall - descent_shortfall >= 2.0:
                underreach_recovered = True
        except RuntimeError:
            pass

    # 下探实测落点遥测：descent_shortfall_mm > 0 说明被负载触停/限位提前截停，尚未到达目标抓取深度
    descent_stop_reason = (
        "load_contact" if blk_descend
        else ("reached" if (descent_shortfall is not None and descent_shortfall <= 1.0) else "underreach")
    )
    if descent_shortfall is not None and descent_shortfall > 3.0:
        logger.info(
            "下探未达目标深度: target=%.1fmm final=%.1fmm shortfall=%.1fmm reason=%s height=%.1fmm",
            float(grasp_z), float(descent_final_z), descent_shortfall, descent_stop_reason, float(object_height_mm),
        )
    if aborted:
        return {
            "ok": False, "aborted": True, "holding": False,
            "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2),
            "descent_start_z_mm": descent_start_z, "descent_target_z_mm": round(float(grasp_z), 1),
            "descent_final_z_mm": descent_final_z, "descent_shortfall_mm": descent_shortfall,
            "descent_stop_reason": descent_stop_reason,
        }

    # 3. 闭爪并基于末端标定阈值检测是否真实夹住物体
    g_close = _cp().motion.execute_gripper(bus, open_gripper=False, abort_fn=abort)
    total_s += float(g_close["elapsed_s"])
    if g_close.get("aborted") or abort():
        return {"ok": False, "aborted": True, "holding": False, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
    holding_pre_lift = bool(g_close.get("holding", False))
    ticks = _cp().motion.read_arm_ticks(bus, ticks)

    # 3.5 无缝接力融合快速通道：闭爪已初步确认持物且即将直接进入连续「垂直离地复核 + 越障飞放」轨迹时，
    # 跳过独立抬升与空中刹停，由随后的融合轨迹垂直拔起并在离地 ~45mm 处在线完成二次持物复核。
    if skip_lift_for_chained_place and holding_pre_lift and not abort():
        achieved_now = _cp().kinematics.fk_ticks(ticks)
        return {
            "ok": True,
            "aborted": False,
            "blocked": False,
            "descent_contact": bool(blk_descend),
            "holding": True,
            "holding_pre_lift": True,
            "slipped_after_lift": False,
            "deferred_lift_for_place": True,
            "gripper_tick": g_close.get("gripper_tick"),
            "gripper_pct": g_close.get("gripper_pct"),
            "gripper_load": g_close.get("load"),
            "contact_tick": g_close.get("contact_tick"),
            "gripper_goal_tick": g_close.get("gripper_goal_tick"),
            "grasp_z_mm": grasp_z,
            "grasp_height_above_table_mm": round(grasp_z - local_z, 1),
            "local_table_z_mm": round(local_z, 1),
            "descent_start_z_mm": descent_start_z,
            "descent_target_z_mm": round(float(grasp_z), 1),
            "descent_final_z_mm": descent_final_z,
            "descent_shortfall_mm": descent_shortfall,
            "descent_stop_reason": descent_stop_reason,
            "deferred_lift_z_mm": lift_z,
            "deferred_lift_pitch_deg": lift_pitch,
            "deferred_lift_roll_deg": use_roll,
            "deferred_pick_xy_mm": [px, py],
            **({"descent_underreach_recovered": True} if underreach_recovered else {}),
            **gap_meta,
            "reason": "已闭爪夹住物体，直接切入连续抬升投放轨迹",
            "achieved": achieved_now,
            "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }

    # 4. 抬升或空爪迅速回初始扫描位：
    # - 持物抬升（holding_pre_lift=True）：按目标越障高度 lift_z 一次直爬，关闭重力积分微调杜绝二次抽动晃落物体；
    # - 抓空且已提供初始扫描位（empty_return_scan_ticks）：通过单次融合轨迹先抬离桌面再高速直飞初始扫描位（开启重力微调保证回位精度），
    #   省去停留悬停位再折返的多余轮次，下一步直接用最新扫描图继续抓；
    # - 抓空且未提供扫描位（兼容单测/未标定场景）：退回原悬停高度并开启重力积分微调。
    returned_to_scan = False
    blk_lift = False
    if (not holding_pre_lift) and empty_return_scan_ticks is not None and not abort():
        scan_tgt = {int(k): int(v) for k, v in empty_return_scan_ticks.items()}
        scan_tgt[6] = int(empty_return_scan_ticks.get(6, close_tick))
        _, mr_ret = _cp().motion.safe_move_to_preset(
            bus,
            ticks,
            scan_tgt,
            abort_fn=abort,
            enable_gravity_trim=True,
            settle_after_s=0.10,
            max_speed_rad_s=2.85,
        )
        ticks = dict(mr_ret.achieved_ticks)
        total_s += float(mr_ret.elapsed_s)
        aborted = bool(mr_ret.aborted)
        blk_lift = bool(mr_ret.blocked)
        returned_to_scan = (not aborted) and (not blk_lift)
    else:
        empty_return_z = min(
            lift_z,
            min(_cp().kinematics.Z_MAX_MM, max(float(curr_pose["z_mm"]), local_z + 85.0, grasp_z + 60.0)),
        )
        actual_lift_z = lift_z if holding_pre_lift else empty_return_z
        actual_lift_pitch = lift_pitch if holding_pre_lift else max(78.0, min(90.0, curr_pitch))
        try:
            ticks, dt, aborted, blk_lift, _ = _cp()._move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=actual_lift_z,
                pitch_deg=actual_lift_pitch, roll_deg=use_roll, keep_grip=holding_pre_lift, abort=abort, timeout_s=5.0,
                settle_after_s=settle_after_lift_s if holding_pre_lift else max(0.10, settle_after_lift_s),
                max_speed_rad_s=2.35 if holding_pre_lift else 2.65,
                enable_gravity_trim=not holding_pre_lift,
                maintain_grip=holding_pre_lift,
            )
        except RuntimeError as exc:
            return {
                "ok": False,
                "unreachable": True,
                "aborted": False,
                "blocked": False,
                "holding": holding_pre_lift,
                "error": str(exc),
                "reason": str(exc),
                "achieved": _cp().kinematics.fk_ticks(ticks),
                "elapsed_s": round(total_s, 2),
            }
        total_s += dt

    # 5. 抬起后二次持物复核：连续采样两帧有效 6 号舵机位置+负载（容错单帧通信抖动），并拦截滑落到无负载预紧位的假持物
    slipped_after_lift = False
    holding = holding_pre_lift
    post_lift_tick = ticks.get(6, g_close.get("gripper_tick"))
    post_lift_load: int | None = None
    post_lift_samples: list[tuple[int, int | None]] = []
    if holding_pre_lift and not aborted:
        ticks = _cp().motion.read_arm_ticks(bus, ticks)
        post_lift_tick = ticks.get(6, post_lift_tick)
        sample_gap_s = 0.015 if settle_after_lift_s <= 0.0 else 0.035
        for idx_s in range(3):
            if abort():
                break
            if idx_s > 0:
                _cp().time.sleep(sample_gap_s)
            try:
                r6 = bus.read_status(6)
            except Exception:
                continue
            if getattr(r6, "error", None):
                continue
            raw_pos = getattr(r6, "position", None)
            pos_val = (
                int(raw_pos)
                if isinstance(raw_pos, (int, float)) and not isinstance(raw_pos, bool) and 0 <= int(raw_pos) <= _cp().kinematics.POSITION_MAX
                else (int(post_lift_tick) if isinstance(post_lift_tick, (int, float)) else None)
            )
            if pos_val is None:
                continue
            raw_load = getattr(r6, "load", None)
            load_val: int | None = None
            if isinstance(raw_load, (int, float)) and not isinstance(raw_load, bool):
                lv = int(raw_load)
                load_val = (lv & 0x03FF) if lv >= 1024 else abs(lv)
            post_lift_samples.append((pos_val, load_val))
            if len(post_lift_samples) >= 2:
                break

        if post_lift_samples:
            post_lift_tick, post_lift_load = post_lift_samples[-1]
            ticks[6] = post_lift_tick
            latest_pairs = post_lift_samples[-2:]
        else:
            latest_pairs = [(int(post_lift_tick), post_lift_load)] if post_lift_tick is not None else []

        # 滑落到无负载预紧位检测：若夹爪越过闭爪接触位 > 8 ticks 走到预紧目标位且负载低于轻接触阈值，说明物体已滑脱
        reached_unloaded_goal = False
        contact_t = g_close.get("contact_tick")
        goal_t = g_close.get("gripper_goal_tick")
        if (
            latest_pairs
            and isinstance(contact_t, int)
            and isinstance(goal_t, int)
        ):
            close_t = _cp().kinematics.gripper_close_tick()
            open_t = _cp().kinematics.gripper_open_tick()
            close_dir = 1 if close_t > open_t else -1
            preload_ticks = (goal_t - contact_t) * close_dir
            if preload_ticks > 8:
                reached_unloaded_goal = all(
                    (p - contact_t) * close_dir > 8
                    and (p - goal_t) * close_dir >= -8
                    and ld is not None
                    and ld < _cp().kinematics.GRIPPER_LIGHT_CONTACT_LOAD
                    for p, ld in latest_pairs
                )

        holding_post_lift = bool(
            latest_pairs
            and not reached_unloaded_goal
            and all(_cp().kinematics.is_gripper_holding(p, load=ld) for p, ld in latest_pairs)
        )
        if holding_post_lift and post_lift_load is not None:
            try:
                from so101.motion.gripper import GRIPPER_GRIP_LOAD_MIN, maintain_grip_force_step
                if post_lift_load < GRIPPER_GRIP_LOAD_MIN:
                    g_pos_re, _ = maintain_grip_force_step(bus, current_goal=goal_t if isinstance(goal_t, int) else None)
                    if g_pos_re is not None:
                        post_lift_tick = g_pos_re
                        ticks[6] = g_pos_re
            except Exception:
                pass
        if not holding_post_lift:
            holding = False
            slipped_after_lift = True
            logger.warning(
                "抬起后二次持物复核失败：samples=%s, unloaded_goal=%s，判定抬升滑落",
                latest_pairs,
                reached_unloaded_goal,
            )
            if empty_return_scan_ticks is not None and not abort():
                scan_tgt = {int(k): int(v) for k, v in empty_return_scan_ticks.items()}
                scan_tgt[6] = int(empty_return_scan_ticks.get(6, close_tick))
                _, mr_slip_ret = _cp().motion.safe_move_to_preset(
                    bus,
                    ticks,
                    scan_tgt,
                    abort_fn=abort,
                    enable_gravity_trim=True,
                    settle_after_s=0.10,
                    max_speed_rad_s=2.85,
                )
                ticks = dict(mr_slip_ret.achieved_ticks)
                total_s += float(mr_slip_ret.elapsed_s)
                aborted = aborted or bool(mr_slip_ret.aborted)
                blk_lift = blk_lift or bool(mr_slip_ret.blocked)
                returned_to_scan = (not mr_slip_ret.aborted) and (not mr_slip_ret.blocked)

    achieved = _cp().kinematics.fk_ticks(ticks)
    # 若已稳稳夹起且抬升至安全净空（抬起后二次复核通过），下探接触软物时的瞬时载荷告警不再视为失败阻挡
    lifted_clear = float(achieved.get("z_mm", 0.0)) >= grasp_z + 25.0
    blocked = False if (holding and lifted_clear and not aborted) else bool(blk_descend or blk_lift)
    if holding:
        reason = "已稳稳夹起物体并垂直抬升（抬起后二次复核通过）"
    elif slipped_after_lift and returned_to_scan:
        reason = "抬升中物体滑落，已回扫描位重试"
    elif slipped_after_lift:
        reason = "抬升中物体滑落，需重新对准抓取"
    elif returned_to_scan:
        reason = "未抓到物体，已回扫描位重试"
    else:
        reason = "未抓到物体，已抬回悬停位"
    reported_tick = post_lift_tick if holding_pre_lift else g_close.get("gripper_tick")
    reported_pct = (
        _cp().kinematics.gripper_tick_to_pct(reported_tick)
        if reported_tick is not None
        else g_close.get("gripper_pct")
    )
    reported_load = (
        post_lift_load
        if (holding_pre_lift and post_lift_load is not None)
        else g_close.get("load")
    )
    return {
        "ok": holding and not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "descent_contact": bool(blk_descend),
        "holding": holding,
        "holding_pre_lift": holding_pre_lift,
        "slipped_after_lift": slipped_after_lift,
        "gripper_tick": reported_tick,
        "gripper_pct": reported_pct,
        "gripper_load": reported_load,
        "grasp_z_mm": grasp_z,
        "grasp_height_above_table_mm": round(grasp_z - local_z, 1),
        "local_table_z_mm": round(local_z, 1),
        "descent_start_z_mm": descent_start_z,
        "descent_target_z_mm": round(float(grasp_z), 1),
        "descent_final_z_mm": descent_final_z,
        "descent_shortfall_mm": descent_shortfall,
        "descent_stop_reason": descent_stop_reason,
        **({"descent_underreach_recovered": True} if underreach_recovered else {}),
        **({"returned_to_scan": True, "at_scan_pose": True} if returned_to_scan else {}),
        **gap_meta,
        "reason": reason,
        "achieved": achieved,
        "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def execute_pick_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    pick_x_mm: float,
    pick_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    object_height_mm: float = 25.0,
    object_width_mm: float = 25.0,
    roll_deg: float = 0.0,
    corridor_obstacle_z_mm: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """通用一步抓取：按单动爪偏置张爪悬停 → 垂直下探 → 夹持验证 → 垂直抬起。"""
    hover_res = execute_hover_xy(
        bus, curr_ticks,
        target_x_mm=pick_x_mm,
        target_y_mm=pick_y_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        hover_clearance_mm=max(90.0, float(object_height_mm) + 45.0),
        object_width_mm=object_width_mm,
        roll_deg=roll_deg,
        open_gripper=True,
        corridor_obstacle_z_mm=corridor_obstacle_z_mm,
        abort_fn=abort_fn,
    )
    total_s = float(hover_res.get("elapsed_s", 0.0))
    if not hover_res.get("ok"):
        return {**hover_res, "holding": False}

    ticks = _cp().motion.read_arm_ticks(bus, curr_ticks)
    raw_tgt = hover_res.get("target_xy_mm")
    hover_tgt_xy = (float(raw_tgt[0]), float(raw_tgt[1])) if isinstance(raw_tgt, (list, tuple)) and len(raw_tgt) == 2 else None
    pick_res = execute_descend_and_pick(
        bus, ticks,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        object_height_mm=object_height_mm,
        object_width_mm=object_width_mm,
        roll_deg=roll_deg,
        target_xy_mm=hover_tgt_xy,
        fast_approach=True,
        abort_fn=abort_fn,
    )
    pick_res["elapsed_s"] = round(total_s + float(pick_res.get("elapsed_s", 0.0)), 2)
    pick_res["pick_xy_used_mm"] = hover_res.get("target_xy_mm")
    pick_res["jaw_shift_mm"] = hover_res.get("jaw_shift_mm")
    return pick_res
