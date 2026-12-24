"""标定原地轻放、高空越障精准投放与抓放一体运动原语（place_here / place_xy / pick_and_place_xy）。"""
from __future__ import annotations

import logging
import math
import time
from typing import Any, Callable

from so101.domain.handeye import eval_table_z
from so101.hardware.servo_bus import ServoBus
from so101.motion.cartesian_primitives import _clamp_xy

logger = logging.getLogger(__name__)


def _cp():
    """延迟解析 calibrated_pick 门面模块，确保单测对门面符号的 monkeypatch 透明生效。"""
    import so101.motion.calibrated_pick as _facade

    return _facade



def _release_gripper_fast(bus: ServoBus, abort: Callable[[], bool]) -> dict[str, Any]:
    """放置释放时全速松爪（兼容未声明 fast_release 参数的单测 mock）。"""
    fn = _cp().motion.execute_gripper
    try:
        return fn(bus, open_gripper=True, abort_fn=abort, fast_release=True)
    except TypeError:
        return fn(bus, open_gripper=True, abort_fn=abort)


def execute_place_here(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    place_height_mm: float = 28.0,
    roll_deg: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """就地轻放：保持当前水平位置 (x, y)，持物稳稳垂直下降到桌面附近 → 轻柔松爪 → 垂直抬升脱离。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = _cp().kinematics.fk_ticks(ticks)
    px, py = _clamp_xy(curr_pose["x_mm"], curr_pose["y_mm"])
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])

    local_z = eval_table_z(table_plane, px, py, surface_z_mm)
    rel_h = max(8.0, min(140.0, float(place_height_mm)))
    drop_z = min(_cp().kinematics.Z_MAX_MM, local_z + rel_h)
    retreat_z = min(_cp().kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + 100.0, drop_z + 65.0))

    ok_pre, err_pre, _ = _cp().preflight_cartesian_waypoints(
        [
            ("就地轻放点", px, py, drop_z, 90.0, use_roll),
            ("轻放抬离点", px, py, retreat_z, 85.0, use_roll),
        ],
        seed_ticks=ticks,
    )
    if not ok_pre:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": False,
            "placed": False,
            "error": err_pre,
            "achieved": curr_pose,
            "elapsed_s": 0.0,
        }

    total_s = 0.0
    blocked = False

    # 1. 持物笛卡尔直线慢降到贴近桌面高度（全程保持夹紧不提前张爪，落位即松爪无需拍照静置）
    try:
        ticks, dt, aborted, blk, _ = _cp()._move_cartesian_linear(
            bus, ticks,
            tx=px, ty=py, tz=drop_z,
            pitch_deg=90.0, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=5.5, settle_after_s=0.0,
        )
    except RuntimeError as exc:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": blocked,
            "placed": False,
            "holding": True,
            "error": str(exc),
            "achieved": _cp().kinematics.fk_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 2. 落稳后松开夹爪
    g_rel = _release_gripper_fast(bus, abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = _cp().motion.read_arm_ticks(bus, ticks)

    # 3. 纯垂直笛卡尔直线抬起离开物体，避免碰倒或碰滚（已释放后的退回微阻不视为放置失败，关闭重力积分防抽动）
    try:
        ticks, dt, aborted, _, _ = _cp()._move_cartesian_linear(
            bus, ticks,
            tx=px, ty=py, tz=retreat_z,
            pitch_deg=85.0, roll_deg=use_roll, keep_grip=False, abort=abort, timeout_s=5.0,
            settle_after_s=0.06,
            enable_gravity_trim=False,
        )
        total_s += dt
    except RuntimeError as exc:
        logger.warning("place_here 松爪后垂直回撤逆解失败（物体已释放）: %s", exc)
        aborted = False
    achieved = _cp().kinematics.fk_ticks(ticks)
    return {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": blocked,
        "placed": not aborted,
        "holding": False,
        "placed_xy_mm": [round(px, 1), round(py, 1)],
        "local_table_z_mm": round(local_z, 1),
        "drop_z_mm": round(drop_z, 1),
        "achieved": achieved,
        "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


def execute_place_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    place_x_mm: float,
    place_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    place_height_mm: float = 35.0,
    held_width_mm: float | None = None,
    held_height_mm: float | None = None,
    shaft_tip_drop_mm: float = 0.0,
    target_height_mm: float = 0.0,
    roll_deg: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
    refine_xy_callback: Callable[[], tuple[float, float, dict[str, Any] | None] | None] | None = None,
    post_release_scan_ticks: dict[int, int] | None = None,
    corridor_obstacle_z_mm: float | None = None,
) -> dict[str, Any]:
    """通用放置：自动按持物宽度补偿单动爪偏置，支持飞行与后台 3x 精读并行重叠，以及多子任务松爪后无缝融合回扫。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = _cp().kinematics.fk_ticks(ticks)
    dst_x, dst_y = _clamp_xy(place_x_mm, place_y_mm)
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])

    # 若未显式传入持物宽度，直接由当前 6 号夹爪舵机实时张开刻度估算被夹物体宽度
    eff_held_w = (
        float(held_width_mm)
        if held_width_mm is not None
        else _cp().kinematics.estimate_jaw_opening_mm(ticks.get(6, _cp().kinematics.gripper_close_tick()))
    )
    local_z = eval_table_z(table_plane, dst_x, dst_y, surface_z_mm)
    rel_h = max(8.0, min(175.0, float(place_height_mm)))
    eff_held_h = float(held_height_mm) if (held_height_mm is not None and float(held_height_mm) > 0.0) else 0.0
    extra_tip_drop = max(0.0, min(55.0, float(shaft_tip_drop_mm or 0.0)))
    held_bottom_drop = max(8.0, eff_held_w * 0.45, eff_held_h * 0.45) + extra_tip_drop
    # 全容器防撞沿 + 防高抛弹跳护栏：当目标开口高度 >= 20mm 时，既确保无论宽物还是高/长物底端至少高于口沿 8mm 不压倒容器，
    # 又限制过高自由落体导致圆滑小物体从杯口/框口弹飞
    if float(target_height_mm) >= 20.0:
        min_rim_clear_h = float(target_height_mm) + held_bottom_drop + 8.0
        max_rim_drop_h = float(target_height_mm) + held_bottom_drop + 42.0
        rel_h = max(min(175.0, min_rim_clear_h), min(rel_h, min(175.0, max_rim_drop_h)))
    elif extra_tip_drop > 0.5:
        rel_h = max(rel_h, min(175.0, 8.0 + extra_tip_drop))
    drop_z = min(_cp().kinematics.Z_MAX_MM, local_z + rel_h)
    # 实测被夹物体中心约位于指尖上方 min(18, W*0.25) mm（高空投放 pitch<90° 时消除指轴倾斜带来的向内偏移）
    grip_center_up_mm = min(18.0, eff_held_w * 0.25)
    dx, dy, place_shift = _cp().kinematics.compensate_single_jaw_xy(
        dst_x,
        dst_y,
        drop_z,
        object_width_mm=eff_held_w,
        pitch_deg=90.0,
        roll_deg=use_roll,
        seed_ticks=ticks,
        clearance_mm=0.0,
        grip_center_up_mm=grip_center_up_mm,
    )

    # 通用连续越障净空模型：由被夹物体宽度与高度共同推导指尖下方的真实悬垂长度，
    # 连续适配任意尺寸物体（薄件/圆球/高容器/堆叠块），不依赖特定物体硬编码；远端不可达时自动阶梯回退。
    held_protrusion_mm = max(15.0, eff_held_w * 0.50, eff_held_h * 0.58) + extra_tip_drop
    corridor_obs = float(corridor_obstacle_z_mm) if (corridor_obstacle_z_mm is not None and float(corridor_obstacle_z_mm) > 15.0) else 0.0
    corridor_clear_z = (local_z + corridor_obs + held_protrusion_mm + 22.0) if corridor_obs > 0.0 else 0.0
    min_clear_z = min(_cp().kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + 115.0, drop_z + 30.0))
    desired_clear_z = min(
        _cp().kinematics.Z_MAX_MM,
        max(
            min_clear_z,
            drop_z + held_protrusion_mm + 45.0,
            local_z + held_protrusion_mm + max(80.0, eff_held_h * 0.90),
            corridor_clear_z,
        ),
    )
    clear_z = min_clear_z
    ok_pre, err_pre = False, ""
    z_candidates = [desired_clear_z]
    z_step = desired_clear_z - 10.0
    while z_step > min_clear_z + 1.0:
        z_candidates.append(round(z_step, 1))
        z_step -= 10.0
    if not z_candidates or abs(z_candidates[-1] - min_clear_z) > 0.5:
        z_candidates.append(round(min_clear_z, 1))

    cur_x_c, cur_y_c = _clamp_xy(float(curr_pose["x_mm"]), float(curr_pose["y_mm"]))
    # 低空原地抬升阶段保持当前腕角（避免低空旋腕扫倒桌面长条物或邻近物体），抬至安全越障高度后再在空中转至放置腕角
    lift_roll = float(curr_pose["roll_deg"])
    for z_try in z_candidates:
        check_wps: list[tuple[str, float, float, float, float, float]] = []
        if curr_pose["z_mm"] < z_try - 10.0:
            check_wps.append(("抬升越障净空", cur_x_c, cur_y_c, z_try, 82.0, lift_roll))
        check_wps.append(("放置上方净空", dx, dy, z_try, 82.0, use_roll))
        check_wps.append(("放置释放高度", dx, dy, drop_z, 90.0, use_roll))
        ok_try, err_try, _ = _cp().preflight_cartesian_waypoints(check_wps, seed_ticks=ticks)
        if ok_try:
            clear_z = z_try
            ok_pre, err_pre = True, ""
            break
        err_pre = err_try
    if not ok_pre:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": False,
            "placed": False,
            "error": err_pre,
            "achieved": curr_pose,
            "elapsed_s": 0.0,
        }

    total_s = 0.0
    blocked = False

    # 1~2. 高空越障段：
    # 只要目标越障高度显著高于当前高度（> 20mm），先原地纯垂直爬升至 clear_z 再水平平移，
    # 通用杜绝任何高物体或跨容器任务因斜切拐角导致的侧撞；若当前已在安全高度则直接单段平移。
    need_vertical_lift_first = curr_pose["z_mm"] < (clear_z - 42.0)
    if need_vertical_lift_first:
        try:
            ticks, dt_up, ab_up, blk_up, _ = _cp()._move_cartesian_linear(
                bus,
                ticks,
                tx=cur_x_c,
                ty=cur_y_c,
                tz=clear_z,
                pitch_deg=82.0,
                roll_deg=lift_roll,
                keep_grip=True,
                abort=abort,
                timeout_s=4.5,
                settle_after_s=0.0,
                enable_gravity_trim=False,
            )
        except RuntimeError as exc:
            return {
                "ok": False,
                "unreachable": True,
                "aborted": False,
                "blocked": False,
                "placed": False,
                "holding": True,
                "error": str(exc),
                "achieved": _cp().kinematics.fk_ticks(ticks),
                "elapsed_s": round(total_s, 2),
            }
        total_s += dt_up
        blocked = blocked or blk_up
        if ab_up:
            return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    transit_targets: list[tuple[float, float, float, float]] = []
    if not need_vertical_lift_first and curr_pose["z_mm"] < clear_z - 22.0:
        transit_targets.append((cur_x_c, cur_y_c, clear_z, 82.0))
    transit_targets.append((dx, dy, clear_z, 82.0))

    transit_wps: list[dict[int, int]] = []
    seed = dict(ticks)
    grip_val = ticks.get(6, _cp().kinematics.gripper_open_tick())
    for wx, wy, wz, wp in transit_targets:
        sol, _, msg = _cp().kinematics.solve_ik_flexible_pitch(
            wx, wy, wz, preferred_pitch_deg=wp, roll_deg=use_roll, seed_ticks=seed
        )
        if sol is None:
            return {
                "ok": False,
                "unreachable": True,
                "aborted": False,
                "blocked": False,
                "placed": False,
                "holding": True,
                "error": f"放置越障路点 ({wx:.1f}, {wy:.1f}, {wz:.1f})mm 逆解不可达: {msg}",
                "achieved": _cp().kinematics.fk_ticks(ticks),
                "elapsed_s": 0.0,
            }
        wp_ticks = dict(seed)
        wp_ticks.update(sol)
        wp_ticks[6] = grip_val
        transit_wps.append(wp_ticks)
        seed = wp_ticks

    mr_transit = _cp().motion.execute_cartesian_path(
        bus,
        ticks,
        transit_wps,
        timeout_s=7.0,
        keep_vertical=False,
        abort_fn=abort,
        settle_after_s=0.0,
        blend_ticks=80,
        max_speed_rad_s=2.05,
        enable_gravity_trim=False,
    )
    ticks = dict(mr_transit.achieved_ticks)
    total_s += mr_transit.elapsed_s
    blocked = blocked or mr_transit.blocked
    if mr_transit.aborted:
        return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 越障到达杯口正上方前校验水平位置：仅水平偏离才保物中止，绝不斜降撞杯。
    # 高空平移按设计关闭重力微调防抽动，承重俯仰轴静差可能把 blocked 置位而指尖已水平到位；
    # 此类良性静差不应拒绝松爪，交由后续开启重力微调的纯垂直下探收敛并复核到位后再释放。
    above_pose = _cp().kinematics.fk_ticks(ticks)
    above_xy_err = math.hypot(above_pose["x_mm"] - dx, above_pose["y_mm"] - dy)
    if above_xy_err > 25.0:
        logger.warning(
            "放置高位平移未到位（blocked=%s, xy_err=%.1fmm），保持夹紧取消下探松爪",
            mr_transit.blocked,
            above_xy_err,
        )
        return {
            "ok": False,
            "aborted": False,
            "blocked": True,
            "placed": False,
            "holding": True,
            "destination_xy_mm": [round(dst_x, 1), round(dst_y, 1)],
            "placed_xy_mm": [round(dx, 1), round(dy, 1)],
            "jaw_shift_mm": [place_shift[0], place_shift[1]],
            "drop_z_mm": round(drop_z, 1),
            "clear_z_mm": round(clear_z, 1),
            "error": f"放置平移受阻未到位（水平偏差 {above_xy_err:.0f} 毫米），已保持夹紧防掉落",
            "achieved": above_pose,
            "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }

    # 2.5 并行精读收口：高空飞越期间后台 3x 精读已完成时，直接在安全高度接住修正后的目标中心（零空中干等）
    late_refine_meta: dict[str, Any] | None = None
    if refine_xy_callback is not None and not abort():
        try:
            cb_res = refine_xy_callback()
        except Exception:
            cb_res = None
        if cb_res is not None:
            ref_dst_x, ref_dst_y, late_refine_meta = cb_res
            ref_dst_x, ref_dst_y = _clamp_xy(ref_dst_x, ref_dst_y)
            ref_dx, ref_dy, ref_shift = _cp().kinematics.compensate_single_jaw_xy(
                ref_dst_x,
                ref_dst_y,
                drop_z,
                object_width_mm=eff_held_w,
                pitch_deg=90.0,
                roll_deg=use_roll,
                seed_ticks=ticks,
                clearance_mm=0.0,
                grip_center_up_mm=grip_center_up_mm,
            )
            corr_dist = math.hypot(ref_dx - dx, ref_dy - dy)
            if 1.0 <= corr_dist <= 45.0:
                dst_x, dst_y = ref_dst_x, ref_dst_y
                dx, dy, place_shift = ref_dx, ref_dy, ref_shift
                # 修正量较大（>12mm）时先在高空 clear_z 横移到位，再纯垂直降落，绝不斜切撞杯沿
                if corr_dist > 12.0:
                    sol_adj, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                        dx, dy, clear_z, preferred_pitch_deg=82.0, roll_deg=use_roll, seed_ticks=ticks
                    )
                    if sol_adj is not None:
                        adj_wp = dict(ticks)
                        adj_wp.update(sol_adj)
                        adj_wp[6] = grip_val
                        mr_adj = _cp().motion.execute_cartesian_path(
                            bus,
                            ticks,
                            [adj_wp],
                            timeout_s=3.0,
                            keep_vertical=False,
                            abort_fn=abort,
                            settle_after_s=0.0,
                            enable_gravity_trim=False,
                        )
                        ticks = dict(mr_adj.achieved_ticks)
                        total_s += mr_adj.elapsed_s
                        if mr_adj.aborted:
                            return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 3. 到达正上方后再纯垂直直线降到释放高度（零水平横扫，绝不侧撞杯沿）
    # 敞口容器高空投放关闭终点重力积分微调，到位即全速松爪，省去 0.5~1.0s 悬空微调顿挫
    is_container_drop = float(target_height_mm) >= 15.0 or rel_h >= 35.0
    try:
        ticks, dt, aborted, blk, _ = _cp()._move_cartesian_linear(
            bus,
            ticks,
            tx=dx,
            ty=dy,
            tz=drop_z,
            pitch_deg=90.0,
            roll_deg=use_roll,
            keep_grip=True,
            abort=abort,
            timeout_s=5.0,
            settle_after_s=0.0 if is_container_drop else 0.02,
            max_speed_rad_s=2.05 if is_container_drop else 1.55,
            enable_gravity_trim=(not is_container_drop),
        )
    except RuntimeError as exc:
        return {
            "ok": False,
            "unreachable": True,
            "aborted": False,
            "blocked": False,
            "placed": False,
            "holding": True,
            "error": str(exc),
            "achieved": _cp().kinematics.fk_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    arrived_pose = _cp().kinematics.fk_ticks(ticks)
    xy_err_mm = math.hypot(arrived_pose["x_mm"] - dx, arrived_pose["y_mm"] - dy)
    z_above_drop_mm = float(arrived_pose["z_mm"]) - float(drop_z)
    stuck_high = bool(blk) and z_above_drop_mm > 35.0
    if xy_err_mm > 25.0 or stuck_high:
        logger.warning(
            "放置垂直下探受阻或偏离（blocked=%s, xy_err=%.1fmm, z_above_drop=%.1fmm），保持夹紧取消松爪",
            blk,
            xy_err_mm,
            z_above_drop_mm,
        )
        return {
            "ok": False,
            "aborted": False,
            "blocked": True,
            "placed": False,
            "holding": True,
            "destination_xy_mm": [round(dst_x, 1), round(dst_y, 1)],
            "placed_xy_mm": [round(dx, 1), round(dy, 1)],
            "jaw_shift_mm": [place_shift[0], place_shift[1]],
            "drop_z_mm": round(drop_z, 1),
            "clear_z_mm": round(clear_z, 1),
            "error": f"放置下探未到位（水平偏差 {xy_err_mm:.0f} 毫米），已保持夹紧防掉落",
            "achieved": arrived_pose,
            "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }

    # 4. 松爪释放
    g_rel = _release_gripper_fast(bus, abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = _cp().motion.read_arm_ticks(bus, ticks)

    # 5. 松爪后抬离：
    # - 若多子任务还有下一物体需要回扫描位（post_release_scan_ticks），将“脱离容器口沿 + 精准回扫描位”融合为单次连续轨迹，
    #   省去中途刹停与二次起飞耗时；
    # - 否则仅垂直抬升到杯口上方 +25mm 方便末帧俯拍确认落位。
    retreat_z = min(clear_z, drop_z + 25.0)
    returned_to_scan = False
    if post_release_scan_ticks is not None and not abort():
        retreat_clear_z = min(_cp().kinematics.Z_MAX_MM, max(retreat_z, drop_z + 32.0))
        sol_ret, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
            dx, dy, retreat_clear_z, preferred_pitch_deg=82.0, roll_deg=use_roll, seed_ticks=ticks
        )
        scan_wp = dict(post_release_scan_ticks)
        scan_wp[6] = ticks.get(6, _cp().kinematics.gripper_open_tick())
        fuse_wps: list[dict[int, int]] = []
        if sol_ret is not None:
            ret_wp = dict(ticks)
            ret_wp.update(sol_ret)
            ret_wp[6] = scan_wp[6]
            fuse_wps.append(ret_wp)
        fuse_wps.append(scan_wp)
        mr_ret = _cp().motion.execute_cartesian_path(
            bus,
            ticks,
            fuse_wps,
            timeout_s=6.5,
            keep_vertical=False,
            abort_fn=abort,
            settle_after_s=0.14,
            blend_ticks=110,
            max_speed_rad_s=2.25,
            enable_gravity_trim=True,
        )
        ticks = dict(mr_ret.achieved_ticks)
        total_s += mr_ret.elapsed_s
        aborted = mr_ret.aborted
        returned_to_scan = (not aborted) and (not mr_ret.blocked)
    else:
        try:
            ticks, dt, aborted, _, _ = _cp()._move_cartesian_linear(
                bus, ticks,
                tx=dx, ty=dy, tz=retreat_z,
                pitch_deg=85.0, roll_deg=use_roll, keep_grip=False, abort=abort, timeout_s=5.0,
                settle_after_s=0.02,
                enable_gravity_trim=False,
            )
            total_s += dt
        except RuntimeError as exc:
            logger.warning("place_xy 松爪后垂直回撤逆解失败（物体已释放）: %s", exc)
            aborted = False
    achieved = _cp().kinematics.fk_ticks(ticks)
    # 越障平移与垂直下探均已校验到位并完成松爪释放，前期垂直爬升阶段若有瞬时微阻（blk_up）不视为放置受阻
    out_pl: dict[str, Any] = {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": False,
        "placed": not aborted,
        "holding": False,
        "at_scan_pose": returned_to_scan,
        "destination_xy_mm": [round(dst_x, 1), round(dst_y, 1)],
        "placed_xy_mm": [round(dx, 1), round(dy, 1)],
        "jaw_shift_mm": [place_shift[0], place_shift[1]],
        "drop_z_mm": round(drop_z, 1),
        "clear_z_mm": round(clear_z, 1),
        "release_pose": arrived_pose,
        "release_xy_err_mm": round(xy_err_mm, 1),
        "achieved": achieved,
        "joints_deg": _cp().kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }
    if blocked:
        out_pl["climb_blocked"] = True
    if late_refine_meta is not None:
        out_pl["_late_refine_meta"] = late_refine_meta
    return out_pl


def execute_pick_and_place_xy(
    bus: ServoBus,
    curr_ticks: dict[int, int],
    *,
    pick_x_mm: float,
    pick_y_mm: float,
    place_x_mm: float,
    place_y_mm: float,
    surface_z_mm: float = 0.0,
    table_plane: list[float] | None = None,
    object_height_mm: float = 25.0,
    object_width_mm: float = 25.0,
    place_height_mm: float = 35.0,
    place_z_mm: float | None = None,
    roll_deg: float = 0.0,
    scan_ticks: dict[int, int] | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """通用确定性抓放流程：单动爪居中抓起 → 持物验证 → 居中放置释放 → 退回扫描位。"""
    abort = abort_fn or (lambda: False)
    pick_res = _cp().execute_pick_xy(
        bus, curr_ticks,
        pick_x_mm=pick_x_mm,
        pick_y_mm=pick_y_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        object_height_mm=object_height_mm,
        object_width_mm=object_width_mm,
        roll_deg=roll_deg,
        abort_fn=abort,
    )
    total_s = float(pick_res.get("elapsed_s", 0.0))
    if pick_res.get("aborted") or not pick_res.get("holding"):
        return {**pick_res, "placed": False}

    ticks = _cp().motion.read_arm_ticks(bus, curr_ticks)
    local_place_z = eval_table_z(table_plane, place_x_mm, place_y_mm, surface_z_mm)
    eff_place_h = (
        float(place_z_mm) - local_place_z
        if place_z_mm is not None
        else float(place_height_mm)
    )
    place_res = _cp().execute_place_xy(
        bus, ticks,
        place_x_mm=place_x_mm,
        place_y_mm=place_y_mm,
        surface_z_mm=surface_z_mm,
        table_plane=table_plane,
        place_height_mm=eff_place_h,
        held_width_mm=object_width_mm,
        roll_deg=roll_deg,
        abort_fn=abort,
    )
    total_s += float(place_res.get("elapsed_s", 0.0))
    if place_res.get("aborted"):
        return {**place_res, "elapsed_s": round(total_s, 2)}

    ticks = _cp().motion.read_arm_ticks(bus, ticks)
    if scan_ticks:
        _, mr_home = _cp().motion.safe_move_to_preset(
            bus, ticks, scan_ticks, abort_fn=abort, enable_gravity_trim=True, settle_after_s=0.14
        )
        ticks = dict(mr_home.achieved_ticks)
        total_s += mr_home.elapsed_s

    return {
        "ok": True,
        "holding": False,
        "placed": True,
        "picked_xy": pick_res.get("pick_xy_used_mm"),
        "placed_xy": place_res.get("placed_xy_mm"),
        "achieved": _cp().kinematics.fk_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }
