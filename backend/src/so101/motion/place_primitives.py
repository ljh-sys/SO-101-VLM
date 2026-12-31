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



def _release_gripper_fast(
    bus: ServoBus,
    abort: Callable[[], bool],
    *,
    early_release_ticks: int | None = None,
) -> dict[str, Any]:
    """放置释放时全速松爪；敞口容器支持张开过脱物阈值后即刻交接垂直撤离，由舵机在抬升期间后台完成剩余张爪。"""
    fn = _cp().motion.execute_gripper
    if early_release_ticks is not None:
        try:
            return fn(
                bus,
                open_gripper=True,
                abort_fn=abort,
                fast_release=True,
                early_release_ticks=early_release_ticks,
            )
        except TypeError:
            pass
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
            pitch_deg=90.0, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=5.5,
            settle_after_s=0.0,
            max_speed_rad_s=1.95,
            maintain_grip=True,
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
            settle_after_s=0.0,
            max_speed_rad_s=2.85,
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


def _compute_far_drop_ff(
    dx: float,
    dy: float,
    drop_z: float,
    clear_z: float,
    *,
    is_container_drop: bool,
) -> tuple[float, float, float, bool]:
    """远端容器投放重力下垂前馈补偿（r > 250mm）：按实测径向短少与 Z 下垂直接外延落点，免除到位后二次蠕动且直达容器中心。"""
    r = math.hypot(dx, dy)
    far_container_drop = bool(is_container_drop and r > 250.0)
    if not far_container_drop:
        return dx, dy, drop_z, False
    excess_r = max(0.0, r - 250.0)
    ff_r = min(17.5, 4.0 + excess_r * 0.16)
    if r > 360.0:
        ff_r *= max(0.0, (390.0 - r) / 30.0)
    ff_dx, ff_dy = _clamp_xy(dx + ff_r * (dx / r), dy + ff_r * (dy / r), drop_z)
    # 实测 r=330~360mm 满臂展持物投放时，原有 12.5mm 上抬仍残留 6~7mm Z 向下垂；超远端追加分段补偿消除擦框沿
    ff_z = min(19.5, 2.0 + excess_r * 0.13 + max(0.0, r - 295.0) * 0.15)
    z_cap = min(_cp().kinematics.Z_MAX_MM, clear_z - 5.0)
    ff_drop_z = min(z_cap, drop_z + ff_z) if z_cap >= drop_z else drop_z
    return ff_dx, ff_dy, ff_drop_z, True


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
    post_pick_verify_fn: Callable[[], tuple[bool, int | None, int | None]] | None = None,
    slip_return_scan_ticks: dict[int, int] | None = None,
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
        max_rim_drop_h = float(target_height_mm) + held_bottom_drop + 18.0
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
    # 若仅因单动爪偏移把外缘容器落点微推出三维球形包络（<=18mm），柔和回拉至安全球形包络内，
    # 杜绝 0.1mm 边界抖动导致抓放接力空中断链（需多等 3s+ 重调 place_pixel）
    ok_env_drop, _ = _cp().kinematics.check_spherical_reach(dx, dy, drop_z, margin_mm=10.0)
    if not ok_env_drop:
        clamped_dx, clamped_dy = _clamp_xy(dx, dy, drop_z)
        pull_mm = math.hypot(clamped_dx - dx, clamped_dy - dy)
        ok_env_clamped, _ = _cp().kinematics.check_spherical_reach(clamped_dx, clamped_dy, drop_z, margin_mm=10.0)
        if ok_env_clamped and pull_mm <= 18.0:
            dx, dy = clamped_dx, clamped_dy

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

    is_container_drop = float(target_height_mm) >= 15.0 or rel_h >= 35.0
    fuse_transit_and_drop = (refine_xy_callback is None) and is_container_drop
    need_vertical_lift_first = curr_pose["z_mm"] < (clear_z - 42.0)

    def _handle_post_pick_slip(cur_t: dict[int, int], elapsed_so_far: float, g_tick: int | None, g_load: int | None) -> dict[str, Any]:
        ret_scan = False
        ab_slip = False
        t_now = dict(cur_t)
        tot = float(elapsed_so_far)
        if slip_return_scan_ticks is not None and not abort():
            scan_tgt = {int(k): int(v) for k, v in slip_return_scan_ticks.items()}
            scan_tgt[6] = int(slip_return_scan_ticks.get(6, _cp().kinematics.gripper_close_tick()))
            _, mr_slip = _cp().motion.safe_move_to_preset(
                bus,
                t_now,
                scan_tgt,
                abort_fn=abort,
                enable_gravity_trim=True,
                settle_after_s=0.10,
                max_speed_rad_s=2.85,
            )
            t_now = dict(mr_slip.achieved_ticks)
            tot += float(mr_slip.elapsed_s)
            ab_slip = bool(mr_slip.aborted)
            ret_scan = (not ab_slip) and (not mr_slip.blocked)
        rep_tick = g_tick if g_tick is not None else t_now.get(6)
        return {
            "ok": False,
            "aborted": ab_slip,
            "blocked": False,
            "placed": False,
            "holding": False,
            "holding_pre_lift": True,
            "slipped_after_lift": True,
            "failure_tag": "empty_grasp",
            "gripper_tick": rep_tick,
            "gripper_pct": _cp().kinematics.gripper_tick_to_pct(rep_tick) if rep_tick is not None else None,
            "gripper_load": g_load,
            **({"returned_to_scan": True, "at_scan_pose": True} if ret_scan else {}),
            "reason": "抬升中物体滑落，已回扫描位重试" if ret_scan else "抬升中物体滑落，需重新对准抓取",
            "achieved": _cp().kinematics.fk_ticks(t_now),
            "joints_deg": _cp().kinematics.joints_deg_from_ticks(t_now),
            "elapsed_s": round(tot, 2),
        }

    # 1~2. 高空越障段：
    # - 融合模式（fuse_transit_and_drop=True）：把低空垂直爬升直接作为首路点（保持当前 lift_roll + 紧融合半径 25 ticks），
    #   垂直脱离桌面/近旁物体后再在高空顺滑横飞、同步转腕至 use_roll 并下切至容器中心，彻底消除空中两次刹停；
    #   若带 post_pick_verify_fn（来自抓放连续融合），则在离地 ~45mm 处插入纯垂直验证路点在线复核持物，滑落则当场中断投放；
    # - 非融合模式：若当前远低于 clear_z 仍先纯垂直爬升再平移。
    climb_fused = False
    transit_wps: list[dict[int, int]] = []
    transit_blends: list[int] = []
    transit_speeds: list[float] = []
    verify_wp_idx: int | None = None
    seed = dict(ticks)
    grip_val = ticks.get(6, _cp().kinematics.gripper_open_tick())

    if need_vertical_lift_first and fuse_transit_and_drop:
        if post_pick_verify_fn is not None and float(curr_pose["z_mm"]) < clear_z - 55.0:
            verify_z = min(clear_z - 12.0, float(curr_pose["z_mm"]) + 45.0)
            sol_ver, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
                cur_x_c, cur_y_c, verify_z, preferred_pitch_deg=85.0, roll_deg=lift_roll, seed_ticks=seed
            )
            if sol_ver is not None:
                wp_ver = {**seed, **sol_ver, 6: grip_val}
                transit_wps.append(wp_ver)
                transit_blends.append(45)
                transit_speeds.append(2.45)
                verify_wp_idx = len(transit_wps) - 1
                seed = wp_ver
        sol_climb, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
            cur_x_c, cur_y_c, clear_z, preferred_pitch_deg=82.0, roll_deg=lift_roll, seed_ticks=seed
        )
        if sol_climb is not None:
            wp_climb = {**seed, **sol_climb, 6: grip_val}
            transit_wps.append(wp_climb)
            transit_blends.append(25)
            transit_speeds.append(2.75 if verify_wp_idx is not None else 2.55)
            if post_pick_verify_fn is not None and verify_wp_idx is None:
                verify_wp_idx = len(transit_wps) - 1
            seed = wp_climb
            climb_fused = True

    if need_vertical_lift_first and not climb_fused:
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
                max_speed_rad_s=2.65,
                enable_gravity_trim=False,
                maintain_grip=True,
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
        if post_pick_verify_fn is not None:
            ok_v, tick_v, load_v = post_pick_verify_fn()
            if not ok_v:
                return _handle_post_pick_slip(ticks, total_s, tick_v, load_v)
            post_pick_verify_fn = None
        seed = dict(ticks)
        grip_val = ticks.get(6, _cp().kinematics.gripper_open_tick())

    transit_targets: list[tuple[float, float, float, float, float, int]] = []
    if not need_vertical_lift_first and curr_pose["z_mm"] < clear_z - 22.0:
        transit_targets.append((cur_x_c, cur_y_c, clear_z, 82.0, lift_roll, 25))
    # 抵达高容器正上方采用较紧融合半径（30 ticks），确保先水平完全越过容器口沿再向下落位，绝不斜切擦边
    over_blend = 30 if float(target_height_mm) >= 15.0 else 40
    transit_targets.append((dx, dy, clear_z, 82.0, use_roll, over_blend))

    for wx, wy, wz, wp, wroll, wblend in transit_targets:
        sol, _, msg = _cp().kinematics.solve_ik_flexible_pitch(
            wx, wy, wz, preferred_pitch_deg=wp, roll_deg=wroll, seed_ticks=seed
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
        transit_blends.append(wblend)
        transit_speeds.append(2.75)
        if post_pick_verify_fn is not None and verify_wp_idx is None and not need_vertical_lift_first and wz == clear_z and wx == cur_x_c and wy == cur_y_c:
            verify_wp_idx = len(transit_wps) - 1
        seed = wp_ticks

    late_refine_meta: dict[str, Any] | None = None
    blk = False
    ff_dx, ff_dy, ff_drop_z = dx, dy, drop_z

    if fuse_transit_and_drop:
        # 无需等待后台精读的敞口容器投放：将垂直离地复核/越障爬升/高空横飞转腕与前馈补偿垂降融合为单次连续轨迹，
        # 低位垂直爬升与容器上方拐点使用紧融合半径保净空防碰沿，全程零空中刹停。
        ff_dx, ff_dy, ff_drop_z, far_container_drop = _compute_far_drop_ff(
            dx, dy, drop_z, clear_z, is_container_drop=True
        )
        drop_sol, _, drop_msg = _cp().kinematics.solve_ik_flexible_pitch(
            ff_dx, ff_dy, ff_drop_z, preferred_pitch_deg=90.0, roll_deg=use_roll, seed_ticks=seed
        )
        if drop_sol is None and far_container_drop:
            half_dx, half_dy = round(0.5 * (dx + ff_dx), 1), round(0.5 * (dy + ff_dy), 1)
            half_z = round(0.5 * (drop_z + ff_drop_z), 1)
            drop_sol, _, drop_msg = _cp().kinematics.solve_ik_flexible_pitch(
                half_dx, half_dy, half_z, preferred_pitch_deg=90.0, roll_deg=use_roll, seed_ticks=seed
            )
            if drop_sol is not None:
                ff_dx, ff_dy, ff_drop_z = half_dx, half_dy, half_z
            else:
                ff_dx, ff_dy, ff_drop_z = dx, dy, drop_z
                drop_sol, _, drop_msg = _cp().kinematics.solve_ik_flexible_pitch(
                    dx, dy, drop_z, preferred_pitch_deg=90.0, roll_deg=use_roll, seed_ticks=seed
                )
        if drop_sol is None:
            return {
                "ok": False,
                "unreachable": True,
                "aborted": False,
                "blocked": False,
                "placed": False,
                "holding": True,
                "error": f"放置释放路点 ({ff_dx:.1f}, {ff_dy:.1f}, {ff_drop_z:.1f})mm 逆解不可达: {drop_msg}",
                "achieved": _cp().kinematics.fk_ticks(ticks),
                "elapsed_s": round(total_s, 2),
            }
        drop_wp = dict(seed)
        drop_wp.update(drop_sol)
        drop_wp[6] = grip_val
        fused_wps = [*transit_wps, drop_wp]
        fused_blends = [*transit_blends, 16]
        fused_speeds = [*transit_speeds, 2.75]
        verify_state: dict[str, Any] = {"done": False, "slipped": False, "tick": None, "load": None}
        if post_pick_verify_fn is not None and verify_wp_idx is None:
            ok_v0, tick_v0, load_v0 = post_pick_verify_fn()
            verify_state["done"] = True
            if not ok_v0:
                return _handle_post_pick_slip(ticks, total_s, tick_v0, load_v0)

        def _on_wp_reached(reached_idx: int, _pos: dict[int, int]) -> bool:
            if post_pick_verify_fn is None or verify_wp_idx is None or verify_state["done"]:
                return True
            if reached_idx == verify_wp_idx:
                verify_state["done"] = True
                ok_v, tick_v, load_v = post_pick_verify_fn()
                verify_state["tick"] = tick_v
                verify_state["load"] = load_v
                if not ok_v:
                    verify_state["slipped"] = True
                    return False
            return True

        fused_extra_kw: dict[str, Any] = {
            "waypoint_blends": fused_blends,
        }
        if post_pick_verify_fn is not None and verify_wp_idx is not None:
            fused_extra_kw["waypoint_speeds"] = fused_speeds
            fused_extra_kw["on_waypoint_reached"] = _on_wp_reached
        try:
            mr_fused = _cp().motion.execute_cartesian_path(
                bus,
                ticks,
                fused_wps,
                timeout_s=7.5 if not climb_fused else 9.5,
                keep_vertical=False,
                abort_fn=abort,
                settle_after_s=0.0,
                blend_ticks=40,
                max_speed_rad_s=fused_speeds[0] if fused_speeds else 2.75,
                enable_gravity_trim=False,
                maintain_grip=True,
                **fused_extra_kw,
            )
        except TypeError:
            mr_fused = _cp().motion.execute_cartesian_path(
                bus,
                ticks,
                fused_wps,
                timeout_s=7.5 if not climb_fused else 9.5,
                keep_vertical=False,
                abort_fn=abort,
                settle_after_s=0.0,
                blend_ticks=40,
                max_speed_rad_s=2.75,
                enable_gravity_trim=False,
                maintain_grip=True,
                waypoint_blends=fused_blends,
            )
        ticks = dict(mr_fused.achieved_ticks)
        total_s += mr_fused.elapsed_s
        blk = mr_fused.blocked
        blocked = blocked or blk
        if mr_fused.aborted:
            return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
        if verify_state["slipped"]:
            return _handle_post_pick_slip(ticks, total_s, verify_state["tick"], verify_state["load"])
    else:
        if post_pick_verify_fn is not None:
            ok_v_nf, tick_v_nf, load_v_nf = post_pick_verify_fn()
            if not ok_v_nf:
                return _handle_post_pick_slip(ticks, total_s, tick_v_nf, load_v_nf)
        transit_speed = 2.75 if is_container_drop else 1.95
        mr_transit = _cp().motion.execute_cartesian_path(
            bus,
            ticks,
            transit_wps,
            timeout_s=7.0,
            keep_vertical=False,
            abort_fn=abort,
            settle_after_s=0.0,
            blend_ticks=80,
            max_speed_rad_s=transit_speed,
            enable_gravity_trim=False,
            maintain_grip=True,
        )
        ticks = dict(mr_transit.achieved_ticks)
        total_s += mr_transit.elapsed_s
        blocked = blocked or mr_transit.blocked
        if mr_transit.aborted:
            return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

        # 越障到达杯口正上方前校验水平位置：仅水平偏离才保物中止，绝不斜降撞杯。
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
                                max_speed_rad_s=transit_speed,
                                enable_gravity_trim=False,
                                maintain_grip=True,
                            )
                            ticks = dict(mr_adj.achieved_ticks)
                            total_s += mr_adj.elapsed_s
                            if mr_adj.aborted:
                                return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

        # 3. 到达正上方后再纯垂直直线降到释放高度（零水平横扫，绝不侧撞杯沿）
        # 敞口容器投放（近端与远端）均关闭重力积分防二次蹭动，远端由前馈偏移直接到位；仅精准平桌轻放开启重力积分
        ff_dx, ff_dy, ff_drop_z, far_container_drop = _compute_far_drop_ff(
            dx, dy, drop_z, clear_z, is_container_drop=is_container_drop
        )
        drop_speed = 2.75 if is_container_drop else 1.95
        try:
            ticks, dt, aborted, blk, _ = _cp()._move_cartesian_linear(
                bus,
                ticks,
                tx=ff_dx,
                ty=ff_dy,
                tz=ff_drop_z,
                pitch_deg=90.0,
                roll_deg=use_roll,
                keep_grip=True,
                abort=abort,
                timeout_s=5.0,
                settle_after_s=0.0 if is_container_drop else 0.02,
                max_speed_rad_s=drop_speed,
                enable_gravity_trim=(not is_container_drop),
                maintain_grip=True,
            )
        except RuntimeError as exc:
            if far_container_drop:
                ff_dx, ff_dy, ff_drop_z = dx, dy, drop_z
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
                        settle_after_s=0.0,
                        max_speed_rad_s=drop_speed,
                        enable_gravity_trim=False,
                        maintain_grip=True,
                    )
                except RuntimeError as exc2:
                    return {
                        "ok": False,
                        "unreachable": True,
                        "aborted": False,
                        "blocked": False,
                        "placed": False,
                        "holding": True,
                        "error": str(exc2),
                        "achieved": _cp().kinematics.fk_ticks(ticks),
                        "elapsed_s": round(total_s, 2),
                    }
            else:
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
    radial_shortfall_mm = math.hypot(dx, dy) - math.hypot(float(arrived_pose["x_mm"]), float(arrived_pose["y_mm"]))
    z_above_drop_mm = float(arrived_pose["z_mm"]) - float(drop_z)
    stuck_high = bool(blk) and z_above_drop_mm > 35.0
    # 远端/重载容器投放若一次性前馈后仍向底座侧短少 > 8.5mm（且未遇阻），补发一拍直推微调避免落在容器近边
    if (
        is_container_drop
        and (not blk)
        and (not stuck_high)
        and (not abort())
        and radial_shortfall_mm > 8.5
        and 9.0 < xy_err_mm <= 24.5
    ):
        corr_x, corr_y = _clamp_xy(
            dx + (dx - float(arrived_pose["x_mm"])) * 0.55,
            dy + (dy - float(arrived_pose["y_mm"])) * 0.55,
            drop_z,
        )
        z_cap_corr = min(_cp().kinematics.Z_MAX_MM, clear_z - 4.0)
        corr_z = min(z_cap_corr, drop_z + max(0.0, drop_z - float(arrived_pose["z_mm"])) * 0.80) if z_cap_corr >= drop_z else drop_z
        sol_corr, _, _ = _cp().kinematics.solve_ik_flexible_pitch(
            corr_x, corr_y, corr_z, preferred_pitch_deg=90.0, roll_deg=use_roll, seed_ticks=ticks
        )
        if sol_corr is not None:
            corr_wp = dict(ticks)
            corr_wp.update(sol_corr)
            corr_wp[6] = ticks.get(6, grip_val)
            mr_corr = _cp().motion.execute_cartesian_path(
                bus,
                ticks,
                [corr_wp],
                timeout_s=1.0,
                keep_vertical=False,
                abort_fn=abort,
                settle_after_s=0.0,
                max_speed_rad_s=1.8,
                enable_gravity_trim=False,
                maintain_grip=True,
            )
            ticks = dict(mr_corr.achieved_ticks)
            total_s += mr_corr.elapsed_s
            if mr_corr.aborted:
                return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": _cp().kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
            arrived_pose = _cp().kinematics.fk_ticks(ticks)
            xy_err_mm = math.hypot(arrived_pose["x_mm"] - dx, arrived_pose["y_mm"] - dy)
            z_above_drop_mm = float(arrived_pose["z_mm"]) - float(drop_z)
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

    # 4. 松爪释放：敞口容器投放使用 early_release_ticks 重叠释放（张开过脱物安全行程后立刻垂直抬升，
    #    剩余张爪行程由舵机 MCU 在抬升途中并行完成），彻底省去 0.5s 原地等爪张满的停顿
    early_rel_ticks = (
        min(420, max(300, int(round(eff_held_w * 5.5))))
        if is_container_drop
        else None
    )
    g_rel = _release_gripper_fast(bus, abort, early_release_ticks=early_rel_ticks)
    total_s += float(g_rel["elapsed_s"])
    ticks = _cp().motion.read_arm_ticks(bus, ticks)

    # 5. 松爪后空爪口沿安全垂直撤离 + 无停顿融合回扫描位：
    # - 松爪后夹爪已空（不再悬垂物体），高容器只需严格高于口沿 40mm（不再叠加 drop_z+24mm），免去无效高爬；
    # - 带 post_release_scan_ticks 时以紧半径 blend_ticks=25 将 [ret_wp, scan_wp] 融合为单次连续轨迹，
    #   严格垂直越过口沿后再平滑转向扫描位，彻底消除顶部停顿；若全部垂直候选点逆解失败仍严禁横扫撞沿。
    rim_z = local_z + max(0.0, float(target_height_mm))
    is_elevated_target = float(target_height_mm) >= 15.0
    if is_elevated_target:
        safe_rim_z = min(
            _cp().kinematics.Z_MAX_MM,
            rim_z + 40.0,
        )
        fallback_zs = [
            min(_cp().kinematics.Z_MAX_MM, rim_z + 30.0),
            min(_cp().kinematics.Z_MAX_MM, rim_z + 22.0),
        ]
    else:
        safe_rim_z = min(
            _cp().kinematics.Z_MAX_MM,
            max(drop_z + 24.0, local_z + 32.0),
        )
        fallback_zs = [
            min(_cp().kinematics.Z_MAX_MM, max(drop_z + 18.0, local_z + 24.0)),
            min(_cp().kinematics.Z_MAX_MM, drop_z + 14.0),
        ]

    r_ret = math.hypot(dx, dy)
    ret_ff_z = min(32.0, 10.0 + (r_ret - 245.0) * 0.45) if (is_elevated_target and r_ret > 245.0) else 0.0

    post_rel_pose = _cp().kinematics.fk_ticks(ticks)
    cur_z_after_rel = float(post_rel_pose["z_mm"])
    retreat_z_used = max(cur_z_after_rel, safe_rim_z)
    returned_to_scan = False
    aborted = False
    lifted_clear = cur_z_after_rel >= (safe_rim_z - 4.0)

    retreat_candidates: list[float] = []
    if not lifted_clear:
        # 优先尝试远端下垂前馈抬高后的安全高度（r > 255mm 时），再回退 safe_rim_z 与降级高度阶梯
        boosted_rim_z = min(_cp().kinematics.Z_MAX_MM, safe_rim_z + ret_ff_z) if ret_ff_z > 0.5 else safe_rim_z
        ordered_cands = ([boosted_rim_z] if boosted_rim_z > safe_rim_z + 0.5 else []) + [safe_rim_z] + sorted(
            [float(fz) for fz in fallback_zs if float(fz) < safe_rim_z - 0.5],
            reverse=True,
        )
        for cand in ordered_cands:
            cand_c = min(_cp().kinematics.Z_MAX_MM, float(cand))
            if cand_c <= cur_z_after_rel + 2.0:
                continue
            if all(abs(cand_c - prev) > 0.5 for prev in retreat_candidates):
                retreat_candidates.append(cand_c)

    if post_release_scan_ticks is not None and not abort():
        # 使用全张 open_tick（而非 ticks[6]）作为回撤/回扫夹爪目标，确保 early_release 重叠撤离期间 J6 顺滑完成剩余张爪
        open_g = _cp().kinematics.gripper_open_tick()
        scan_wp = dict(post_release_scan_ticks)
        scan_wp[6] = open_g
        if lifted_clear:
            mr_ret = _cp().motion.execute_cartesian_path(
                bus,
                ticks,
                [scan_wp],
                timeout_s=6.5,
                keep_vertical=False,
                abort_fn=abort,
                settle_after_s=0.10,
                blend_ticks=25,
                max_speed_rad_s=2.90,
                enable_gravity_trim=True,
            )
            ticks = dict(mr_ret.achieved_ticks)
            total_s += mr_ret.elapsed_s
            aborted = mr_ret.aborted
            returned_to_scan = (not aborted) and (not mr_ret.blocked)
        else:
            ret_wp: dict[int, int] | None = None
            ret_cand_z: float | None = None
            for cand_z in retreat_candidates:
                sol_ret, _, msg_ret = _cp().kinematics.solve_ik_flexible_pitch(
                    dx, dy, cand_z, preferred_pitch_deg=82.0, roll_deg=use_roll, seed_ticks=ticks
                )
                if sol_ret is not None:
                    ret_wp = dict(ticks)
                    ret_wp.update(sol_ret)
                    ret_wp[6] = open_g
                    ret_cand_z = cand_z
                    break
                logger.warning(
                    "place_xy 松爪后垂直回撤至 %.1f 毫米逆解不可达，尝试降级净空: %s",
                    cand_z,
                    msg_ret,
                )
            if ret_wp is not None and ret_cand_z is not None:
                mr_ret = _cp().motion.execute_cartesian_path(
                    bus,
                    ticks,
                    [ret_wp, scan_wp],
                    timeout_s=6.5,
                    keep_vertical=False,
                    abort_fn=abort,
                    settle_after_s=0.10,
                    blend_ticks=25,
                    max_speed_rad_s=2.90,
                    enable_gravity_trim=True,
                    waypoint_blends=[25, 16],
                )
                ticks = dict(mr_ret.achieved_ticks)
                total_s += mr_ret.elapsed_s
                aborted = mr_ret.aborted
                returned_to_scan = (not aborted) and (not mr_ret.blocked)
                retreat_z_used = ret_cand_z
                lifted_clear = True
            elif is_elevated_target:
                logger.warning(
                    "place_xy 未能垂直脱离容器口沿（当前高度 %.1f 毫米，安全高度 %.1f 毫米），取消直接横移回扫描位以防撞沿",
                    cur_z_after_rel,
                    safe_rim_z,
                )
                retreat_z_used = cur_z_after_rel
                returned_to_scan = False
            else:
                mr_ret = _cp().motion.execute_cartesian_path(
                    bus,
                    ticks,
                    [scan_wp],
                    timeout_s=6.5,
                    keep_vertical=False,
                    abort_fn=abort,
                    settle_after_s=0.10,
                    blend_ticks=25,
                    max_speed_rad_s=2.90,
                    enable_gravity_trim=True,
                )
                ticks = dict(mr_ret.achieved_ticks)
                total_s += mr_ret.elapsed_s
                aborted = mr_ret.aborted
                returned_to_scan = (not aborted) and (not mr_ret.blocked)
                retreat_z_used = cur_z_after_rel
    elif not lifted_clear and not abort():
        lift_pitch = 82.0 if is_elevated_target else 85.0
        lifted_ok = False
        last_lift_err: Exception | None = None
        for cand_z in retreat_candidates:
            try:
                ticks, dt, aborted, _, _ = _cp()._move_cartesian_linear(
                    bus,
                    ticks,
                    tx=dx,
                    ty=dy,
                    tz=cand_z,
                    pitch_deg=lift_pitch,
                    roll_deg=use_roll,
                    keep_grip=False,
                    abort=abort,
                    timeout_s=5.0,
                    settle_after_s=0.0,
                    max_speed_rad_s=2.85,
                    enable_gravity_trim=False,
                )
                total_s += dt
                retreat_z_used = cand_z
                lifted_ok = True
                lifted_clear = True
                break
            except RuntimeError as exc:
                last_lift_err = exc
                logger.warning(
                    "place_xy 松爪后垂直回撤至 %.1f 毫米逆解不可达，尝试降级净空: %s",
                    cand_z,
                    exc,
                )
        if not lifted_ok:
            if last_lift_err is not None:
                logger.warning("place_xy 松爪后垂直回撤逆解失败（物体已释放）: %s", last_lift_err)
            retreat_z_used = cur_z_after_rel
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
        "placed_xy_mm": [round(ff_dx, 1), round(ff_dy, 1)],
        "jaw_shift_mm": [place_shift[0], place_shift[1]],
        "drop_z_mm": round(drop_z, 1),
        "clear_z_mm": round(clear_z, 1),
        "retreat_z_mm": round(retreat_z_used, 1),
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
