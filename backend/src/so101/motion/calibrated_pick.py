"""通用手眼标定抓取与放置运动原语（物体无关，自动适配桌面平面坡度、物体高度与末端标定）。"""
from __future__ import annotations

import logging
import math
import time
from typing import Any, Callable

from so101 import kinematics, motion
from so101.domain.handeye import eval_table_z
from so101.hardware.servo_bus import ServoBus

logger = logging.getLogger(__name__)


def _clamp_xy(x_mm: float, y_mm: float, z_mm: float | None = None) -> tuple[float, float]:
    """按底座前向安全下限与动态三维球形外包络水平截面钳制 (x, y)，不截断可触及的远端桌面。"""
    return kinematics.clamp_xy_to_spherical_envelope(x_mm, y_mm, z_mm)


def _compute_grasp_z(local_surface_z: float, object_height_mm: float) -> float:
    """根据局部桌面高度与物体估算高度计算安全抓取深度（适配单动爪圆弧抬升，抱稳物体腰线且不撞桌）。

    SO-101 为单铰链动爪结构：当张口达到 55~75mm 时，动爪尖端沿圆弧相对定爪尖额外抬高约 12~18mm。
    - 扁平/极细物体（<=12mm，如笔/薄卡）：贴桌捏起（+2.5~4.2mm）；
    - 小物体（12~40mm，如圣女果/小番茄/积木/瓶盖）：抓在下 28% 高度（+4.0~11.2mm），
      防止圆滑小果被高估尺寸后指尖擦过顶部导致抓空；
    - 中高/球形物体（>40mm，如网球/橙子/纸杯）：定爪尖压低至下 22%（+11~24mm），
      确保铰链动爪尖端依然落在球体赤道下方，避免动爪压在球顶斜面把圆球挤飞。
    """
    h = max(4.0, min(140.0, float(object_height_mm)))
    if h <= 12.0:
        offset = max(2.5, h * 0.35)
    elif h <= 40.0:
        offset = max(4.0, h * 0.28)
    else:
        offset = max(11.0, min(24.0, h * 0.22))
    return max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, round(local_surface_z + offset, 1)))


def preflight_cartesian_waypoints(
    waypoints: list[tuple[str, float, float, float, float, float]],
    seed_ticks: dict[int, int] | None = None,
    *,
    max_ik_err_mm: float = 6.0,
) -> tuple[bool, str, list[dict[int, int]]]:
    """端点可行性前置预检：动臂前顺序校验全部关键路点（悬停/下探/抬升/放置）是否均可达且误差受控。"""
    solutions: list[dict[int, int]] = []
    cur_seed = dict(seed_ticks) if seed_ticks is not None else None
    for label, x, y, z, pitch_deg, roll_deg in waypoints:
        sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
            x, y, z, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=cur_seed
        )
        if sol is None or err_mm > max_ik_err_mm:
            detail = msg if sol is None else f"逆解误差过大 ({err_mm:.1f}mm > {max_ik_err_mm:.1f}mm)"
            return False, f"端点预检未通过[{label}] ({x:.1f}, {y:.1f}, {z:.1f})mm: {detail}", solutions
        solutions.append(sol)
        cur_seed = {**(cur_seed or {}), **sol}
    return True, "ok", solutions


def _move_cart_step(
    bus: ServoBus,
    ticks: dict[int, int],
    *,
    tx: float,
    ty: float,
    tz: float,
    pitch_deg: float,
    roll_deg: float,
    keep_grip: bool,
    abort: Callable[[], bool],
    timeout_s: float = 5.0,
    settle_after_s: float = 0.14,
    max_speed_rad_s: float | None = None,
) -> tuple[dict[int, int], float, bool, bool, float]:
    """执行单段逆解安全移动，返回 (achieved_ticks, elapsed_s, aborted, blocked, ik_err_mm)。"""
    if abort():
        return ticks, 0.0, True, False, 0.0
    sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
        tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=ticks
    )
    if sol is None:
        raise RuntimeError(f"目标 ({tx:.1f}, {ty:.1f}, {tz:.1f})mm 逆解不可达: {msg}")
    target = dict(ticks)
    target.update(sol)
    if not keep_grip:
        target[6] = kinematics.gripper_open_tick()
    speed_kw = {"max_speed_rad_s": max_speed_rad_s} if max_speed_rad_s is not None else {}
    mr = motion.execute_safe_trajectory(
        bus,
        ticks,
        target,
        timeout_s=timeout_s,
        keep_vertical=False,
        abort_fn=abort,
        settle_after_s=settle_after_s,
        **speed_kw,
    )
    return dict(mr.achieved_ticks), mr.elapsed_s, mr.aborted, mr.blocked, round(err_mm, 1)


def _move_cartesian_linear(
    bus: ServoBus,
    ticks: dict[int, int],
    *,
    tx: float,
    ty: float,
    tz: float,
    pitch_deg: float,
    roll_deg: float,
    keep_grip: bool,
    abort: Callable[[], bool],
    timeout_s: float = 5.0,
    step_mm: float = 24.0,
    max_segments: int = 5,
    settle_after_s: float = 0.14,
    max_speed_rad_s: float | None = None,
    enable_gravity_trim: bool = True,
    blend_ticks: int | None = None,
) -> tuple[dict[int, int], float, bool, bool, float]:
    """笛卡尔直线连续融合轨迹：先预解终点可行俯仰角并线性规划逐点 IK，再由 execute_cartesian_path 单次无缝平滑走完。"""
    if abort():
        return ticks, 0.0, True, False, 0.0
    start_pose = kinematics.fk_ticks(ticks)
    sx, sy, sz = float(start_pose["x_mm"]), float(start_pose["y_mm"]), float(start_pose["z_mm"])
    sp = float(start_pose.get("pitch_deg", pitch_deg))
    dist = math.sqrt((tx - sx) ** 2 + (ty - sy) ** 2 + (tz - sz) ** 2)
    n_seg = max(1, min(max_segments, int(math.ceil(dist / max(12.0, float(step_mm))))))

    # 先预解终点真实可达俯仰角与关节姿态：
    # 1) 从起点俯仰平滑线性过渡到终点俯仰，避免抬升前几段硬顶 90° 到最后一段撞 J4 限位突然甩动；
    # 2) 中间路点使用起点→终点的关节线性插值作为 IK 初值，彻底杜绝中途误入另一支逆解而在最后两段翻枝反转。
    end_pitch = float(pitch_deg)
    end_sol: dict[int, int] | None = None
    end_err = 0.0
    if n_seg > 1:
        end_sol, end_err, _ = kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=ticks
        )
        if end_sol is not None:
            end_pitch = float(kinematics.fk_ticks(end_sol).get("pitch_deg", pitch_deg))

    waypoints: list[dict[int, int]] = []
    seed = dict(ticks)
    last_err = 0.0
    grip_val = ticks.get(6, kinematics.gripper_open_tick()) if keep_grip else kinematics.gripper_open_tick()
    for i in range(1, n_seg + 1):
        frac = i / float(n_seg)
        wx, wy = _clamp_xy(sx + (tx - sx) * frac, sy + (ty - sy) * frac)
        wz = max(kinematics.Z_FLOOR_MM, min(kinematics.Z_MAX_MM, sz + (tz - sz) * frac))
        wp = sp + (end_pitch - sp) * frac
        if i == n_seg and end_sol is not None:
            sol, err_mm, msg = dict(end_sol), end_err, "ok"
        else:
            if end_sol is not None:
                ik_seed = {
                    sid: int(round(int(ticks.get(sid, seed[sid])) + (int(end_sol[sid]) - int(ticks.get(sid, seed[sid]))) * frac))
                    for sid in range(1, 6)
                }
                ik_seed[6] = grip_val
            else:
                ik_seed = seed
            sol, err_mm, msg = kinematics.solve_ik_flexible_pitch(
                wx, wy, wz, preferred_pitch_deg=wp, roll_deg=roll_deg, seed_ticks=ik_seed
            )
        if sol is None:
            raise RuntimeError(f"直线路点 ({wx:.1f}, {wy:.1f}, {wz:.1f})mm 逆解不可达: {msg}")
        wp_ticks = dict(seed)
        wp_ticks.update(sol)
        wp_ticks[6] = grip_val
        waypoints.append(wp_ticks)
        seed = wp_ticks
        last_err = err_mm

    extra_kw: dict[str, Any] = {}
    if max_speed_rad_s is not None:
        extra_kw["max_speed_rad_s"] = max_speed_rad_s
    if blend_ticks is not None:
        extra_kw["blend_ticks"] = blend_ticks
    mr = motion.execute_cartesian_path(
        bus,
        ticks,
        waypoints,
        timeout_s=timeout_s,
        keep_vertical=False,
        abort_fn=abort,
        settle_after_s=settle_after_s,
        enable_gravity_trim=enable_gravity_trim,
        **extra_kw,
    )
    return dict(mr.achieved_ticks), mr.elapsed_s, mr.aborted, mr.blocked, round(last_err, 1)


def compute_fixed_jaw_clearance_mm(object_width_mm: float, open_span_mm: float) -> float:
    """按物体宽度与夹爪全张开跨度动态计算左侧定爪安全退让间隙。

    - 极细物体（<=14mm，如笔/细杆）：留 14.5~16mm 间隙防左侧定爪砸顶；
    - 小型紧凑物体（14~45mm，如圣女果/小番茄/积木/瓶盖）：收敛至 9.0~13.5mm，
      既远大于标定误差避免砸顶，又缩短右侧动爪横扫推滚距离，大幅提升小圆物抓取命中率；
    - 宽物体/圆球（>45mm）：收敛至 5.5~8.0mm 紧凑退让，大幅缩短单动爪侧推距离，
      避免圆球被长距离侧推时向前/后滚偏导致只夹边缘或抓空。
    """
    w = max(0.0, float(object_width_mm))
    if w <= 14.0:
        desired = max(14.5, min(16.0, 17.5 - w * 0.20))
    elif w <= 45.0:
        desired = max(9.0, min(13.8, 16.0 - w * 0.15))
    else:
        desired = max(5.5, min(8.0, 11.5 - w * 0.09))
    max_safe = max(4.0, (float(open_span_mm) - w - 16.0) * 0.40)
    return round(min(desired, max_safe), 1)


def _moving_pad_span(angle_rad: float, height_mm: float, wrist_tf: list[list[float]]) -> float:
    """计算 SO-101 单铰链动爪内侧指腹在当前开角与实际腕部俯仰姿态下的水平净跨度（mm）。

    依据 SO-101 URDF：动爪铰链相对闭爪基准点外偏 28.1mm、上偏 74.7mm；
    随张口角增大，动爪尖端沿圆弧抬升，内侧指腹（有效长 52mm）在真实腕部俯仰下的最小水平投影即为可用净跨度。
    """
    sn, cs = math.sin(angle_rad), math.cos(angle_rad)
    ex, ey, ez = wrist_tf[0][0], wrist_tf[1][0], wrist_tf[2][0]
    ux, uy, uz = wrist_tf[0][2], wrist_tf[1][2], wrist_tf[2][2]
    horizontal = math.hypot(ex, ey)
    up_along = (ux * ex + uy * ey) / max(1e-6, horizontal)
    x = 28.1 * (1.0 - cs) + 74.7 * sn
    z = 74.7 * (1.0 - cs) - 28.1 * sn
    tip_span = horizontal * x + up_along * z
    tip_z = ez * x + uz * z
    slope_z = -ez * sn + uz * cs
    extent = 52.0
    if slope_z > 1e-6:
        extent = min(extent, max(0.0, (height_mm - tip_z) / slope_z))
    elif tip_z + extent * slope_z > height_mm:
        extent = 0.0
    return min(tip_span, tip_span + extent * (-horizontal * sn + up_along * cs))


def _target_on_closing_line(
    center_xy: tuple[float, float],
    tip_pose: dict[str, float],
    wrist_tf: list[list[float]],
) -> tuple[float, float]:
    """将目标中心分解为沿当前两爪张合轴距离 along 与垂直张合轴偏距 across（mm）。"""
    dx = float(center_xy[0]) - float(tip_pose["x_mm"])
    dy = float(center_xy[1]) - float(tip_pose["y_mm"])
    ex, ey = wrist_tf[0][0], wrist_tf[1][0]
    horizontal = max(1e-6, math.hypot(ex, ey))
    return (dx * ex + dy * ey) / horizontal, abs(dx * ey - dy * ex) / horizontal


def _projected_grasp_gaps(
    ticks: dict[int, int],
    center_xy: tuple[float, float],
    object_width_mm: float,
    object_top_z_mm: float,
) -> tuple[float, float] | None:
    """基于 URDF 单动爪圆弧与定爪倾角投影，实算当前姿态下 (定爪侧净隙, 动爪侧净隙)（mm）。"""
    from so101.domain.servo import DEG_PER_TICK

    tip = kinematics.fk_ticks(ticks)
    wrist = kinematics.fk_wrist_tf_ticks(ticks)
    ex, ey = wrist[0][0], wrist[1][0]
    horizontal = math.hypot(ex, ey)
    if horizontal < 0.9:
        return None
    close_t = kinematics.gripper_close_tick()
    open_t = kinematics.gripper_open_tick()
    g_tick = int(ticks.get(6, open_t))
    angle = math.radians(max(0.0, (g_tick - close_t) * (1.0 if open_t >= close_t else -1.0)) * DEG_PER_TICK)
    along, across = _target_on_closing_line(center_xy, tip, wrist)
    depth = max(0.0, float(object_top_z_mm) - float(tip["z_mm"]))
    span = _moving_pad_span(angle, depth, wrist)
    w = max(0.0, float(object_width_mm))
    if not (0.0 < along < span and across < w * 0.5 + 4.0):
        return None
    # 非 90° 俯仰时，定爪上方指腹会向物体侧略微倾斜侵占间隙
    extent = min(52.0, depth / max(0.1, wrist[2][2]))
    inward = extent * max(0.0, (wrist[0][2] * ex + wrist[1][2] * ey) / horizontal)
    return round(along - w * 0.5 - inward, 2), round(span - along - w * 0.5, 2)


def compute_pre_grasp_tick(object_width_mm: float, fixed_jaw_clearance_mm: float) -> int:
    """按物体宽度动态计算预抓取张口刻度（小物体紧凑张口防撞邻物与减少动爪扫距，中大物体全张开）。"""
    open_tick = kinematics.gripper_open_tick()
    open_span_mm = kinematics.estimate_jaw_opening_mm(open_tick)
    w = max(0.0, float(object_width_mm))
    # 两侧各留足 >= clearance + 12mm 余量（至少 54mm 总开口），避免小物体下探撞碰又能把密集区碰撞包络缩小 35%
    desired_open_mm = min(open_span_mm, max(54.0, w + float(fixed_jaw_clearance_mm) * 2.0 + 24.0))
    if w >= 52.0 or desired_open_mm >= open_span_mm - 12.0:
        return open_tick
    return kinematics.gripper_tick_for_opening_mm(desired_open_mm)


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
    roll_deg: float = -90.0,
    open_gripper: bool = True,
    corridor_obstacle_z_mm: float | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """安全抬升并垂直悬停于目标 (x, y) 正上方（自动按 SO-101 单动爪结构补偿定爪退让偏置，支持 2.5D 走廊避障）。"""
    abort = abort_fn or (lambda: False)
    obj_x, obj_y = _clamp_xy(target_x_mm, target_y_mm)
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
    hover_z = min(kinematics.Z_MAX_MM, local_z + clearance)

    # SO-101 单动爪防砸顶补偿：按物体宽度动态分配左侧定爪安全间隙（窄物 16~20mm，宽物/球 7mm）
    open_span_mm = kinematics.estimate_jaw_opening_mm(kinematics.gripper_open_tick())
    fixed_jaw_clear = compute_fixed_jaw_clearance_mm(object_width_mm, open_span_mm)
    tx, ty, jaw_shift = kinematics.compensate_single_jaw_xy(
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
    curr_pose = kinematics.fk_ticks(ticks)
    ok_pre, err_pre, _ = preflight_cartesian_waypoints(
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
    pre_grasp_tick = compute_pre_grasp_tick(object_width_mm, fixed_jaw_clear)
    grip_val = ticks.get(6, kinematics.gripper_open_tick()) if not open_gripper else pre_grasp_tick
    corridor_obs = float(corridor_obstacle_z_mm) if (corridor_obstacle_z_mm is not None and float(corridor_obstacle_z_mm) > 15.0) else 0.0
    transit_z = min(kinematics.Z_MAX_MM, max(hover_z, local_z + corridor_obs + 26.0)) if corridor_obs > 0.0 else hover_z
    if xy_dist > 20.0 and (curr_pose["z_mm"] < transit_z - 12.0 or transit_z > hover_z + 10.0):
        sol_lift, _, _ = kinematics.solve_ik_flexible_pitch(
            curr_pose["x_mm"], curr_pose["y_mm"], transit_z,
            preferred_pitch_deg=85.0 if transit_z > hover_z + 10.0 else 90.0,
            roll_deg=roll_deg, seed_ticks=seed_h,
        )
        if sol_lift is not None:
            wp_lift = dict(seed_h)
            wp_lift.update(sol_lift)
            wp_lift[6] = grip_val
            hover_wps.append(wp_lift)
            seed_h = wp_lift
        if transit_z > hover_z + 10.0:
            sol_over, _, _ = kinematics.solve_ik_flexible_pitch(
                tx, ty, transit_z, preferred_pitch_deg=85.0, roll_deg=roll_deg, seed_ticks=seed_h,
            )
            if sol_over is not None:
                wp_over = dict(seed_h)
                wp_over.update(sol_over)
                wp_over[6] = grip_val
                hover_wps.append(wp_over)
                seed_h = wp_over

    sol_hover, ik_err_raw, msg_h = kinematics.solve_ik_flexible_pitch(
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
    if open_gripper and grip_val != kinematics.gripper_open_tick():
        # 按 URDF 单动爪圆弧与当前悬停腕姿校核动爪侧净隙，不足时自动加宽至全张防止动爪刮顶
        gaps = _projected_grasp_gaps(
            {**wp_hover, 6: grip_val},
            (obj_x, obj_y),
            object_width_mm,
            local_z + max(12.0, float(object_width_mm) * 0.65),
        )
        if gaps is None or gaps[1] < max(4.0, fixed_jaw_clear):
            grip_val = kinematics.gripper_open_tick()
            for prev_wp in hover_wps:
                prev_wp[6] = grip_val
    wp_hover[6] = grip_val
    hover_wps.append(wp_hover)

    mr_hover = motion.execute_cartesian_path(
        bus,
        ticks,
        hover_wps,
        timeout_s=7.0 if len(hover_wps) > 1 else 5.0,
        keep_vertical=False,
        abort_fn=abort,
        settle_after_s=0.04,
        blend_ticks=85,
        enable_gravity_trim=True,
    )
    ticks = dict(mr_hover.achieved_ticks)
    total_s += mr_hover.elapsed_s
    aborted = mr_hover.aborted
    blocked = blocked or mr_hover.blocked
    ik_err = round(ik_err_raw, 1)
    achieved = kinematics.fk_ticks(ticks)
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
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }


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
    fast_approach: bool = False,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """保持当前悬停 (x, y)（或融合近距 3D 悬停精对准目标点）：张爪 → 悬停对齐 → 纯垂直下探 → 闭爪复核 → 垂直抬升。"""
    abort = abort_fn or (lambda: False)
    ticks = dict(curr_ticks)
    curr_pose = kinematics.fk_ticks(ticks)
    px, py = _clamp_xy(curr_pose["x_mm"], curr_pose["y_mm"])
    if target_xy_mm is not None:
        tx_cand, ty_cand = _clamp_xy(target_xy_mm[0], target_xy_mm[1])
        # 常规模式仅补偿悬停欠程（<=12mm）；启用近距 3D 伺服精对准时放宽至 <=28mm
        if math.hypot(tx_cand - px, ty_cand - py) <= max(12.0, float(max_target_xy_shift_mm)):
            px, py = tx_cand, ty_cand
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])
    curr_pitch = float(curr_pose.get("pitch_deg", 90.0))
    # 保持下探与悬停俯仰平滑衔接（常规区保持 90°；外沿悬停倾角较大时温和过渡，避免 J2/J3/J4 大幅甩动撞桌或顶限位）
    descent_pitch = max(78.0, min(90.0, curr_pitch + 6.0))
    lift_pitch = max(72.0, min(descent_pitch, curr_pitch))
    local_z = eval_table_z(table_plane, px, py, surface_z_mm)
    grasp_z = _compute_grasp_z(local_z, object_height_mm)
    # 通用连续抬升净空模型：根据抓取点到物体底面的悬垂深度 (grasp_z - local_z) 与物体高度连续抬升，
    # 自动适配扁平小件到高大容器，无固定物体阈值硬编码；边缘极限处自动回退至最高可达高度。
    bottom_drop = max(0.0, grasp_z - local_z)
    adaptive_lift_clear = max(
        float(lift_clearance_mm),
        bottom_drop + max(65.0, min(125.0, float(object_height_mm) * 0.85 + 40.0)),
    )
    desired_lift_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + adaptive_lift_clear, grasp_z + 75.0))
    min_lift_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + lift_clearance_mm, grasp_z + 75.0))
    lift_z = min_lift_z
    ok_pre, err_pre = False, ""
    lift_candidates = [desired_lift_z]
    if desired_lift_z > min_lift_z + 5.0:
        lift_candidates.append(round((desired_lift_z + min_lift_z) * 0.5, 1))
        lift_candidates.append(min_lift_z)
    for lz_try in lift_candidates:
        ok_try, err_try, _ = preflight_cartesian_waypoints(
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
        }

    total_s = 0.0

    # 1. 若夹爪当前开口小于预抓取安全口度才先张开，避免悬停已按自适应口度就位时重复串行等待
    open_tick = kinematics.gripper_open_tick()
    close_tick = kinematics.gripper_close_tick()
    if object_width_mm is not None:
        open_span_mm = kinematics.estimate_jaw_opening_mm(open_tick)
        pre_tick = compute_pre_grasp_tick(float(object_width_mm), compute_fixed_jaw_clearance_mm(float(object_width_mm), open_span_mm))
    else:
        pre_tick = open_tick
    align_xy_err = math.hypot(px - float(curr_pose["x_mm"]), py - float(curr_pose["y_mm"]))
    align_roll_err = abs(use_roll - float(curr_pose.get("roll_deg", use_roll)))
    approach_z = min(
        float(curr_pose["z_mm"]) - 18.0,
        max(grasp_z + 32.0, local_z + float(object_height_mm) + 16.0),
    )
    use_two_stage = bool(fast_approach and float(curr_pose["z_mm"]) > approach_z + 18.0 and approach_z > grasp_z + 24.0)

    cur_g = ticks.get(6, close_tick)
    need_pre_open = (cur_g < pre_tick - 45) if open_tick >= close_tick else (cur_g > pre_tick + 45)
    if need_pre_open:
        if abs(pre_tick - open_tick) <= 20 and not use_two_stage:
            g_open = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
            total_s += float(g_open["elapsed_s"])
            ticks = motion.read_arm_ticks(bus, ticks)
        else:
            try:
                if hasattr(bus, "sync_set_goal_speeds"):
                    bus.sync_set_goal_speeds({6: 1650})
                bus.set_goal(6, pre_tick, ignore_status=True)
                # 若马上进入两段高速高空逼近，J6 张开与 J1-J5 高空下探完全并行，无需串行 sleep(0.32)
                if not use_two_stage:
                    time.sleep(0.24)
                    ticks = motion.read_arm_ticks(bus, ticks)
                else:
                    ticks = dict(ticks)
                    ticks[6] = pre_tick
            except Exception:
                pass
    if (align_xy_err > 4.0 or align_roll_err > 10.0) and float(curr_pose["z_mm"]) > grasp_z + 25.0 and not abort():
        try:
            ticks, dt_al, ab_al, _, _ = _move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=float(curr_pose["z_mm"]),
                pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                timeout_s=3.5, settle_after_s=0.0 if use_two_stage else 0.03, max_speed_rad_s=2.05 if fast_approach else 1.65,
            )
            total_s += dt_al
            if ab_al:
                return {"ok": False, "aborted": True, "holding": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
        except RuntimeError:
            pass

    # 2. 两段变速垂直下探（当 D405 精确测得物高时，高空段高速直降到物顶+16mm，贴近段切轻柔抓握速度防碰滚）
    if use_two_stage and not abort():
        try:
            ticks, dt_fast, ab_fast, _, _ = _move_cartesian_linear(
                bus, ticks,
                tx=px, ty=py, tz=approach_z,
                pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort,
                timeout_s=3.5, settle_after_s=0.0, max_speed_rad_s=2.45,
            )
            total_s += dt_fast
            if ab_fast:
                return {"ok": False, "aborted": True, "holding": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
        except RuntimeError:
            pass

    try:
        ticks, dt, aborted, blk_descend, _ = _move_cartesian_linear(
            bus, ticks,
            tx=px, ty=py, tz=grasp_z,
            pitch_deg=descent_pitch, roll_deg=use_roll, keep_grip=True, abort=abort, timeout_s=5.0, settle_after_s=0.0, max_speed_rad_s=1.65 if fast_approach else 1.55,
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
            "achieved": kinematics.fk_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }
    total_s += dt
    if aborted:
        return {"ok": False, "aborted": True, "holding": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 3. 闭爪并基于末端标定阈值检测是否真实夹住物体
    g_close = motion.execute_gripper(bus, open_gripper=False, abort_fn=abort)
    total_s += float(g_close["elapsed_s"])
    if g_close.get("aborted") or abort():
        return {"ok": False, "aborted": True, "holding": False, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}
    holding_pre_lift = bool(g_close.get("holding", False))
    ticks = motion.read_arm_ticks(bus, ticks)

    # 4. 笛卡尔直线分段垂直抬升：
    # - 持物抬升（holding_pre_lift=True）：按目标越障高度 lift_z 一次直爬，关闭重力积分微调杜绝二次抽动晃落物体；
    # - 抓空抬回悬停（holding_pre_lift=False）：仅退回原悬停高度（保留正上方俯拍视角，严禁爬升至高空越障高度导致仰头丢失视野），
    #   并开启重力积分微调消除承重下垂，确保下步重抓或微调不漂移！
    empty_return_z = min(
        lift_z,
        min(kinematics.Z_MAX_MM, max(float(curr_pose["z_mm"]), local_z + 85.0, grasp_z + 60.0)),
    )
    actual_lift_z = lift_z if holding_pre_lift else empty_return_z
    actual_lift_pitch = lift_pitch if holding_pre_lift else max(78.0, min(90.0, curr_pitch))
    try:
        ticks, dt, aborted, blk_lift, _ = _move_cartesian_linear(
            bus, ticks,
            tx=px, ty=py, tz=actual_lift_z,
            pitch_deg=actual_lift_pitch, roll_deg=use_roll, keep_grip=holding_pre_lift, abort=abort, timeout_s=5.0,
            settle_after_s=settle_after_lift_s if holding_pre_lift else max(0.10, settle_after_lift_s),
            enable_gravity_trim=not holding_pre_lift,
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
            "achieved": kinematics.fk_ticks(ticks),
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
        if settle_after_lift_s <= 0.0:
            time.sleep(0.03)
        ticks = motion.read_arm_ticks(bus, ticks)
        post_lift_tick = ticks.get(6, post_lift_tick)
        for idx_s in range(3):
            if abort():
                break
            if idx_s > 0:
                time.sleep(0.035)
            try:
                r6 = bus.read_status(6)
            except Exception:
                continue
            if getattr(r6, "error", None):
                continue
            raw_pos = getattr(r6, "position", None)
            pos_val = (
                int(raw_pos)
                if isinstance(raw_pos, (int, float)) and not isinstance(raw_pos, bool) and 0 <= int(raw_pos) <= kinematics.POSITION_MAX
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
            close_t = kinematics.gripper_close_tick()
            open_t = kinematics.gripper_open_tick()
            close_dir = 1 if close_t > open_t else -1
            preload_ticks = (goal_t - contact_t) * close_dir
            if preload_ticks > 8:
                reached_unloaded_goal = all(
                    (p - contact_t) * close_dir > 8
                    and abs(p - goal_t) <= 8
                    and ld is not None
                    and ld < kinematics.GRIPPER_LIGHT_CONTACT_LOAD
                    for p, ld in latest_pairs
                )

        holding_post_lift = bool(
            latest_pairs
            and not reached_unloaded_goal
            and all(kinematics.is_gripper_holding(p, load=ld) for p, ld in latest_pairs)
        )
        if not holding_post_lift:
            holding = False
            slipped_after_lift = True
            logger.warning(
                "抬起后二次持物复核失败：samples=%s, unloaded_goal=%s，判定抬升滑落",
                latest_pairs,
                reached_unloaded_goal,
            )

    achieved = kinematics.fk_ticks(ticks)
    # 若已稳稳夹起且抬升至安全净空（抬起后二次复核通过），下探接触软物时的瞬时载荷告警不再视为失败阻挡
    lifted_clear = float(achieved.get("z_mm", 0.0)) >= grasp_z + 25.0
    blocked = False if (holding and lifted_clear and not aborted) else bool(blk_descend or blk_lift)
    if holding:
        reason = "已稳稳夹起物体并垂直抬升（抬起后二次复核通过）"
    elif slipped_after_lift:
        reason = f"闭爪时曾夹住但抬升过程中物体滑落（抬起后二次复核 tick={post_lift_tick}, holding=false），请重新对准抓取"
    else:
        reason = "闭爪后未检测到夹持物体（holding=false），已安全抬回悬停位"
    reported_tick = post_lift_tick if holding_pre_lift else g_close.get("gripper_tick")
    reported_pct = (
        kinematics.gripper_tick_to_pct(reported_tick)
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
        "reason": reason,
        "achieved": achieved,
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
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
    roll_deg: float = -90.0,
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

    ticks = motion.read_arm_ticks(bus, curr_ticks)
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
        abort_fn=abort_fn,
    )
    pick_res["elapsed_s"] = round(total_s + float(pick_res.get("elapsed_s", 0.0)), 2)
    pick_res["pick_xy_used_mm"] = hover_res.get("target_xy_mm")
    pick_res["jaw_shift_mm"] = hover_res.get("jaw_shift_mm")
    return pick_res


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
    curr_pose = kinematics.fk_ticks(ticks)
    px, py = _clamp_xy(curr_pose["x_mm"], curr_pose["y_mm"])
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])

    local_z = eval_table_z(table_plane, px, py, surface_z_mm)
    rel_h = max(8.0, min(140.0, float(place_height_mm)))
    drop_z = min(kinematics.Z_MAX_MM, local_z + rel_h)
    retreat_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + 100.0, drop_z + 65.0))

    ok_pre, err_pre, _ = preflight_cartesian_waypoints(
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
        ticks, dt, aborted, blk, _ = _move_cartesian_linear(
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
            "achieved": kinematics.fk_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 2. 落稳后松开夹爪
    g_rel = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)

    # 3. 纯垂直笛卡尔直线抬起离开物体，避免碰倒或碰滚（已释放后的退回微阻不视为放置失败，关闭重力积分防抽动）
    try:
        ticks, dt, aborted, _, _ = _move_cartesian_linear(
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
    achieved = kinematics.fk_ticks(ticks)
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
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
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
    curr_pose = kinematics.fk_ticks(ticks)
    dst_x, dst_y = _clamp_xy(place_x_mm, place_y_mm)
    use_roll = float(roll_deg) if roll_deg is not None else float(curr_pose["roll_deg"])

    # 若未显式传入持物宽度，直接由当前 6 号夹爪舵机实时张开刻度估算被夹物体宽度
    eff_held_w = (
        float(held_width_mm)
        if held_width_mm is not None
        else kinematics.estimate_jaw_opening_mm(ticks.get(6, kinematics.gripper_close_tick()))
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
    drop_z = min(kinematics.Z_MAX_MM, local_z + rel_h)
    # 实测被夹物体中心约位于指尖上方 min(18, W*0.25) mm（高空投放 pitch<90° 时消除指轴倾斜带来的向内偏移）
    grip_center_up_mm = min(18.0, eff_held_w * 0.25)
    dx, dy, place_shift = kinematics.compensate_single_jaw_xy(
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
    min_clear_z = min(kinematics.Z_MAX_MM, max(curr_pose["z_mm"], local_z + 115.0, drop_z + 30.0))
    desired_clear_z = min(
        kinematics.Z_MAX_MM,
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
        ok_try, err_try, _ = preflight_cartesian_waypoints(check_wps, seed_ticks=ticks)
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
            ticks, dt_up, ab_up, blk_up, _ = _move_cartesian_linear(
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
                "achieved": kinematics.fk_ticks(ticks),
                "elapsed_s": round(total_s, 2),
            }
        total_s += dt_up
        blocked = blocked or blk_up
        if ab_up:
            return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    transit_targets: list[tuple[float, float, float, float]] = []
    if not need_vertical_lift_first and curr_pose["z_mm"] < clear_z - 10.0:
        transit_targets.append((cur_x_c, cur_y_c, clear_z, 82.0))
    transit_targets.append((dx, dy, clear_z, 82.0))

    transit_wps: list[dict[int, int]] = []
    seed = dict(ticks)
    grip_val = ticks.get(6, kinematics.gripper_open_tick())
    for wx, wy, wz, wp in transit_targets:
        sol, _, msg = kinematics.solve_ik_flexible_pitch(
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
                "achieved": kinematics.fk_ticks(ticks),
                "elapsed_s": 0.0,
            }
        wp_ticks = dict(seed)
        wp_ticks.update(sol)
        wp_ticks[6] = grip_val
        transit_wps.append(wp_ticks)
        seed = wp_ticks

    mr_transit = motion.execute_cartesian_path(
        bus,
        ticks,
        transit_wps,
        timeout_s=7.0,
        keep_vertical=False,
        abort_fn=abort,
        settle_after_s=0.0,
        blend_ticks=80,
        enable_gravity_trim=False,
    )
    ticks = dict(mr_transit.achieved_ticks)
    total_s += mr_transit.elapsed_s
    blocked = blocked or mr_transit.blocked
    if mr_transit.aborted:
        return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 越障到达杯口正上方前先校验水平位置，若受阻偏离则直接保物中止，绝不斜降撞杯
    above_pose = kinematics.fk_ticks(ticks)
    above_xy_err = math.hypot(above_pose["x_mm"] - dx, above_pose["y_mm"] - dy)
    if mr_transit.blocked or above_xy_err > 25.0:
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
            "error": f"放置路径受阻未到位（水平偏差 {above_xy_err:.1f}mm），已保持夹紧防止半途掉落",
            "achieved": above_pose,
            "joints_deg": kinematics.joints_deg_from_ticks(ticks),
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
            ref_dx, ref_dy, ref_shift = kinematics.compensate_single_jaw_xy(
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
                    sol_adj, _, _ = kinematics.solve_ik_flexible_pitch(
                        dx, dy, clear_z, preferred_pitch_deg=82.0, roll_deg=use_roll, seed_ticks=ticks
                    )
                    if sol_adj is not None:
                        adj_wp = dict(ticks)
                        adj_wp.update(sol_adj)
                        adj_wp[6] = grip_val
                        mr_adj = motion.execute_cartesian_path(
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
                            return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    # 3. 到达正上方后再纯垂直直线降到释放高度（零水平横扫，绝不侧撞杯沿）
    try:
        ticks, dt, aborted, blk, _ = _move_cartesian_linear(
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
            settle_after_s=0.02,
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
            "achieved": kinematics.fk_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }
    total_s += dt
    blocked = blocked or blk
    if aborted:
        return {"ok": False, "aborted": True, "placed": False, "holding": True, "achieved": kinematics.fk_ticks(ticks), "elapsed_s": round(total_s, 2)}

    arrived_pose = kinematics.fk_ticks(ticks)
    xy_err_mm = math.hypot(arrived_pose["x_mm"] - dx, arrived_pose["y_mm"] - dy)
    if blk or xy_err_mm > 25.0:
        logger.warning(
            "放置垂直下探受阻或偏离（blocked=%s, xy_err=%.1fmm），保持夹紧取消松爪",
            blk,
            xy_err_mm,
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
            "error": f"放置下探受阻未到位（水平偏差 {xy_err_mm:.1f}mm），已保持夹紧防止半途掉落",
            "achieved": arrived_pose,
            "joints_deg": kinematics.joints_deg_from_ticks(ticks),
            "elapsed_s": round(total_s, 2),
        }

    # 4. 松爪释放
    g_rel = motion.execute_gripper(bus, open_gripper=True, abort_fn=abort)
    total_s += float(g_rel["elapsed_s"])
    ticks = motion.read_arm_ticks(bus, ticks)

    # 5. 松爪后抬离：
    # - 若多子任务还有下一物体需要回扫描位（post_release_scan_ticks），将“脱离容器口沿 + 精准回扫描位”融合为单次连续轨迹，
    #   省去中途刹停与二次起飞耗时；
    # - 否则仅垂直抬升到杯口上方 +25mm 方便末帧俯拍确认落位。
    retreat_z = min(clear_z, drop_z + 25.0)
    returned_to_scan = False
    if post_release_scan_ticks is not None and not abort():
        retreat_clear_z = min(kinematics.Z_MAX_MM, max(retreat_z, drop_z + 32.0))
        sol_ret, _, _ = kinematics.solve_ik_flexible_pitch(
            dx, dy, retreat_clear_z, preferred_pitch_deg=82.0, roll_deg=use_roll, seed_ticks=ticks
        )
        scan_wp = dict(post_release_scan_ticks)
        scan_wp[6] = ticks.get(6, kinematics.gripper_open_tick())
        fuse_wps: list[dict[int, int]] = []
        if sol_ret is not None:
            ret_wp = dict(ticks)
            ret_wp.update(sol_ret)
            ret_wp[6] = scan_wp[6]
            fuse_wps.append(ret_wp)
        fuse_wps.append(scan_wp)
        mr_ret = motion.execute_cartesian_path(
            bus,
            ticks,
            fuse_wps,
            timeout_s=6.5,
            keep_vertical=False,
            abort_fn=abort,
            settle_after_s=0.14,
            blend_ticks=95,
            enable_gravity_trim=True,
        )
        ticks = dict(mr_ret.achieved_ticks)
        total_s += mr_ret.elapsed_s
        aborted = mr_ret.aborted
        returned_to_scan = (not aborted) and (not mr_ret.blocked)
    else:
        try:
            ticks, dt, aborted, _, _ = _move_cartesian_linear(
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
    achieved = kinematics.fk_ticks(ticks)
    out_pl: dict[str, Any] = {
        "ok": not aborted,
        "aborted": aborted,
        "blocked": blocked,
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
        "joints_deg": kinematics.joints_deg_from_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }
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
    roll_deg: float = -90.0,
    scan_ticks: dict[int, int] | None = None,
    abort_fn: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """通用确定性抓放流程：单动爪居中抓起 → 持物验证 → 居中放置释放 → 退回扫描位。"""
    abort = abort_fn or (lambda: False)
    pick_res = execute_pick_xy(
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

    ticks = motion.read_arm_ticks(bus, curr_ticks)
    local_place_z = eval_table_z(table_plane, place_x_mm, place_y_mm, surface_z_mm)
    eff_place_h = (
        float(place_z_mm) - local_place_z
        if place_z_mm is not None
        else float(place_height_mm)
    )
    place_res = execute_place_xy(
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

    ticks = motion.read_arm_ticks(bus, ticks)
    if scan_ticks:
        _, mr_home = motion.safe_move_to_preset(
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
        "achieved": kinematics.fk_ticks(ticks),
        "elapsed_s": round(total_s, 2),
    }
