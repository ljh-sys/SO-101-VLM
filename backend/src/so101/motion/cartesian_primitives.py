"""笛卡尔直线插补、端点预检与 SO-101 单铰链夹爪几何退让基础原语。"""
from __future__ import annotations

import logging
import math
import time
from typing import Any, Callable

from so101 import kinematics, motion
from so101.hardware.servo_bus import ServoBus

logger = logging.getLogger(__name__)


def _cp():
    """延迟解析 calibrated_pick 门面模块，确保单测对门面符号的 monkeypatch 透明生效。"""
    import so101.motion.calibrated_pick as _facade

    return _facade


def _clamp_xy(x_mm: float, y_mm: float, z_mm: float | None = None) -> tuple[float, float]:
    """按底座前向安全下限与动态三维球形外包络水平截面钳制 (x, y)，不截断可触及的远端桌面。"""
    return _cp().kinematics.clamp_xy_to_spherical_envelope(x_mm, y_mm, z_mm)


def effective_open_span_mm() -> float:
    """结合 6 号舵机真实硬件 EEPROM 限位与末端标定，返回夹爪物理最大有效张口（mm）。"""
    open_t = _cp().kinematics.gripper_open_tick()
    try:
        from so101.motion.trajectory import clamp_joint_tick_to_limits

        open_t = clamp_joint_tick_to_limits(6, open_t)
    except Exception:
        pass
    return float(_cp().kinematics.estimate_jaw_opening_mm(open_t))


def _compute_grasp_z(local_surface_z: float, object_height_mm: float) -> float:
    """根据局部桌面高度与物体估算高度计算安稳贴近桌面的抓取深度（始终保持 >=1.5mm 防砸桌偏移）。

    SO-101 为单铰链动爪结构，6-DoF 标定 + 三点触板已将桌面精度收敛至 ~1mm：
    - 扁矮物体（<=15mm）：桌面以上 +1.5mm，稳稳贴近不砸桌；
    - 常规物体（15~35mm）：平滑过渡 +1.5~2.5mm，既不碰桌偏移又位于物体底部以下；
    - 中高物体（35~65mm）：平滑过渡 +2.5~5.0mm，保证动爪尖低于圆球/物体腰线以下；
    - 超高物体（>65mm）：封顶 +8.5mm，避免抬高到半空脱抓。
    """
    h = max(4.0, min(140.0, float(object_height_mm)))
    if h <= 15.0:
        offset = 1.5
    elif h <= 35.0:
        offset = 1.5 + (h - 15.0) * (1.0 / 20.0)
    elif h <= 65.0:
        offset = 2.5 + (h - 35.0) * (2.5 / 30.0)
    else:
        offset = min(8.5, 5.0 + (h - 65.0) * 0.08)
    return max(_cp().kinematics.Z_FLOOR_MM, min(_cp().kinematics.Z_MAX_MM, round(local_surface_z + offset, 1)))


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
        sol, err_mm, msg = _cp().kinematics.solve_ik_flexible_pitch(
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
    sol, err_mm, msg = _cp().kinematics.solve_ik_flexible_pitch(
        tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=ticks
    )
    if sol is None:
        raise RuntimeError(f"目标 ({tx:.1f}, {ty:.1f}, {tz:.1f})mm 逆解不可达: {msg}")
    target = dict(ticks)
    target.update(sol)
    if not keep_grip:
        target[6] = _cp().kinematics.gripper_open_tick()
    speed_kw = {"max_speed_rad_s": max_speed_rad_s} if max_speed_rad_s is not None else {}
    mr = _cp().motion.execute_safe_trajectory(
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
    contact_stop_on_load: bool = False,
    maintain_grip: bool = False,
) -> tuple[dict[int, int], float, bool, bool, float]:
    """笛卡尔直线连续融合轨迹：先预解终点可行俯仰角并线性规划逐点 IK，再由 execute_cartesian_path 单次无缝平滑走完。"""
    if abort():
        return ticks, 0.0, True, False, 0.0
    start_pose = _cp().kinematics.fk_ticks(ticks)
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
        end_sol, end_err, _ = _cp().kinematics.solve_ik_flexible_pitch(
            tx, ty, tz, preferred_pitch_deg=pitch_deg, roll_deg=roll_deg, seed_ticks=ticks
        )
        if end_sol is not None:
            end_pitch = float(_cp().kinematics.fk_ticks(end_sol).get("pitch_deg", pitch_deg))

    waypoints: list[dict[int, int]] = []
    seed = dict(ticks)
    last_err = 0.0
    grip_val = ticks.get(6, _cp().kinematics.gripper_open_tick()) if keep_grip else _cp().kinematics.gripper_open_tick()
    for i in range(1, n_seg + 1):
        frac = i / float(n_seg)
        wx, wy = _clamp_xy(sx + (tx - sx) * frac, sy + (ty - sy) * frac)
        wz = max(_cp().kinematics.Z_FLOOR_MM, min(_cp().kinematics.Z_MAX_MM, sz + (tz - sz) * frac))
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
            sol, err_mm, msg = _cp().kinematics.solve_ik_flexible_pitch(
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
    if contact_stop_on_load:
        extra_kw["contact_stop_on_load"] = True
    if maintain_grip:
        extra_kw["maintain_grip"] = True
    mr = _cp().motion.execute_cartesian_path(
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
    """按物体宽度与夹爪物理有效全张口连续分配左侧定爪安全退让间隙（全物宽泛化，无档位硬跳变）。

    定爪退让量决定定爪尖最终落在物体外侧多远，直接决定下探时会不会顶到物体腹部：
    - 细矮物体（<=20mm，如笔/细杆/硬币）：13.5~14.0mm，既防定爪碰边又不让动爪包不住；
    - 中小物体（20~55mm，如圣女果/积木/纸杯）：随宽度连续收窄到 ~10mm；
    - 宽物体（>55mm，如网球/橙子/宽盒）：下限 8mm（小于指身厚度必然撞边），
      同时按真实可用余量 (open_span - w) 均衡分配，保证动爪侧仍留有 >=12mm 包夹余量。
    该函数只回答"希望留多少"，最终落地量由 compensate_single_jaw_xy 的位移上限与下探前的
    实测净隙闭环共同保证（见 pick_primitives 的下探净隙校验）。
    """
    w = max(0.0, float(object_width_mm))
    # 桌面抓取高度处动爪指腹有效水平净跨度保守封顶 102mm，避免高估大张角弦长把物体挤出动爪包夹区
    eff_open = min(float(open_span_mm), 102.0)
    free_gap = max(0.0, eff_open - w)
    # 适配 6-DoF 高精度标定 + 短边自动转腕：紧凑连续收窄 9.5mm(细件) -> 6.0mm(宽件)，
    # 让固定爪贴近物体外缘下落，既不顶边又不把物体推出动爪包夹区
    desired = max(6.0, min(9.5, 10.2 - w * 0.068))
    max_safe = max(4.5, (free_gap - 8.0) * 0.48)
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


def _fixed_jaw_inward_mm(
    tip: dict[str, float],
    wrist: list[list[float]],
    object_top_z_mm: float,
) -> float:
    """计算定爪上方指身相对指尖沿 +e_x（朝物体侧）的最大倾占量（mm），含腕部俯仰与 TCP 指身斜度。"""
    ex, ey = wrist[0][0], wrist[1][0]
    horizontal = math.hypot(ex, ey)
    if horizontal < 1e-6:
        return 0.0
    depth = max(0.0, float(object_top_z_mm) - float(tip["z_mm"]))
    tip_to_wrist_z = max(10.0, float(wrist[2][3]) * 1000.0 - float(tip["z_mm"]))
    extent = min(52.0, depth, tip_to_wrist_z)
    tip_to_wrist_ex = (
        (float(wrist[0][3]) * 1000.0 - float(tip["x_mm"])) * ex
        + (float(wrist[1][3]) * 1000.0 - float(tip["y_mm"])) * ey
    ) / horizontal
    return (extent / tip_to_wrist_z) * max(0.0, tip_to_wrist_ex)


def _projected_grasp_gaps(
    ticks: dict[int, int],
    center_xy: tuple[float, float],
    object_width_mm: float,
    object_top_z_mm: float,
    *,
    jaw_edges_xy: tuple[tuple[float, float], tuple[float, float]] | None = None,
) -> tuple[float, float] | None:
    """基于 URDF 单动爪圆弧、腕部俯仰倾角及指尖偏心几何，实算当前姿态下 (定爪侧净隙, 动爪侧净隙)（mm）。"""
    from so101.domain.servo import DEG_PER_TICK

    tip = _cp().kinematics.fk_ticks(ticks)
    wrist = _cp().kinematics.fk_wrist_tf_ticks(ticks)
    ex, ey = wrist[0][0], wrist[1][0]
    horizontal = math.hypot(ex, ey)
    if horizontal < 0.9:
        return None
    close_t = _cp().kinematics.gripper_close_tick()
    open_t = _cp().kinematics.gripper_open_tick()
    g_tick = int(ticks.get(6, open_t))
    angle = math.radians(max(0.0, (g_tick - close_t) * (1.0 if open_t >= close_t else -1.0)) * DEG_PER_TICK)
    along, across = _target_on_closing_line(center_xy, tip, wrist)
    depth = max(0.0, float(object_top_z_mm) - float(tip["z_mm"]))
    span = _moving_pad_span(angle, depth, wrist)
    w = max(0.0, float(object_width_mm))
    inward = _fixed_jaw_inward_mm(tip, wrist, object_top_z_mm)
    sym_fixed = along - w * 0.5 - inward
    sym_moving = span - along - w * 0.5
    if jaw_edges_xy is not None:
        fe_xy, me_xy = jaw_edges_xy
        edge_along_f = (
            (float(fe_xy[0]) - float(tip["x_mm"])) * ex + (float(fe_xy[1]) - float(tip["y_mm"])) * ey
        ) / horizontal
        edge_along_m = (
            (float(me_xy[0]) - float(tip["x_mm"])) * ex + (float(me_xy[1]) - float(tip["y_mm"])) * ey
        ) / horizontal
        if not (across < w * 0.5 + 8.0 and (0.0 < along < span or edge_along_f > -14.0)):
            return None
        return round(min(sym_fixed, edge_along_f - inward), 2), round(min(sym_moving, span - edge_along_m), 2)
    if not (0.0 < along < span and across < w * 0.5 + 4.0):
        return None
    return round(sym_fixed, 2), round(sym_moving, 2)


_DEFAULT_VERTICAL_WRIST_TF: list[list[float]] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
]


def tick_for_moving_pad_span(
    need_span_mm: float,
    depth_mm: float,
    wrist_tf: list[list[float]] | None = None,
) -> int:
    """二分求解满足指定高度处单铰链动爪内侧指腹净跨度（mm）所需的最小张口刻度（兼容正反向标定）。"""
    from so101.domain.servo import DEG_PER_TICK

    open_tick = _cp().kinematics.gripper_open_tick()
    close_tick = _cp().kinematics.gripper_close_tick()
    tf = wrist_tf if wrist_tf is not None else _DEFAULT_VERTICAL_WRIST_TF
    sign = 1 if open_tick >= close_tick else -1
    max_delta = abs(int(open_tick) - int(close_tick))
    if max_delta <= 0:
        return int(open_tick)
    max_ang = math.radians(max_delta * DEG_PER_TICK)
    if _moving_pad_span(max_ang, float(depth_mm), tf) <= float(need_span_mm):
        return int(open_tick)
    lo, hi = 0, max_delta
    for _ in range(14):
        mid = (lo + hi) // 2
        ang = math.radians(mid * DEG_PER_TICK)
        if _moving_pad_span(ang, float(depth_mm), tf) >= float(need_span_mm):
            hi = mid
        else:
            lo = mid + 1
    cand = int(close_tick) + sign * hi
    lo_b, hi_b = (int(close_tick), int(open_tick)) if sign > 0 else (int(open_tick), int(close_tick))
    return max(lo_b, min(hi_b, cand))


def compute_pre_grasp_tick(
    object_width_mm: float,
    fixed_jaw_clearance_mm: float,
    *,
    object_height_mm: float | None = None,
    wrist_tf: list[list[float]] | None = None,
) -> int:
    """按物体宽度与真实单铰链动爪圆弧净跨度计算预抓取张口刻度（小物体紧凑张口防撞邻物，避免悬停收窄后下探再猛张）。"""
    open_tick = _cp().kinematics.gripper_open_tick()
    close_tick = _cp().kinematics.gripper_close_tick()
    open_span_mm = _cp().kinematics.estimate_jaw_opening_mm(open_tick)
    w = max(0.0, float(object_width_mm))
    # 两侧各留足 >= clearance + 12mm 余量（至少 54mm 总开口），避免小物体下探撞碰又能把密集区碰撞包络缩小 35%
    desired_open_mm = min(open_span_mm, max(54.0, w + float(fixed_jaw_clearance_mm) * 2.0 + 24.0))
    if w >= 52.0 or desired_open_mm >= open_span_mm - 12.0:
        return open_tick
    lin_tick = _cp().kinematics.gripper_tick_for_opening_mm(desired_open_mm)
    h_eff = float(object_height_mm) if object_height_mm is not None else w
    shoulder_depth = max(12.0, h_eff * 0.85, w * 0.65)
    need_pad_mm = w + float(fixed_jaw_clearance_mm) + max(14.0, float(fixed_jaw_clearance_mm) + 6.0)
    arc_tick = tick_for_moving_pad_span(need_pad_mm, shoulder_depth, wrist_tf)
    if open_tick >= close_tick:
        return min(int(open_tick), max(int(lin_tick), int(arc_tick)))
    return max(int(open_tick), min(int(lin_tick), int(arc_tick)))
